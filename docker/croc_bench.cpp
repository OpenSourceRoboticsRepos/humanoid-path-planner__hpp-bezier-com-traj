// Random contact-transition benchmark for CROC (hpp-bezier-com-traj), replication add-on.
//
// Each sample is a biped step: phase 0 = both feet, phase 1 = right foot only,
// phase 2 = both feet with the left foot moved to a random pose (flat or tilted,
// possibly at a different height -> non-coplanar contacts). Initial / final CoM
// positions are sampled above the support, zero initial / final velocity.
//
// Criteria compared on the same transitions:
//   QS      quasi-static criterion (the planner's previous heuristic, cf. the
//           repo's `quasi_static` unit test): exists a CoM in static equilibrium
//           for phase 1 reachable from phase 0, and one reachable from phase 2.
//   CROC-D  CROC, discretized QP (computeCOMTrajFixedSize, 5 points / phase), quadprog.
//   CROC-C  CROC, continuous QP (computeCOMTraj, timeStep=-1), eiquadprog (SOLVER_QUADPROG).
//   CROC-LP CROC, continuous LP (computeCOMTraj, timeStep=-1), GLPK.
// Every CROC variant tries the same 5 phase-duration triples in sequence until one
// succeeds (paper Sec. IV-B: "a maximum of 5 QPs for each validation").
// Every returned trajectory is checked a posteriori on a dense 5 ms grid
// (kinematic + GIWC dynamic constraints of the active phase).
//
// Usage: croc_bench [N=1000] [seed=0]
#include <hpp/bezier-com-traj/common_solve_methods.hh>
#include <hpp/bezier-com-traj/solve.hh>
#include <hpp/centroidal-dynamics/centroidal_dynamics.hh>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

using namespace bezier_com_traj;
typedef std::pair<MatrixXX, VectorX> CP;
typedef std::chrono::high_resolution_clock clk;

static const double MASS = 50., MU = 0.5, LX = 0.2172, LY = 0.138;
static const double TOL = 1e-4;

static double ms(clk::time_point a, clk::time_point b) {
  return std::chrono::duration<double, std::milli>(b - a).count();
}

struct Foot {
  Vector3 p, n;
};

static Matrix3 rotZto(const Vector3& n) {
  Vector3 z(0, 0, 1);
  Vector3 v = z.cross(n);
  double s = v.norm(), c = z.dot(n);
  if (s < 1e-9) return Matrix3::Identity();
  Matrix3 vx = skew(v);
  return Matrix3::Identity() + vx + vx * vx * ((1 - c) / (s * s));
}

static centroidal_dynamics::Equilibrium* makeCone(const std::vector<Foot>& feet) {
  MatrixX3 P(4 * feet.size(), 3), N(4 * feet.size(), 3);
  const double lx = LX / 2, ly = LY / 2;
  const double cx[4] = {lx, lx, -lx, -lx}, cy[4] = {ly, -ly, -ly, ly};
  for (size_t f = 0; f < feet.size(); ++f) {
    Matrix3 R = rotZto(feet[f].n);
    for (int i = 0; i < 4; ++i) {
      P.row(4 * f + i) = (feet[f].p + R * Vector3(cx[i], cy[i], 0)).transpose();
      N.row(4 * f + i) = feet[f].n.transpose();
    }
  }
  centroidal_dynamics::Equilibrium* eq = new centroidal_dynamics::Equilibrium(
      "bench", MASS, 4, centroidal_dynamics::SOLVER_LP_QPOASES, true, 10, false);
  eq->setNewContacts(P, N, MU, centroidal_dynamics::EQUILIBRIUM_ALGORITHM_PP);
  return eq;
}

// kinematic box around each foot (same as tests/test_helper.hh)
static CP kinFeet(const std::vector<Foot>& feet) {
  MatrixXX A(6 * feet.size(), 3);
  VectorX b(6 * feet.size());
  for (size_t f = 0; f < feet.size(); ++f) {
    const Vector3& p = feet[f].p;
    A.block(6 * f, 0, 6, 3) << -1, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1, 0, 0, 0, -1, 0, 0, 1;
    b.segment(6 * f, 6) << 0.7 - p.x(), 0.7 + p.x(), 0.4 - p.y(), 0.4 + p.y(), -p.z(),
        0.9 + p.z();
  }
  return CP(A, b);
}

static CP stack(const CP& a, const CP& c) {
  MatrixXX M(a.first.rows() + c.first.rows(), 3);
  VectorX v(a.second.size() + c.second.size());
  M << a.first, c.first;
  v << a.second, c.second;
  return CP(M, v);
}

// static-equilibrium CoM constraints  A c <= b  for acceleration acc
static CP stab(const centroidal_dynamics::Equilibrium& eq, const Vector3& acc) {
  const Vector3& g = eq.m_gravity;
  centroidal_dynamics::MatrixXX Hrow;
  VectorX h;
  eq.getPolytopeInequalities(Hrow, h);
  MatrixXX H = -Hrow;
  H.rowwise().normalize();
  MatrixXX mH = eq.m_mass * H;
  MatrixXX A = mH.block(0, 3, H.rows(), 3) * (skew(g) - skew(acc));
  VectorX b = h + mH.block(0, 0, H.rows(), 3) * (g - acc);
  return CP(A, b);
}

static bool satisfies(const CP& Ab, const Vector3& x, double tol = TOL) {
  return ((Ab.first * x - Ab.second).array() <= tol).all();
}

struct Stat {
  std::string name;
  int ok = 0, valid = 0, qps = 0;
  double t_total = 0, t_qp = 0;
  std::vector<double> times;
};

int main(int argc, char** argv) {
  const int N = argc > 1 ? std::atoi(argv[1]) : 1000;
  const unsigned seed = argc > 2 ? std::atoi(argv[2]) : 0;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> U(0., 1.);
  auto u = [&](double a, double b) { return a + (b - a) * U(rng); };

  std::vector<VectorX> timings;
  const double tt[5][3] = {{0.6, 0.6, 0.6}, {0.8, 0.6, 0.8}, {0.4, 0.8, 0.4},
                           {1.0, 1.0, 1.0}, {1.2, 0.8, 1.2}};
  for (auto& t : tt) {
    VectorX v(3);
    v << t[0], t[1], t[2];
    timings.push_back(v);
  }

  Stat sQS, sD, sC, sLP;
  sQS.name = "QS (quasi-static)";
  sD.name = "CROC-D  (discretized QP, quadprog)";
  sC.name = "CROC-C  (continuous QP, quadprog)";
  sLP.name = "CROC-LP (continuous LP, glpk)";
  Stat* crocs[3] = {&sD, &sC, &sLP};
  double t_H = 0;
  int qsYes_crocYes = 0, qsYes_crocNo = 0, qsNo_crocYes = 0, qsNo_crocNo = 0;
  int nonCoplanar = 0;
  std::vector<double> ratioH;

  for (int it = 0; it < N; ++it) {
    Foot R{Vector3(0, -0.1, 0), Vector3(0, 0, 1)};
    Foot L0{Vector3(0, 0.1, 0), Vector3(0, 0, 1)};
    Foot L1{Vector3(u(-0.3, 0.7), 0.1 + u(-0.1, 0.3), 0.), Vector3(0, 0, 1)};
    if (U(rng) < 0.5) {  // non-coplanar: step up/down onto a tilted surface
      ++nonCoplanar;
      L1.p.z() = u(-0.25, 0.35);
      double ang = u(0., 35.) * M_PI / 180., dir = u(0., 2 * M_PI);
      L1.n = Vector3(std::sin(ang) * std::cos(dir), std::sin(ang) * std::sin(dir),
                     std::cos(ang));
    }
    std::vector<std::vector<Foot> > phases = {{L0, R}, {R}, {L1, R}};

    // --- equilibrium polytopes H,h (double description), timed
    auto a = clk::now();
    std::vector<centroidal_dynamics::Equilibrium*> eqs;
    for (auto& ph : phases) eqs.push_back(makeCone(ph));
    double tH = ms(a, clk::now());
    t_H += tH;

    std::vector<CP> kins;
    for (auto& ph : phases) kins.push_back(kinFeet(ph));

    ProblemData pd;
    pd.c0_ = 0.5 * (L0.p + R.p) + Vector3(u(-0.05, 0.05), u(-0.05, 0.05), u(0.6, 0.85));
    pd.c1_ = 0.5 * (L1.p + R.p) + Vector3(u(-0.05, 0.05), u(-0.05, 0.05), u(0.6, 0.85));
    pd.dc0_ = pd.dc1_ = pd.ddc0_ = pd.ddc1_ = Vector3::Zero();
    pd.constraints_.flag_ = INIT_POS | INIT_VEL | END_POS | END_VEL;
    pd.representation_ = DOUBLE_DESCRIPTION;
    for (size_t i = 0; i < 3; ++i) {
      ContactData cd(eqs[i]);
      cd.Kin_ = kins[i].first;
      cd.kin_ = kins[i].second;
      pd.contacts_.push_back(cd);
    }

    // --- QS baseline
    a = clk::now();
    CP st1 = stab(*eqs[1], Vector3::Zero());
    std::pair<MatrixXX, VectorX> Hg(Matrix3::Identity(), Vector3::Zero());
    bool qs = satisfies(stack(kins[0], stab(*eqs[0], Vector3::Zero())), pd.c0_) &&
              satisfies(stack(kins[2], stab(*eqs[2], Vector3::Zero())), pd.c1_);
    if (qs) qs = solve(stack(stack(kins[0], kins[1]), st1), Hg, Vector3::Zero()).success_;
    if (qs) qs = solve(stack(stack(kins[2], kins[1]), st1), Hg, Vector3::Zero()).success_;
    double tq = ms(a, clk::now());
    sQS.t_total += tq + tH;
    sQS.times.push_back(tq + tH);
    if (qs) ++sQS.ok;

    // --- CROC variants
    bool crocC = false;
    for (int v = 0; v < 3; ++v) {
      Stat& s = *crocs[v];
      ResultDataCOMTraj res;
      VectorX Ts;
      a = clk::now();
      for (auto& T : timings) {
        auto q = clk::now();
        if (v == 0)
          res = computeCOMTrajFixedSize(pd, T, 5);
        else
          res = computeCOMTraj(pd, T, -1,
                               v == 1 ? solvers::SOLVER_QUADPROG : solvers::SOLVER_GLPK);
        s.t_qp += ms(q, clk::now());
        ++s.qps;
        if (res.success_) {
          Ts = T;
          break;
        }
      }
      double tc = ms(a, clk::now());
      s.t_total += tc + tH;
      s.times.push_back(tc + tH);
      if (v == 1) ratioH.push_back(tH / (tc + tH));
      if (!res.success_) continue;
      ++s.ok;
      if (v == 1) crocC = true;
      // a-posteriori dense check
      bezier_t c = res.c_of_t_, ddc = c.compute_derivate(2);
      bool good = (c(0) - pd.c0_).norm() < 1e-3 && (c(c.max()) - pd.c1_).norm() < 1e-3;
      double t0 = 0;
      for (int p = 0; p < 3 && good; ++p) {
        for (double t = t0; t <= t0 + Ts[p] + 1e-9 && good; t += 0.005) {
          double tc_ = std::min(t, c.max());
          Vector3 x = c(tc_), acc = ddc(tc_);
          good = satisfies(kins[p], x, 1e-3) && satisfies(stab(*eqs[p], acc), x, 1e-2);
        }
        t0 += Ts[p];
      }
      if (good) ++s.valid;
    }
    if (qs && crocC) ++qsYes_crocYes;
    if (qs && !crocC) ++qsYes_crocNo;
    if (!qs && crocC) ++qsNo_crocYes;
    if (!qs && !crocC) ++qsNo_crocNo;

    for (auto e : eqs) delete e;
  }

  auto median = [](std::vector<double> v) {
    std::sort(v.begin(), v.end());
    return v.empty() ? 0. : v[v.size() / 2];
  };
  std::printf("[bench] N=%d random 3-phase biped transitions (seed %u), %d non-coplanar\n", N,
              seed, nonCoplanar);
  std::printf("[bench] H,h (GIWC double description, 3 phases): mean %.3f ms / transition\n",
              t_H / N);
  std::printf("[bench] %-36s %9s %9s %12s %12s %12s\n", "criterion", "feasible", "valid",
              "mean ms", "median ms", "ms/solve");
  std::printf("[bench] %-36s %8.1f%% %9s %12.3f %12.3f %12s\n", sQS.name.c_str(),
              100. * sQS.ok / N, "-", sQS.t_total / N, median(sQS.times), "-");
  for (Stat* s : crocs)
    std::printf("[bench] %-36s %8.1f%% %8.1f%% %12.3f %12.3f %12.3f\n", s->name.c_str(),
                100. * s->ok / N, s->ok ? 100. * s->valid / s->ok : 0., s->t_total / N,
                median(s->times), s->t_qp / s->qps);
  double rh = 0;
  for (double r : ratioH) rh += r;
  std::printf("[bench] CROC-C: share of time spent computing H,h: %.0f%%\n",
              100. * rh / ratioH.size());
  std::printf("[bench] QS vs CROC-C: both-feasible %d, QS-only %d, CROC-only %d, neither %d\n",
              qsYes_crocYes, qsYes_crocNo, qsNo_crocYes, qsNo_crocNo);
  bool pass = sC.ok > 0 && sC.valid == sC.ok;
  std::printf("[bench] RESULT: %s\n", pass ? "PASS" : "FAIL");
  return pass ? 0 : 1;
}
