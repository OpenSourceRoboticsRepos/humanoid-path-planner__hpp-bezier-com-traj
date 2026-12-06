---
venue: IROS
year: 2018
repo: humanoid-path-planner__hpp-bezier-com-traj
url: https://github.com/humanoid-path-planner/hpp-bezier-com-traj
commit: 3d20cac
paper: "CROC: Convex Resolution of Centroidal Dynamics Trajectories to Provide a Feasibility Criterion for the Multi Contact Planning Problem"
languages: C++, Python
ros: none
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, .dockerignore, docker/run_demo.sh, docker/croc_bench.cpp, docker/CMakeLists.txt, docker/readme_example.py
base_image: ubuntu:22.04 (+ robotpkg apt binaries of hpp-centroidal-dynamics 9.0.2, ndcurves 2.3.0, eigenpy 3.13.0, jrl-cmakemodules)
gpu_required: "no"
data: synthetic (random 3-phase biped contact transitions, flat and tilted/non-coplanar)
demo: ctest (3 C++ unit tests + Python binding test), README zero-step-capturability example, and a random contact-transition benchmark of CROC (discretized QP / continuous QP / continuous GLPK LP) vs a quasi-static criterion with a-posteriori dense validity check
run_command: docker build --progress=plain -t osrr/humanoid-path-planner__hpp-bezier-com-traj:demo . && docker run --rm --name osrr_croc osrr/humanoid-path-planner__hpp-bezier-com-traj:demo
result: success
result_detail: "ctest 4/4 passed; README example PASS; 5000 random transitions: CROC feasible 92.1% (QS 86.2%), 100% of continuous-CROC trajectories valid on a 5 ms check, 0.09 ms per QP and 1.09 ms per full test incl. H,h (paper 0.3 ms / 1.7 ms); paper's planning/HRP-2 success rates and non-linear-solver comparison not reproducible"
fixes: build this checkout against robotpkg jammy binaries instead of the README's Ubuntu 14.04 / gitlab instructions; enable USE_GLPK and Python bindings; benchmark needs -DUSE_GLPK_SOLVER=1 to see SOLVER_GLPK in the installed headers
image_size: 1.51 GB
build_minutes: 8
work_minutes: 35
date: "2026-12-06"
---

## Summary

CROC (hpp-bezier-com-traj) builds cleanly from the checked-out commit on Ubuntu 22.04. Its
dependencies come from robotpkg binaries, and only open solvers are used: the bundled
eiquadprog (`SOLVER_QUADPROG`) and GLPK (`SOLVER_GLPK`). No commercial solver is needed anywhere.
All upstream tests pass, and so does the README Python example. The paper has no tables. Its
quantitative claims are timings: "solving the QP for three consecutive contact phases takes on
average 0.3 ms; the whole feasibility test (up to 5 timing combinations) takes on average 1.7 ms,
27 % of it computing H and h". Its other numbers are planning statistics on HRP-2/HyQ scenarios
(18 % of candidate transitions rejected, 79 % of sequences without CROC contain an infeasible
transition, 17 % / 21 % warm-start gains with the non-linear solver of [25]). Those statistics
need hpp-rbprm, robot models and Carpentier's multiple-shooting solver, which is not public, so
I did not reproduce them.
I wrote a random contact-transition benchmark instead. It compares CROC with a quasi-static
criterion on the same transitions (the quasi-static check mirrors the repo's own `quasi_static`
unit test). The timings match or beat the paper's, and every continuous CROC trajectory is
dynamically valid on a dense check.

## Repository

- C++ library (`src/`, `include/hpp/bezier-com-traj/`): `computeCOMTraj` (continuous or discretized
  QP/LP over the free Bezier control point), `computeCOMTrajFixedSize` (N points per phase), `solve0step`.
- Python bindings (`python/bezier_com_traj.cpp`) via eigenpy/Boost.Python.
- Tests: `transition-quasi-static`, `transition` (about 30 cases on flat ground and stairs, each
  checked against all solvers), `bezier-symbolic`, `python/test/binding_tests.py`. Upstream
  disables `zero-step-capturability` ("hangs forever ?"), and `compare_pin_inv_dyn.py` needs the
  unavailable pinocchio_inv_dyn.
- Upstream ships nix/dockgen files but no Dockerfile.

## Steps

1. Read the README, CMakeLists, tests, and the HAL preprint (hal-01726155v1) to get the claims.
2. robotpkg jammy ships `hpp-centroidal-dynamics` 9.0.2, the same version as this repo, plus
   ndcurves 2.3.0, eigenpy 3.13.0 and jrl-cmakemodules. I installed those as binaries and built
   this checkout from source with `-DUSE_GLPK=ON -DBUILD_PYTHON_INTERFACE=ON -DBUILD_TESTING=ON`
   (make -j3), then installed it to /opt/openrobots.
3. Wrote `docker/croc_bench.cpp`, built against the installed package:
   - Each sample has 3 phases: both feet, right foot only, both feet with the left foot moved by
     dx in [-0.3, 0.7] and dy in [-0.1, 0.3] m. In half the samples the left foot also gets
     dz in [-0.25, 0.35] m and a surface tilt of 0-35 deg (non-coplanar contacts).
   - Contacts are 0.2172 x 0.138 m rectangles, mu = 0.5, mass 50 kg. The kinematic boxes are the
     same as in the tests. Initial and final CoM are 0.6-0.85 m above the support, at rest.
   - The CroC variants are the discretized QP (5 points per phase), the continuous QP (quadprog)
     and the continuous LP (GLPK). Each tries the same 5 phase-duration triples in sequence until
     one succeeds: (0.6,0.6,0.6), (0.8,0.6,0.8), (0.4,0.8,0.4), (1,1,1), (1.2,0.8,1.2). The paper
     does not list its 5 timing combinations, so these are my choice.
   - The quasi-static baseline asks for a CoM in static equilibrium for the single-support phase,
     inside kin(phase0)∩kin(phase1) and inside kin(phase1)∩kin(phase2). c0 and c1 must also be
     statically stable.
   - Validation: every returned trajectory is checked every 5 ms against the kinematic and GIWC
     (gravito-inertial wrench cone) constraints of its active phase.
4. First build error: `'SOLVER_GLPK' is not a member of 'solvers'` in the benchmark. The enum
   value is guarded by `USE_GLPK_SOLVER`, which the installed CMake config does not export, so I
   added `target_compile_definitions(croc_bench PRIVATE USE_GLPK_SOLVER=1)`. The rebuild succeeded.
   The only warnings were `-Wignored-qualifiers` in flags.hh.
5. Ran the default demo (N=1000, seed 0) and a 5000-transition run (seed 1).
   Host load average was about 7-8 during the runs (other replications running in parallel);
   CPU only.

## Result

Default `docker run` (load average 7.9):
```
1/4 Test #1: transition-quasi-static ..........   Passed    0.17 sec
2/4 Test #2: transition .......................   Passed    1.24 sec
3/4 Test #3: bezier-symbolic ..................   Passed    0.78 sec
4/4 Test #4: binding_tests.py .................   Passed    0.12 sec
100% tests passed, 0 tests failed out of 4
[readme] zeroStepCapturability success=True in 0.05 ms; c(0)=[0. 0. 1.], c(T)=[5.82e-03 2.6e-19 9.9994e-01], |dc(T)|=0.00e+00
[readme] with dc0=3 m/s: success=False (expected False)
[bench] N=1000 random 3-phase biped transitions (seed 0), 535 non-coplanar
[bench] QS (quasi-static)                        85.7%         -        1.075        1.298            -
[bench] CROC-D  (discretized QP, quadprog)       91.9%     99.7%        1.157        1.392        0.075
[bench] CROC-C  (continuous QP, quadprog)        91.9%    100.0%        1.197        1.406        0.103
[bench] CROC-LP (continuous LP, glpk)            91.9%    100.0%        2.313        2.295        0.906
[demo] RESULT: PASS
```
`croc_bench 5000 1` (load average 7.3-8.1):
```
[bench] H,h (GIWC double description, 3 phases): mean 0.962 ms / transition
[bench] criterion                             feasible     valid      mean ms    median ms     ms/solve
[bench] QS (quasi-static)                        86.2%         -        0.977        0.658            -
[bench] CROC-D  (discretized QP, quadprog)       92.2%     99.3%        1.048        0.692        0.063
[bench] CROC-C  (continuous QP, quadprog)        92.1%    100.0%        1.091        0.784        0.093
[bench] CROC-LP (continuous LP, glpk)            92.1%    100.0%        2.106        1.467        0.826
[bench] CROC-C: share of time spent computing H,h: 88%
[bench] QS vs CROC-C: both-feasible 4301, QS-only 11, CROC-only 302, neither 386
```
Comparison with the paper:

| quantity | paper (Xeon E5-1630 v3) | here (shared host, load ~8) |
|---|---|---|
| one QP, 3 phases | 0.3 ms | 0.093 ms (continuous, quadprog); 0.063 ms (discretized); 0.83 ms (GLPK LP) |
| full test incl. H,h, up to 5 timings | 1.7 ms | 1.09 ms mean (0.78 median) |
| share of time on H,h | 27 % | 88 % |

- Single-QP and full-test times are within the paper's numbers, and faster.
- The H,h share is much higher than the paper's 27 %. On these simple transitions the first
  timing triple almost always succeeds, so very little QP time is spent. The paper's scenarios
  presumably needed more QPs per test.
- CROC accepts about 6 percentage points more transitions than the quasi-static criterion: 302
  of 5000 transitions are feasible only through dynamic motion.
- CROC rejects only 11 of 5000 that the quasi-static test accepts (0.2 %). That is consistent with
  the paper's statement that CROC is conservative, with few false negatives.
- The discretized variant gives 0.3-0.7 % trajectories that violate constraints between
  collocation points. The continuous formulation gives none, which supports the paper's
  continuous-guarantee argument.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/humanoid-path-planner__hpp-bezier-com-traj.git
cd humanoid-path-planner__hpp-bezier-com-traj
docker build --progress=plain -t osrr/humanoid-path-planner__hpp-bezier-com-traj:demo .
docker run --rm --name osrr_croc osrr/humanoid-path-planner__hpp-bezier-com-traj:demo
docker run --rm osrr/humanoid-path-planner__hpp-bezier-com-traj:demo /croc/build/docker/croc_bench 5000 1
```
Logs: /data/ecervera/replication_scratch/humanoid-path-planner__hpp-bezier-com-traj/{build.log,run1.log,run_bench5000.log}

## Limitations / notes

- I did not reproduce the paper's planning experiments: HRP-2/HyQ scenarios with hpp-rbprm,
  18 % rejected transitions, 16 % planner failure, 79 % infeasible sequences without CROC, and
  warm-start gains with [25]. They need the HPP-RBPRM planner stack, robot models and
  Carpentier's non-linear multiple-shooting solver. That solver is not available as open source,
  so the non-convex baseline could not be run.
- The benchmark transitions are synthetic, so feasibility rates depend on the sampling ranges I
  chose and are not comparable one-to-one with the paper.
- The quasi-static baseline is a reconstruction, modelled on the repo's own test.
- cddlib prints "numerical instability ... ill formed polytope" for a few tilted contact sets:
  19 times in the 1000-sample run and 78 times in the 5000-sample run. Those phases come out
  empty or ill-formed, and all criteria then reject the transition.
- Upstream's `zero-step-capturability` C++ test stays disabled, as upstream left it. Zero-step
  capturability is exercised through the Python README example and binding_tests.
- Timings were taken on a shared host (load average 7-8, other replications running); no GPU used
  or needed.
