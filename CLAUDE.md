# CLAUDE.md

## What this is

`hpp-bezier-com-traj` (LAAS-CNRS, Fernbach & Tonneau) implements **CROC** (IROS 2018, "Convex
Resolution Of Centroidal dynamics trajectories to provide a feasibility criterion for the multi
contact planning problem"). Given 1-3 consecutive contact phases (each a GIWC polytope from
`hpp-centroidal-dynamics` + kinematic CoM constraints) and initial/final CoM states, it searches a
CoM trajectory parameterised as a Bezier curve with a single free control point `y`, which makes
the centroidal dynamics constraints linear -> one small QP/LP. Feasible QP = feasible transition.
Also provides zero-step capturability (`solve0step` / `zeroStepCapturability`).

## Build

Dependencies: `hpp-centroidal-dynamics`, `ndcurves`, `jrl-cmakemodules` (fetched if absent),
optional GLPK (`-DUSE_GLPK=ON`, enables `SOLVER_GLPK`), `eigenpy` for the Python bindings.
```
cmake -S . -B build -DUSE_GLPK=ON -DBUILD_PYTHON_INTERFACE=ON && cmake --build build -j3
ctest --test-dir build
```
Solvers: `SOLVER_QUADPROG` (bundled eiquadprog-fast) and `SOLVER_GLPK`. No commercial solver.

## Architecture

- `include/hpp/bezier-com-traj/solve.hh` -- API: `solve0step`, `computeCOMTraj(pData, Ts, timeStep, solver)`
  (timeStep=-1 -> continuous formulation), `computeCOMTrajFixedSize` (discretized, N points/phase).
- `data.hh` -- `ContactData` (Equilibrium*, Kin_/kin_, Ang_/ang_), `ProblemData`, `ResultDataCOMTraj` (`c_of_t_` Bezier).
- `src/computeCOMTraj.cpp` -- builds the QP over the free waypoint(s); `src/solve_0_step.cpp` zero-step.
- `waypoints/*.hh` + `src/waypoints_definition.cpp` -- symbolic Bezier control points per constraint flag set.
- `src/eiquadprog-fast.cpp`, `src/glpk-wrapper.cpp`, `src/solver-abstract.cpp` -- solvers.
- `tests/` -- Boost unit tests (`transition`, `transition-quasi-static`, `bezier-symbolic`;
  `zero-step-capturability` disabled upstream as "hangs forever").
- `python/` -- Boost.Python bindings (`hpp_bezier_com_traj`), `python/test/binding_tests.py`.

## Docker (replication add-on)

`Dockerfile` (Ubuntu 22.04 + robotpkg binaries of the deps, this checkout built from source with
GLPK + Python) and `docker/`:
- `docker/run_demo.sh` (default CMD): ctest, `docker/readme_example.py`, `docker/croc_bench.cpp`.
- `docker/croc_bench.cpp`: random 3-phase biped transitions (flat + tilted/non-coplanar), compares a
  quasi-static criterion with CROC (discretized QP, continuous QP, continuous LP/GLPK), 5 phase-timing
  triples per transition, timing + a-posteriori dense validity check.
```
docker build --progress=plain -t osrr/humanoid-path-planner__hpp-bezier-com-traj:demo .
docker run --rm --name osrr_croc osrr/humanoid-path-planner__hpp-bezier-com-traj:demo
docker run --rm -e BENCH_N=5000 osrr/humanoid-path-planner__hpp-bezier-com-traj:demo
```

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/humanoid-path-planner__hpp-bezier-com-traj:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/humanoid-path-planner__hpp-bezier-com-traj:demo osrr/humanoid-path-planner__hpp-bezier-com-traj:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
