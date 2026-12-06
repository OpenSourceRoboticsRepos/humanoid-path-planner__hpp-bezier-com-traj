# README "Zero step capturability" example + a 3-phase transition through the Python bindings.
import time

import ndcurves  # noqa - registers ndcurves::bezier_curve
import numpy as np
from hpp_bezier_com_traj import SOLVER_QUADPROG, zeroStepCapturability
from hpp_centroidal_dynamics import Equilibrium, EquilibriumAlgorithm

eq = Equilibrium("test", 54.0, 4)
P = np.array([[x, y, 0] for x in [-0.05, 0.05] for y in [-0.1, 0.1]])
N = np.array([[0.0, 0.0, 1.0]] * 4)
eq.setNewContacts(P, N, 0.3, EquilibriumAlgorithm.EQUILIBRIUM_ALGORITHM_PP)
c0, dc0, l0 = np.array([0.0, 0.0, 1.0]), np.array([0.1, 0.0, 0.0]), np.zeros(3)
T, tstep = 1.2, -1.0
t = time.perf_counter()
res = zeroStepCapturability(eq, c0, dc0, l0, False, T, tstep)
dt = (time.perf_counter() - t) * 1e3
dc = res.c_of_t.compute_derivate(1)
print(f"[readme] zeroStepCapturability success={res.success} in {dt:.2f} ms; "
      f"c(0)={res.c_of_t(0)}, c(T)={res.c_of_t(res.c_of_t.max())}, |dc(T)|={np.linalg.norm(dc(dc.max())):.2e}")

# too fast initial velocity: cannot stop within these contacts
res2 = zeroStepCapturability(eq, c0, np.array([3.0, 0.0, 0.0]), l0, False, T, tstep)
print(f"[readme] with dc0=3 m/s: success={res2.success} (expected False)")
ok = res.success and np.linalg.norm(dc(dc.max())) < 1e-6 and not res2.success
print(f"[readme] RESULT: {'PASS' if ok else 'FAIL'}")
raise SystemExit(0 if ok else 1)
