"""Check the geometric Jacobian against the numerical derivative of the forward kinematics, without the simulator.

DEBUG ONLY - not needed to run the project and not part of the report. It isolates the Jacobian when the
inverse kinematics or the trajectories misbehave: if this check passes, the problem is elsewhere.

For each configuration q and each joint i, the joint is moved by +h and -h and the column j_i is estimated
by central differences of the FK:
    linear part:   (p(q + h e_i) - p(q - h e_i)) / (2h)
    angular part:  from dR = R(q + h e_i) R(q - h e_i)^T ~ I + [w]x 2h, w = vee of the skew part of dR / (2h)
The estimate is compared with jacobian(q). Tested: q = 0 (also against J(0) written in the report) and
N_RANDOM random configurations within the joint limits.

Run from the project folder:  python3 scripts/test_jacobian_offline.py
"""
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from bravo7.dh_params import N_JOINTS        # noqa: E402
from bravo7.fk import fk                     # noqa: E402
from bravo7.jacobian import jacobian         # noqa: E402
from bravo7.validation import random_q       # noqa: E402

N_RANDOM = 1000
SEED = 0
H = 1e-6              # rad, joint step of the finite differences
TOL = 1e-6            # accepted max |J - J_num| (m/rad for the linear part, rad/rad for the angular part)

# J(0) as written in the report (Section 3.1), linear part in mm/rad
J0_REPORT = np.array([
    [0.06, 0,      0,      0.05, 0,      0.14],
    [2.50, 832.85, 543.30, 0.45, 343.60, 0],
    [0,    46.06,  40.85,  0,    40.85,  0],
    [0,    -1,     -1,     0,    -1,     0],
    [0,    0,      0,      0,    0,      0],
    [1,    0,      0,      1,    0,      1],
])


def numerical_jacobian(q, h=H):
    """Jacobian (6 x 6) estimated by central differences of the FK."""
    J = np.zeros((6, N_JOINTS))
    for i in range(N_JOINTS):
        dq = np.zeros(N_JOINTS)
        dq[i] = h
        T_plus, T_minus = fk(q + dq), fk(q - dq)
        J[:3, i] = (T_plus[:3, 3] - T_minus[:3, 3]) / (2 * h)
        dR = T_plus[:3, :3] @ T_minus[:3, :3].T
        J[3:, i] = np.array([dR[2, 1] - dR[1, 2], dR[0, 2] - dR[2, 0], dR[1, 0] - dR[0, 1]]) / (4 * h)
    return J


def main():
    q0 = np.zeros(N_JOINTS)
    J0 = jacobian(q0)
    err0 = np.abs(J0 - numerical_jacobian(q0)).max()
    J0_mm = J0.copy()
    J0_mm[:3] *= 1000.0
    err_report = np.abs(J0_mm - J0_REPORT).max()
    print(f"q = 0: max |J - J_num| = {err0:.2e}, max |J - J(0) of the report| = {err_report:.3f} (rounding 0.005)")

    worst, worst_q = 0.0, None
    for q in random_q(N_RANDOM, seed=SEED):
        err = np.abs(jacobian(q) - numerical_jacobian(q)).max()
        if err > worst:
            worst, worst_q = err, q
    print(f"{N_RANDOM} random q: max |J - J_num| = {worst:.2e} at q = {np.round(np.degrees(worst_q), 1)} deg")

    ok = err0 < TOL and worst < TOL and err_report < 0.006
    print("PASS" if ok else "FAIL")
    return ok


if __name__ == "__main__":
    raise SystemExit(0 if main() else 1)
