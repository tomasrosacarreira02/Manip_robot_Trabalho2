"""Check the DH forward kinematics against the joint chain of the simulator model, without the simulator.

DEBUG ONLY - not needed to run the project. It is a quick check of the DH table that runs without Isaac Sim;
the validation of the FK is done in the simulator. It can be deleted together with
simulator/export_joint_chain.py and simulator/isaac_joint_chain.json, which only serve this script.

The reference pose of the TCP is computed by chaining the joints exactly as Isaac Sim defines them
(simulator/isaac_joint_chain.json, written by simulator/export_joint_chain.py): for each joint,
    T_child = T_parent * Frame0 * Rot_z(q) * Frame1^-1,
then the TCP point is added in the last link. This chain does not use the DH table, so the comparison is
independent. Tested: q = 0 and N_RANDOM random configurations within the joint limits.

Run from the project folder:  python3 scripts/test_fk_offline.py
"""
import json
import os
import sys

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from bravo7.dh_params import Q_MAX, Q_MIN   # noqa: E402
from bravo7.fk import fk                    # noqa: E402

CHAIN_FILE = os.path.join(ROOT, "simulator", "isaac_joint_chain.json")
N_RANDOM = 1000
SEED = 0
TOL_POS_MM = 0.1      # accepted position error
TOL_ROT_DEG = 0.05    # accepted orientation error


def transform(pos, quat_wxyz):
    """Homogeneous transformation from a position and a quaternion (w, x, y, z).

    The quaternion is normalised first: the USD stores it in single precision, and a norm slightly
    different from 1 would give a rotation matrix that is not exactly orthonormal.
    """
    w, x, y, z = np.asarray(quat_wxyz, dtype=float) / np.linalg.norm(quat_wxyz)
    T = np.eye(4)
    T[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]
    T[:3, 3] = pos
    return T


def rot_z(angle):
    c, s = np.cos(angle), np.sin(angle)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    return T


def isaac_tcp(chain, q):
    """Pose of the TCP in the base frame, from the simulator joint chain, with the DH tool orientation.

    The simulator's last link has its x axis along the finger opening; the DH tool frame has the opening
    along y_6, i.e. it is the link frame rotated by +90 deg about the approach axis z.
    """
    T = np.eye(4)                                     # base_link = frame 0
    for joint, qi in zip(chain["joints"], q):
        assert joint["axis"] == "Z", "the chain assumes rotation about the joint frame z axis"
        frame0 = transform(joint["pos0"], joint["quat0_wxyz"])
        frame1 = transform(joint["pos1"], joint["quat1_wxyz"])
        T = T @ frame0 @ rot_z(qi) @ np.linalg.inv(frame1)
    tcp = np.eye(4)
    tcp[:3, 3] = chain["tcp"]["pos"]
    return T @ tcp @ rot_z(np.pi / 2)


def errors(T_dh, T_ref):
    """Position error (mm) and orientation error (deg, angle of the relative rotation)."""
    e_pos = 1000.0 * np.linalg.norm(T_dh[:3, 3] - T_ref[:3, 3])
    R = T_dh[:3, :3].T @ T_ref[:3, :3]
    # angle of R; atan2 is accurate for small angles, unlike arccos((trace - 1) / 2)
    sin_term = 0.5 * np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    e_rot = np.degrees(np.arctan2(sin_term, (np.trace(R) - 1.0) / 2.0))
    return e_pos, e_rot


def main():
    with open(CHAIN_FILE) as f:
        chain = json.load(f)

    # 1) Zero configuration
    q0 = np.zeros(6)
    T_dh, T_ref = fk(q0), isaac_tcp(chain, q0)
    np.set_printoptions(precision=2, suppress=True)
    print("q = 0")
    print(f"  TCP position, DH FK      : {1000 * T_dh[:3, 3]} mm")
    print(f"  TCP position, Isaac chain: {1000 * T_ref[:3, 3]} mm")
    e0 = errors(T_dh, T_ref)
    print(f"  error: {e0[0]:.4f} mm, {e0[1]:.4f} deg")

    # 2) Random configurations within the joint limits
    rng = np.random.default_rng(SEED)
    qs = rng.uniform(Q_MIN, Q_MAX, size=(N_RANDOM, 6))
    errs = np.array([errors(fk(q), isaac_tcp(chain, q)) for q in qs])
    worst = int(np.argmax(errs[:, 0]))
    print(f"\n{N_RANDOM} random configurations")
    print(f"  position error   : mean {errs[:, 0].mean():.4f} mm, max {errs[:, 0].max():.4f} mm")
    print(f"  orientation error: mean {errs[:, 1].mean():.4f} deg, max {errs[:, 1].max():.4f} deg")
    print(f"  worst q (deg): {np.degrees(qs[worst])}")

    ok = e0[0] < TOL_POS_MM and e0[1] < TOL_ROT_DEG and errs[:, 0].max() < TOL_POS_MM \
        and errs[:, 1].max() < TOL_ROT_DEG
    print(f"\n{'PASS' if ok else 'FAIL'} (tolerance {TOL_POS_MM} mm, {TOL_ROT_DEG} deg)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
