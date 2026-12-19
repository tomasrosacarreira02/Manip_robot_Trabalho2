"""Validation of the forward kinematics in the simulator.

For each commanded q: move the arm, read the measured q and the pose of the dummy tool (TCP) published by the
simulator, and compute two errors:
  - FK error: FK(q_measured) vs the simulator pose. It checks the DH model only: given the true joint angles,
    does the FK predict where the TCP is? This is the validation of the FK.
  - positioning error: FK(q_commanded) vs the simulator pose. It shows whether the simulator took the arm where
    it was asked (joint controller, gravity, collisions); it is not an FK error.

Validation of the inverse kinematics, in the same way (Section 4.4): a random q gives a reachable desired pose
T_d = FK(q); the IK gives q_IK, which is sent to the simulator. Two errors:
  - IK error: FK(q_IK) vs T_d. Does the IK find joint angles that give the desired pose?
  - positioning error: the simulator pose vs T_d. Does the arm reach the desired pose (includes the error of the
    joint controller)?
"""
import csv
import os

import numpy as np

from bravo7.dh_params import N_JOINTS, Q_MAX, Q_MIN
from bravo7.fk import fk, fk_frames
from bravo7.ik import ik
from bravo7.trajectory import follow_joints

REACHED_TOL_DEG = 1.0     # the arm reached q_cmd if no joint is further than this (it can be blocked by a collision)
SAFE_Z_MIN = 0.0          # m, safe filter: the arm stays above the base plane (z of frame 0)
SAFE_DIST_MIN = 0.12      # m, safe filter: minimum distance from the wrist and gripper to the links near the base


def pose_error(T_a, T_b):
    """Position error (mm) and orientation error (deg) between two poses (Section 2.3): e_p = |p_b - p_a| and
    e_R = angle of R_b R_a^T, the rotation that takes R_a to R_b."""
    e_pos = 1000.0 * np.linalg.norm(T_b[:3, 3] - T_a[:3, 3])
    R = T_b[:3, :3] @ T_a[:3, :3].T
    # atan2 is accurate for small angles, unlike arccos((trace - 1) / 2)
    sin_term = 0.5 * np.linalg.norm([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    e_rot = np.degrees(np.arctan2(sin_term, (np.trace(R) - 1.0) / 2.0))
    return e_pos, e_rot


def segment_points(origins, first, last, n=20):
    """Points along the segments o_first -> ... -> o_last (each link approximated by a straight segment)."""
    s = np.linspace(0.0, 1.0, n)[:, None]
    return np.vstack([origins[i] + s * (origins[i + 1] - origins[i]) for i in range(first, last)])


def is_safe(q):
    """Simple collision filter, computed with the FK before moving (conservative, not a guarantee).

    Each link is approximated by the segment between consecutive frame origins. q is accepted if
      - every point of o_1 -> ... -> o_6 lies above the base plane (upper hemisphere, away from the pedestal);
      - the wrist and gripper (o_4 -> o_5 -> o_6) are at least SAFE_DIST_MIN from the links near the base
        (o_0 -> o_1 -> o_2), so the arm does not fold onto itself.
    """
    origins = [T[:3, 3] for T in fk_frames(q)]                         # o_0 ... o_6
    if segment_points(origins, 1, 6)[:, 2].min() <= SAFE_Z_MIN:
        return False
    near_base, gripper = segment_points(origins, 0, 2), segment_points(origins, 4, 6)
    dist = np.linalg.norm(near_base[:, None, :] - gripper[None, :, :], axis=2).min()
    return bool(dist >= SAFE_DIST_MIN)


def random_q(n, seed=None, margin_deg=5.0, safe=False):
    """n random configurations (n x 6, rad), uniform within the joint limits minus a margin at each end.
    With safe=True, configurations that fail is_safe are drawn again."""
    rng = np.random.default_rng(seed)
    margin = np.radians(margin_deg)
    qs = []
    while len(qs) < n:
        q = rng.uniform(Q_MIN + margin, Q_MAX - margin)
        if not safe or is_safe(q):
            qs.append(q)
    return np.array(qs)


def validate_q(arm, q_cmd, stop_event=None):
    """Move to q_cmd and compare the TCP pose of the simulator with FK(q_measured). Returns a dict."""
    q_meas, settled = follow_joints(arm, q_cmd, stop_event=stop_event)
    T_sim = arm.read_tcp()
    q_meas = arm.read_q()                         # q of the same instant as the TCP pose (arm stopped)
    T_fk = fk(q_meas)
    e_pos, e_rot = pose_error(T_fk, T_sim)
    q_cmd = np.asarray(q_cmd, dtype=float)
    e_pos_cmd, e_rot_cmd = pose_error(fk(q_cmd), T_sim)
    reached = bool(np.degrees(np.abs(q_cmd - q_meas)).max() < REACHED_TOL_DEG)
    return {"q_cmd": q_cmd, "q_meas": q_meas, "settled": settled, "reached": reached,
            "T_fk": T_fk, "T_sim": T_sim, "e_pos_mm": e_pos, "e_rot_deg": e_rot,
            "e_pos_cmd_mm": e_pos_cmd, "e_rot_cmd_deg": e_rot_cmd}


def validate_ik(arm, q_target, stop_event=None):
    """Desired pose T_d = FK(q_target); q_IK = IK(T_d); move to q_IK and compare FK(q_IK) and the TCP pose of the
    simulator with T_d. Returns a dict (errors NaN and no motion if the IK finds no solution)."""
    q_target = np.asarray(q_target, dtype=float)
    T_d = fk(q_target)
    q_ik, status, sigma_min = ik(T_d)
    result = {"q_target": q_target, "T_d": T_d, "q_ik": q_ik, "status": status, "sigma_min": sigma_min,
              "settled": False, "reached": False, "T_sim": np.full((4, 4), np.nan),
              "e_ik_pos_mm": np.nan, "e_ik_rot_deg": np.nan, "e_pos_mm": np.nan, "e_rot_deg": np.nan}
    if q_ik is None:
        return result
    # IK error: e_p = |p_d - p_IK|, e_R = angle of R_d R_IK^T
    result["e_ik_pos_mm"], result["e_ik_rot_deg"] = pose_error(fk(q_ik), T_d)
    q_meas, settled = follow_joints(arm, q_ik, stop_event=stop_event)
    T_sim = arm.read_tcp()
    q_meas = arm.read_q()
    # Positioning error: e_p = |p_d - p_sim|, e_R = angle of R_d R_sim^T
    result["e_pos_mm"], result["e_rot_deg"] = pose_error(T_sim, T_d)
    result.update(settled=settled, T_sim=T_sim,
                  reached=bool(np.degrees(np.abs(q_ik - q_meas)).max() < REACHED_TOL_DEG))
    return result


def run_batch(arm, qs, on_result=None, stop_event=None, validate=validate_q):
    """Validate every q in qs with validate (validate_q: FK, validate_ik: IK). on_result(k, result) is called after
    each one; stops early if stop_event is set."""
    results = []
    for k, q in enumerate(qs):
        if stop_event is not None and stop_event.is_set():
            break
        result = validate(arm, q, stop_event)
        results.append(result)
        if on_result is not None:
            on_result(k, result)
    return results


def summary(results):
    """Mean and maximum of the FK errors and of the positioning errors (mm, deg)."""
    e_pos = np.array([r["e_pos_mm"] for r in results])
    e_rot = np.array([r["e_rot_deg"] for r in results])
    e_pos_cmd = np.array([r["e_pos_cmd_mm"] for r in results])
    e_rot_cmd = np.array([r["e_rot_cmd_deg"] for r in results])
    return {"n": len(results), "n_settled": sum(r["settled"] for r in results),
            "n_reached": sum(r["reached"] for r in results),
            "pos_mean": e_pos.mean(), "pos_max": e_pos.max(), "rot_mean": e_rot.mean(), "rot_max": e_rot.max(),
            "pos_cmd_mean": e_pos_cmd.mean(), "pos_cmd_max": e_pos_cmd.max(),
            "rot_cmd_mean": e_rot_cmd.mean(), "rot_cmd_max": e_rot_cmd.max()}


def save_csv(results, path):
    """One row per configuration: commanded and measured q (deg), TCP positions (mm), FK and positioning errors."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    header = ([f"q{i}_cmd_deg" for i in range(1, 7)] + [f"q{i}_meas_deg" for i in range(1, 7)] + ["settled", "reached"]
              + [f"{c}_fk_mm" for c in "xyz"] + [f"{c}_sim_mm" for c in "xyz"] + ["e_pos_mm", "e_rot_deg", "e_pos_cmd_mm", "e_rot_cmd_deg"])
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for r in results:
            writer.writerow([*np.round(np.degrees(r["q_cmd"]), 4), *np.round(np.degrees(r["q_meas"]), 4),
                             int(r["settled"]), int(r["reached"]), *np.round(1000 * r["T_fk"][:3, 3], 4),
                             *np.round(1000 * r["T_sim"][:3, 3], 4),
                             round(r["e_pos_mm"], 5), round(r["e_rot_deg"], 5),
                             round(r["e_pos_cmd_mm"], 5), round(r["e_rot_cmd_deg"], 5)])


def summary_ik(results):
    """Number of IK solutions and mean and maximum of the IK errors and of the positioning errors (mm, deg)."""
    solved = [r for r in results if r["q_ik"] is not None]
    out = {"n": len(results), "n_solved": len(solved), "n_settled": sum(r["settled"] for r in results),
           "n_reached": sum(r["reached"] for r in results)}
    for key in ("e_ik_pos_mm", "e_ik_rot_deg", "e_pos_mm", "e_rot_deg"):
        v = np.array([r[key] for r in solved]) if solved else np.array([np.nan])
        out[key + "_mean"], out[key + "_max"] = v.mean(), v.max()
    return out


def save_csv_ik(results, path):
    """One row per desired pose: q that gave T_d, q_IK (deg), IK status, desired and simulator TCP positions (mm),
    IK and positioning errors."""
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    header = ([f"q{i}_target_deg" for i in range(1, 7)] + [f"q{i}_ik_deg" for i in range(1, 7)]
              + ["status", "sigma_min", "settled", "reached"] + [f"{c}_d_mm" for c in "xyz"]
              + [f"{c}_sim_mm" for c in "xyz"] + ["e_ik_pos_mm", "e_ik_rot_deg", "e_pos_mm", "e_rot_deg"])
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(header)
        for r in results:
            q_ik = r["q_ik"] if r["q_ik"] is not None else np.full(N_JOINTS, np.nan)
            sigma_min = r["sigma_min"] if r["sigma_min"] is not None else np.nan
            writer.writerow([*np.round(np.degrees(r["q_target"]), 4), *np.round(np.degrees(q_ik), 4),
                             r["status"], round(float(sigma_min), 5), int(r["settled"]), int(r["reached"]),
                             *np.round(1000 * r["T_d"][:3, 3], 4), *np.round(1000 * r["T_sim"][:3, 3], 4),
                             *(round(float(r[k]), 6) for k in ("e_ik_pos_mm", "e_ik_rot_deg", "e_pos_mm", "e_rot_deg"))])
