"""Window to use the Bravo 7 kinematics with the course simulator.

Tabs:
  FK      set q (slider or value), compute the predicted TCP pose, send q to the simulator and compare
  Batch   N random configurations: move, measure, compare with the FK (mode FK); or desired poses FK(q) solved by
          the IK and sent to the simulator (mode IK); table, summary and CSV file
  Gripper open / close / set the gripper angle
  IK      desired TCP pose (position, approach z and x) -> joint angles; move there in joint space
  Path    straight line or circular arc of the TCP; deviation from the path and final error, saved as CSV
  Pick    pick-and-place of a tube: grasp at its centre, approach vector and tube axis
The bar at the bottom shows, live, whether the simulator answers, the measured q and the TCP pose it publishes.
Without the simulator the window still computes the FK.

Run from the project folder:
    source /opt/ros/jazzy/setup.bash
    python3 scripts/bravo7_gui.py
"""
import argparse
import csv
import os
import queue
import sys
import threading
import time
import tkinter as tk
from tkinter import ttk

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)

from bravo7.dh_params import N_JOINTS, Q_MAX, Q_MIN               # noqa: E402
from bravo7.fk import fk                                          # noqa: E402
from bravo7.ik import ik                                          # noqa: E402
from bravo7.pick_place import (D_A, SCENE_A, SCENE_P_G, SCENE_T, grasp_orientation,  # noqa: E402
                                pick_and_place)
from bravo7.trajectory import (K_N, K_O, V_NOM, follow_circle, follow_joints, follow_line,  # noqa: E402
                               rotation_matrix)
from bravo7.ros_io import (DOMAIN_ID, GRIPPER_CLOSED, GRIPPER_MAX, GRIPPER_MIN, GRIPPER_OPEN,  # noqa: E402
                            Bravo7ROS)
from bravo7 import validation                                     # noqa: E402

RESULTS_DIR = os.path.join(ROOT, "results")
MONO = ("DejaVu Sans Mono", 10)
POLL_MS = 100            # how often the window reads results from the worker threads
STATUS_MS = 250          # how often the status bar is refreshed


def format_pose(T):
    """Position (mm) and rotation matrix of a 4x4 pose, as text."""
    p = 1000.0 * T[:3, 3]
    rows = "\n".join("    [" + "  ".join(f"{v:+.4f}" for v in row) + "]" for row in T[:3, :3])
    return f"  p (mm) = [{p[0]:9.2f} {p[1]:9.2f} {p[2]:9.2f}]\n  R =\n{rows}"


def format_q(q):
    return "[" + "  ".join(f"{v:7.2f}" for v in np.degrees(q)) + "] deg"


def vector_entry(parent, label, values, width=8, entries=None):
    """A label and three entries (x, y, z); returns the three StringVars. If a list entries is given, the three
    entry widgets are added to it (to enable or disable them later)."""
    row = ttk.Frame(parent)
    row.pack(anchor="w", pady=1)
    ttk.Label(row, text=label, width=30).pack(side="left")
    variables = []
    for v in values:
        var = tk.StringVar(value=str(v))
        entry = ttk.Entry(row, textvariable=var, width=width)
        entry.pack(side="left", padx=2)
        if entries is not None:
            entries.append(entry)
        variables.append(var)
    return variables


def read_vector(variables, name):
    """The three values of a vector_entry as an array, or ValueError with the name of the field."""
    try:
        # the typographic minus sign (U+2212), common when values are copied from a text, is accepted too
        return np.array([float(var.get().replace("\u2212", "-")) for var in variables])
    except ValueError:
        raise ValueError(f"{name}: three numbers are needed")


def set_vector(variables, values, decimals=4):
    for var, v in zip(variables, values):
        var.set(f"{v:.{decimals}f}")


def orientation(z, x):
    """Orientation R = [x y z] of the tool from its axis z (where it points) and x. x is made perpendicular to z by
    removing its component along z, so that values with a few decimals (or a slightly different z) can be used."""
    if np.linalg.norm(z) < 1e-9 or np.linalg.norm(x) < 1e-9:
        raise ValueError("z and x cannot be zero")
    z = z / np.linalg.norm(z)
    x = x - (x @ z) * z
    if np.linalg.norm(x) < 0.1:
        raise ValueError("x cannot be (almost) parallel to z")
    return grasp_orientation(z, x)


def save_log(log, path):
    """CSV of a trajectory log: time (s), TCP position (mm), deviation from the path (mm), measured q (deg)."""
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["t_s", "x_mm", "y_mm", "z_mm", "e_mm"] + [f"q{i}_deg" for i in range(1, 7)])
        for t, p, e, q in zip(log["t"], log["P_r"], log["e"], log["q"]):
            writer.writerow([round(t, 4), *np.round(1000 * p, 4), round(1000 * e, 4), *np.round(np.degrees(q), 4)])


def log_summary(log):
    """End, duration, maximum and RMS deviation from the path and final error of a trajectory log, as text."""
    if len(log["e"]) == 0:
        return f"end: {log['end']} (the arm did not move)"
    e = 1000 * log["e"]
    return (f"end: {log['end']}, duration {log['t'][-1]:.1f} s, {len(e)} control periods\n"
            f"deviation from the path: max {e.max():.2f} mm, RMS {np.sqrt(np.mean(e ** 2)):.2f} mm\n"
            f"final error |P_f - P_r|: {1000 * log['final_error']:.2f} mm")


class App(tk.Tk):
    def __init__(self, domain_id):
        super().__init__()
        self.title("Bravo 7 - kinematics")
        self.arm = Bravo7ROS(node_name="bravo7_gui", domain_id=domain_id)
        self.events = queue.Queue()          # (function, args) posted by worker threads, run in the window
        self.action_buttons = []             # buttons that move the arm, disabled while it moves
        self.busy = False
        self.stop_event = threading.Event()

        tabs = ttk.Notebook(self)
        tabs.pack(fill="both", expand=True, padx=6, pady=6)
        tabs.add(self.build_fk_tab(tabs), text="FK")
        tabs.add(self.build_batch_tab(tabs), text="Batch")
        tabs.add(self.build_gripper_tab(tabs), text="Gripper")
        tabs.add(self.build_ik_tab(tabs), text="IK")
        tabs.add(self.build_path_tab(tabs), text="Path")
        tabs.add(self.build_pick_tab(tabs), text="Pick")

        self.status = tk.StringVar(value="Simulator: waiting ...")
        ttk.Label(self, textvariable=self.status, font=MONO, anchor="w", justify="left",
                  relief="sunken", padding=4).pack(fill="x", side="bottom")

        self.protocol("WM_DELETE_WINDOW", self.on_close)
        self.after(POLL_MS, self.poll_events)
        self.after(STATUS_MS, self.update_status)

    # ---------------- FK tab ----------------

    def build_fk_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        left = ttk.Frame(tab)
        left.pack(side="left", fill="y")
        self.q_vars = []
        for i in range(N_JOINTS):
            lo, hi = np.degrees(Q_MIN[i]), np.degrees(Q_MAX[i])
            var = tk.DoubleVar(value=0.0)
            ttk.Label(left, text=f"q{i + 1} (J{i + 1})  [{lo:.0f}, {hi:.0f}] deg").grid(row=2 * i, column=0,
                                                                                      columnspan=2, sticky="w")
            # the FK is computed only when "Compute FK" (or "Send to simulator") is pressed
            tk.Scale(left, variable=var, from_=lo, to=hi, resolution=0.1, orient="horizontal", length=260,
                     showvalue=False).grid(row=2 * i + 1, column=0)
            ttk.Entry(left, textvariable=var, width=8).grid(row=2 * i + 1, column=1, padx=4)
            self.q_vars.append(var)

        buttons = ttk.Frame(left)
        buttons.grid(row=2 * N_JOINTS, column=0, columnspan=2, pady=8, sticky="w")
        ttk.Button(buttons, text="Compute FK", command=self.compute_fk).pack(side="left")
        self.send_button = ttk.Button(buttons, text="Send to simulator", command=self.send_fk)
        self.send_button.pack(side="left", padx=4)
        self.action_buttons.append(self.send_button)
        ttk.Button(buttons, text="q = 0", command=lambda: self.set_q(np.zeros(N_JOINTS))).pack(side="left")
        ttk.Button(buttons, text="Use measured q", command=self.use_measured_q).pack(side="left", padx=4)

        self.fk_text = tk.Text(tab, width=62, height=24, font=MONO)
        self.fk_text.pack(side="left", fill="both", expand=True, padx=(10, 0))
        return tab

    def get_q(self):
        try:
            return np.radians([var.get() for var in self.q_vars])
        except tk.TclError:
            raise ValueError("every q must be a number (deg)")

    def set_q(self, q):
        for var, v in zip(self.q_vars, np.degrees(q)):
            var.set(round(float(v), 2))

    def write(self, widget, text):
        widget.delete("1.0", "end")
        widget.insert("1.0", text)

    def compute_fk(self):
        try:
            q = self.get_q()
        except ValueError as e:
            self.write(self.fk_text, str(e))
            return
        self.write(self.fk_text, f"q = {format_q(q)}\n\nPredicted TCP pose, FK(q), in base_link:\n"
                                 f"{format_pose(fk(q))}\n")

    def use_measured_q(self):
        q, _ = self.arm.latest()
        if q is None:
            self.write(self.fk_text, "No joint_states from the simulator.")
        else:
            self.set_q(np.clip(q, Q_MIN, Q_MAX))

    def send_fk(self):
        try:
            q = self.get_q()
        except ValueError as e:
            self.write(self.fk_text, str(e))
            return
        self.compute_fk()
        self.fk_text.insert("end", "\nMoving the arm ...\n")
        self.run_worker(self.fk_worker, q)

    def fk_worker(self, q):
        try:
            r = validation.validate_q(self.arm, q, self.stop_event)
        except (TimeoutError, ValueError) as e:
            self.post(self.fk_text.insert, "end", f"\n{e}\n")
            return
        text = (f"\nMeasured q = {format_q(r['q_meas'])}"
                f"{'' if r['settled'] else '   (arm did not settle)'}"
                f"{'' if r['reached'] else '   (q commanded not reached: collision?)'}\n"
                f"\nFK(q measured):\n{format_pose(r['T_fk'])}\n"
                f"\nTCP pose from the simulator (dummy tool):\n{format_pose(r['T_sim'])}\n"
                f"\nFK error, FK(q measured) vs simulator:          "
                f"{r['e_pos_mm']:10.4f} mm, {r['e_rot_deg']:8.4f} deg\n"
                f"Positioning error, FK(q commanded) vs simulator: "
                f"{r['e_pos_cmd_mm']:10.4f} mm, {r['e_rot_cmd_deg']:8.4f} deg\n")
        self.post(self.fk_text.insert, "end", text)

    # ---------------- Batch tab ----------------

    def build_batch_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        top = ttk.Frame(tab)
        top.pack(fill="x")
        self.n_var = tk.IntVar(value=10)
        self.seed_var = tk.StringVar(value="0")
        self.margin_var = tk.DoubleVar(value=5.0)
        self.safe_var = tk.BooleanVar(value=True)
        # FK: validate the FK with random q (Section 2.3). IK: random reachable poses T_d = FK(q), q_IK = IK(T_d)
        # sent to the simulator (Section 4.4)
        self.batch_mode = tk.StringVar(value="FK")
        for mode in ("FK", "IK"):
            ttk.Radiobutton(top, text=mode, value=mode, variable=self.batch_mode,
                            command=self.update_batch_titles).pack(side="left")
        ttk.Label(top, text="").pack(side="left", padx=6)
        for label, var, width in (("Number of tests", self.n_var, 6), ("Seed (empty = random)", self.seed_var, 6),
                                  ("Margin to the limits (deg)", self.margin_var, 5)):
            ttk.Label(top, text=label).pack(side="left")
            ttk.Entry(top, textvariable=var, width=width).pack(side="left", padx=(2, 12))
        ttk.Checkbutton(top, text=f"Upper hemisphere, gripper >= {1000 * validation.SAFE_DIST_MIN:.0f} mm from the base links",
                        variable=self.safe_var).pack(side="left", padx=(0, 12))
        self.batch_button = ttk.Button(top, text="Run", command=self.start_batch)
        self.batch_button.pack(side="left")
        self.action_buttons.append(self.batch_button)
        ttk.Button(top, text="Stop", command=self.stop_event.set).pack(side="left", padx=4)

        self.batch_columns = ("k", "q", "status", "reached", "e1", "e2", "e3", "e4")
        self.table = ttk.Treeview(tab, columns=self.batch_columns, show="headings", height=16)
        for col, width in zip(self.batch_columns, (40, 380, 90, 60, 110, 110, 120, 120)):
            self.table.column(col, width=width, anchor="center")
        self.update_batch_titles()
        self.table.pack(fill="both", expand=True, pady=6)
        self.batch_info = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.batch_info, font=MONO, justify="left").pack(fill="x")
        return tab

    def update_batch_titles(self):
        if self.batch_mode.get() == "FK":
            titles = ("#", "q commanded (deg)", "settled", "reached", "FK error (mm)", "FK error (deg)",
                      "positioning (mm)", "positioning (deg)")
        else:
            titles = ("#", "q IK (deg)", "IK status", "reached", "IK error (mm)", "IK error (deg)",
                      "positioning (mm)", "positioning (deg)")
        for col, title in zip(self.batch_columns, titles):
            self.table.heading(col, text=title)

    def start_batch(self):
        try:
            n = int(self.n_var.get())
            seed = int(self.seed_var.get()) if self.seed_var.get().strip() else None
            margin = float(self.margin_var.get())
            if n < 1:
                raise ValueError
        except (ValueError, tk.TclError):
            self.batch_info.set("Number of tests >= 1, seed an integer (or empty), margin a number.")
            return
        self.table.delete(*self.table.get_children())
        self.batch_info.set(f"Running {n} tests ...")
        qs = validation.random_q(n, seed, margin, safe=self.safe_var.get())
        if self.batch_mode.get() == "FK":
            self.run_worker(self.batch_worker, qs)
        else:
            self.run_worker(self.ik_batch_worker, qs)

    def ik_batch_worker(self, qs):
        def on_result(k, r):
            q_text = format_q(r["q_ik"]).replace(" deg", "") if r["q_ik"] is not None else "-"
            row = (k + 1, q_text, r["status"], "yes" if r["reached"] else "NO",
                   f"{r['e_ik_pos_mm']:.2e}", f"{r['e_ik_rot_deg']:.2e}", f"{r['e_pos_mm']:.2f}", f"{r['e_rot_deg']:.3f}")
            self.post(self.table.insert, "", "end", values=row)
            self.post(self.batch_info.set, f"Test {k + 1} of {len(qs)} done ...")
        try:
            results = validation.run_batch(self.arm, qs, on_result, self.stop_event, validate=validation.validate_ik)
        except (TimeoutError, ValueError) as e:
            self.post(self.batch_info.set, str(e))
            return
        if not results:
            self.post(self.batch_info.set, "Stopped before the first test.")
            return
        s = validation.summary_ik(results)
        path = os.path.join(RESULTS_DIR, time.strftime("ik_batch_%Y%m%d_%H%M%S.csv"))
        validation.save_csv_ik(results, path)
        self.post(self.batch_info.set,
                  f"{s['n']} desired poses ({s['n_solved']} solved by the IK, {s['n_settled']} settled, "
                  f"{s['n_reached']} reached q IK)\n"
                  f"IK error, FK(q IK) vs desired pose:\n"
                  f"  position mean {s['e_ik_pos_mm_mean']:.2e} mm, max {s['e_ik_pos_mm_max']:.2e} mm;"
                  f" orientation mean {s['e_ik_rot_deg_mean']:.2e} deg, max {s['e_ik_rot_deg_max']:.2e} deg\n"
                  f"Positioning error, simulator vs desired pose:\n"
                  f"  position mean {s['e_pos_mm_mean']:.2f} mm, max {s['e_pos_mm_max']:.2f} mm;"
                  f" orientation mean {s['e_rot_deg_mean']:.3f} deg, max {s['e_rot_deg_max']:.3f} deg\n"
                  f"saved: {os.path.relpath(path, ROOT)}")

    def batch_worker(self, qs):
        def on_result(k, r):
            row = (k + 1, format_q(r["q_cmd"]).replace(" deg", ""), "yes" if r["settled"] else "NO",
                   "yes" if r["reached"] else "NO", f"{r['e_pos_mm']:.4f}", f"{r['e_rot_deg']:.4f}",
                   f"{r['e_pos_cmd_mm']:.2f}", f"{r['e_rot_cmd_deg']:.3f}")
            self.post(self.table.insert, "", "end", values=row)
            self.post(self.batch_info.set, f"Test {k + 1} of {len(qs)} done ...")
        try:
            results = validation.run_batch(self.arm, qs, on_result, self.stop_event)
        except (TimeoutError, ValueError) as e:
            self.post(self.batch_info.set, str(e))
            return
        if not results:
            self.post(self.batch_info.set, "Stopped before the first test.")
            return
        s = validation.summary(results)
        path = os.path.join(RESULTS_DIR, time.strftime("fk_batch_%Y%m%d_%H%M%S.csv"))
        validation.save_csv(results, path)
        self.post(self.batch_info.set,
                  f"{s['n']} tests ({s['n_settled']} settled, {s['n_reached']} reached q commanded)\n"
                  f"FK error, FK(q measured) vs simulator:\n"
                  f"  position mean {s['pos_mean']:.4f} mm, max {s['pos_max']:.4f} mm;"
                  f" orientation mean {s['rot_mean']:.4f} deg, max {s['rot_max']:.4f} deg\n"
                  f"Positioning error, FK(q commanded) vs simulator:\n"
                  f"  position mean {s['pos_cmd_mean']:.2f} mm, max {s['pos_cmd_max']:.2f} mm;"
                  f" orientation mean {s['rot_cmd_mean']:.3f} deg, max {s['rot_cmd_max']:.3f} deg\n"
                  f"saved: {os.path.relpath(path, ROOT)}")

    # ---------------- Gripper tab ----------------

    def build_gripper_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        lo, hi = np.degrees(GRIPPER_MIN), np.degrees(GRIPPER_MAX)
        self.grip_var = tk.DoubleVar(value=lo)
        ttk.Label(tab, text=f"Gripper joint (joint1) [{lo:.0f}, {hi:.0f}] deg").pack(anchor="w")
        tk.Scale(tab, variable=self.grip_var, from_=lo, to=hi, resolution=0.5, orient="horizontal",
                 length=300).pack(anchor="w")
        row = ttk.Frame(tab)
        row.pack(anchor="w", pady=6)
        ttk.Button(row, text="Send", command=self.send_gripper).pack(side="left")
        opened, closed = np.degrees(GRIPPER_OPEN), np.degrees(GRIPPER_CLOSED)
        ttk.Button(row, text=f"Open ({opened:.0f} deg)",
                   command=lambda: (self.grip_var.set(opened), self.send_gripper())).pack(side="left", padx=4)
        ttk.Button(row, text=f"Close ({closed:.0f} deg)",
                   command=lambda: (self.grip_var.set(closed), self.send_gripper())).pack(side="left")
        self.grip_info = tk.StringVar(value="")
        ttk.Label(tab, textvariable=self.grip_info).pack(anchor="w")
        return tab

    def send_gripper(self):
        try:
            self.arm.send_gripper(np.radians(self.grip_var.get()))
            self.grip_info.set(f"Sent {self.grip_var.get():.1f} deg")
        except (ValueError, tk.TclError) as e:
            self.grip_info.set(str(e))

    # ---------------- IK tab ----------------

    def build_ik_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        ttk.Label(tab, text="Desired pose of the TCP in base_link: position, and the axes z (where the tool points) "
                            "and x (y = z x x)").pack(anchor="w", pady=(0, 4))
        self.ik_p = vector_entry(tab, "Position p (mm)", (300, 0, 300))
        self.ik_z = vector_entry(tab, "Axis z of the tool (approach)", (0, 0, -1))
        self.ik_x = vector_entry(tab, "Axis x of the tool", (1, 0, 0))
        row = ttk.Frame(tab)
        row.pack(anchor="w", pady=6)
        ttk.Button(row, text="Use current pose", command=self.ik_use_current).pack(side="left")
        ttk.Button(row, text="Compute IK", command=self.compute_ik).pack(side="left", padx=4)
        self.ik_move_button = ttk.Button(row, text="Move (joint space)", command=self.move_ik)
        self.ik_move_button.pack(side="left")
        self.action_buttons.append(self.ik_move_button)
        ttk.Button(row, text="Stop", command=self.stop_event.set).pack(side="left", padx=4)
        self.ik_text = tk.Text(tab, width=90, height=20, font=MONO)
        self.ik_text.pack(fill="both", expand=True)
        self.ik_q = None
        return tab

    def current_pose(self):
        """TCP pose from the FK with the measured q, or None without the simulator."""
        q, _ = self.arm.latest()
        return None if q is None else fk(q)

    def ik_use_current(self):
        T = self.current_pose()
        if T is None:
            self.write(self.ik_text, "No joint_states from the simulator.")
            return
        set_vector(self.ik_p, 1000 * T[:3, 3], 2)
        set_vector(self.ik_z, T[:3, 2])
        set_vector(self.ik_x, T[:3, 0])

    def desired_pose(self):
        T_d = np.eye(4)
        T_d[:3, 3] = read_vector(self.ik_p, "position") / 1000.0
        T_d[:3, :3] = orientation(read_vector(self.ik_z, "axis z"), read_vector(self.ik_x, "axis x"))
        return T_d

    def compute_ik(self):
        self.ik_q = None
        try:
            T_d = self.desired_pose()
        except ValueError as e:
            self.write(self.ik_text, str(e))
            return
        q, status, sigma_min = ik(T_d)
        text = f"Desired pose:\n{format_pose(T_d)}\n\nIK status: {status}\n"
        if q is not None:
            T = fk(q)
            e_pos = 1000 * np.linalg.norm(T[:3, 3] - T_d[:3, 3])
            e_rot = np.degrees(np.arccos(np.clip((np.trace(T_d[:3, :3].T @ T[:3, :3]) - 1) / 2, -1, 1)))
            text += (f"q = {format_q(q)}\nsmallest singular value of J: {sigma_min:.4f}\n"
                     f"check, FK(q) vs desired pose: {e_pos:.4f} mm, {e_rot:.4f} deg\n")
            self.ik_q = q
        self.write(self.ik_text, text)

    def move_ik(self):
        self.compute_ik()
        if self.ik_q is None:
            return
        self.ik_text.insert("end", "\nMoving the arm in joint space ...\n")
        self.run_worker(self.ik_worker, self.ik_q, self.desired_pose())

    def ik_worker(self, q, T_d):
        try:
            q_meas, settled = follow_joints(self.arm, q, stop_event=self.stop_event)
            T = fk(q_meas)
        except (TimeoutError, ValueError) as e:
            self.post(self.ik_text.insert, "end", f"\n{e}\n")
            return
        e_pos = 1000 * np.linalg.norm(T[:3, 3] - T_d[:3, 3])
        self.post(self.ik_text.insert, "end",
                  f"\nMeasured q = {format_q(q_meas)}{'' if settled else '   (arm did not settle)'}\n"
                  f"TCP, FK(q measured), vs desired position: {e_pos:.2f} mm\n")

    # ---------------- Path tab (straight line and circular arc) ----------------

    def build_path_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        params = ttk.Frame(tab)
        params.pack(anchor="w")
        self.v_nom_var = tk.StringVar(value=str(1000 * V_NOM))
        self.k_n_var = tk.StringVar(value=str(K_N))
        self.k_o_var = tk.StringVar(value=str(K_O))
        for label, var in (("V_nom (mm/s)", self.v_nom_var), ("K_n (1/s)", self.k_n_var), ("K_o (1/s)", self.k_o_var)):
            ttk.Label(params, text=label).pack(side="left")
            ttk.Entry(params, textvariable=var, width=7).pack(side="left", padx=(2, 12))

        start = ttk.LabelFrame(tab, text="Initial point P_i (both paths)", padding=6)
        start.pack(fill="x", pady=4)
        self.start_at_tcp = tk.BooleanVar(value=True)
        ttk.Checkbutton(start, text="Start at the current TCP (P_i = TCP); otherwise K_n u_n brings the TCP to the path",
                        variable=self.start_at_tcp, command=self.update_path_fields).pack(anchor="w")
        self.pi_entries = []
        self.path_pi = vector_entry(start, "P_i (mm)", (300, 0, 300), entries=self.pi_entries)

        line = ttk.LabelFrame(tab, text="Straight line (Section 5.1): from P_i to P_f", padding=6)
        line.pack(fill="x", pady=4)
        self.line_pf = vector_entry(line, "P_f (mm)", (300, 0, 300))
        circle = ttk.LabelFrame(tab, text="Circular arc (Section 5.2): from P_i, about C and n",
                                padding=6)
        circle.pack(fill="x", pady=4)
        self.circle_c = vector_entry(circle, "Centre C (mm)", (250, 0, 300))
        self.circle_n = vector_entry(circle, "Normal n", (0, 0, 1))
        ttk.Label(circle, text="P_i must be in the plane of the circle: (P_i - C) . n = 0 (1 mm tolerance); "
                               "radius R = |P_i - C|").pack(anchor="w")
        row = ttk.Frame(circle)
        row.pack(anchor="w")
        ttk.Label(row, text="Angle alpha (deg)", width=30).pack(side="left")
        self.circle_alpha = tk.StringVar(value="90")
        ttk.Entry(row, textvariable=self.circle_alpha, width=8).pack(side="left", padx=2)

        orient = ttk.LabelFrame(tab, text="Final orientation R_f (both paths)", padding=6)
        orient.pack(fill="x", pady=4)
        self.orient_mode = tk.StringVar(value="keep")
        ttk.Radiobutton(orient, text="Keep the current orientation (R_f = R_i)", value="keep",
                        variable=self.orient_mode, command=self.update_path_fields).pack(anchor="w")
        row = ttk.Frame(orient)
        row.pack(anchor="w")
        ttk.Radiobutton(row, text="Rotate the current orientation by (deg)", value="rotate",
                        variable=self.orient_mode, command=self.update_path_fields).pack(side="left")
        self.rot_angle = tk.StringVar(value="30")
        angle_entry = ttk.Entry(row, textvariable=self.rot_angle, width=6)
        angle_entry.pack(side="left", padx=4)
        ttk.Label(row, text="about the tool axis").pack(side="left")
        self.rot_axis = tk.StringVar(value="z")
        axis_box = ttk.Combobox(row, textvariable=self.rot_axis, values=("x", "y", "z"), width=3, state="readonly")
        axis_box.pack(side="left", padx=4)
        self.rot_widgets = [angle_entry, axis_box]
        ttk.Radiobutton(orient, text="Axes z and x of the tool (x is made perpendicular to z)", value="axes",
                        variable=self.orient_mode, command=self.update_path_fields).pack(anchor="w")
        self.axes_entries = []
        self.path_z = vector_entry(orient, "Axis z of the tool", (0, 0, -1), entries=self.axes_entries)
        self.path_x = vector_entry(orient, "Axis x of the tool", (1, 0, 0), entries=self.axes_entries)
        self.update_path_fields()

        row = ttk.Frame(tab)
        row.pack(anchor="w", pady=6)
        ttk.Button(row, text="Use current TCP", command=self.path_use_current).pack(side="left")
        for text, kind in (("Run line", "line"), ("Run arc", "arc")):
            button = ttk.Button(row, text=text, command=lambda k=kind: self.start_path(k))
            button.pack(side="left", padx=4)
            self.action_buttons.append(button)
        ttk.Button(row, text="Stop", command=self.stop_event.set).pack(side="left")
        # Disabled while the arm moves, so that it does not stop the trail of the current path
        button = ttk.Button(row, text="Clear trail", command=self.arm.clear_trail)
        button.pack(side="left", padx=4)
        self.action_buttons.append(button)
        self.path_text = tk.Text(tab, width=90, height=8, font=MONO)
        self.path_text.pack(fill="both", expand=True)
        return tab

    def update_path_fields(self):
        """Enable only the fields that the chosen options use: P_i when the path does not start at the current TCP,
        the angle and axis for "rotate", z and x for "axes". "Use current TCP" still fills the disabled fields."""
        def enable(widgets, on):
            for w in widgets:
                w.state(["!disabled"] if on else ["disabled"])
        enable(self.pi_entries, not self.start_at_tcp.get())
        enable(self.rot_widgets, self.orient_mode.get() == "rotate")
        enable(self.axes_entries, self.orient_mode.get() == "axes")

    def path_use_current(self):
        """Fill P_i, P_f and C with the current TCP position (then add the length of the line or the radius of the
        circle to one coordinate), and the orientation with the current one."""
        T = self.current_pose()
        if T is None:
            self.write(self.path_text, "No joint_states from the simulator.")
            return
        p = 1000 * T[:3, 3]
        set_vector(self.path_pi, p, 2)
        set_vector(self.line_pf, p, 2)
        set_vector(self.circle_c, p, 2)
        set_vector(self.path_z, T[:3, 2])
        set_vector(self.path_x, T[:3, 0])

    def start_path(self, kind):
        try:
            v_nom = float(self.v_nom_var.get()) / 1000.0
            k_n, k_o = float(self.k_n_var.get()), float(self.k_o_var.get())
            R_f = self.final_orientation()
            P_i = None if self.start_at_tcp.get() else read_vector(self.path_pi, "P_i") / 1000.0
            if kind == "line":
                args = (read_vector(self.line_pf, "P_f") / 1000.0,)
            else:
                args = (read_vector(self.circle_c, "C") / 1000.0, read_vector(self.circle_n, "n"),
                        np.radians(float(self.circle_alpha.get())))
        except ValueError as e:
            self.write(self.path_text, str(e))
            return
        self.write(self.path_text, f"Running the {kind} ...\n")
        self.run_worker(self.path_worker, kind, args, R_f, P_i, v_nom, k_n, k_o)

    def final_orientation(self):
        """R_f from the chosen option: None (keep), the current orientation rotated about a tool axis, or z and x."""
        mode = self.orient_mode.get()
        if mode == "keep":
            return None
        if mode == "axes":
            return orientation(read_vector(self.path_z, "axis z"), read_vector(self.path_x, "axis x"))
        T = self.current_pose()
        if T is None:
            raise ValueError("No joint_states from the simulator: the current orientation is unknown.")
        try:
            angle = np.radians(float(self.rot_angle.get().replace("\u2212", "-")))
        except ValueError:
            raise ValueError("rotation: the angle must be a number (deg)")
        # Rotation about an axis of the tool: R_f = R_i R(angle, e), with e the axis in the tool frame
        e = {"x": np.array([1.0, 0, 0]), "y": np.array([0, 1.0, 0]), "z": np.array([0, 0, 1.0])}[self.rot_axis.get()]
        return T[:3, :3] @ rotation_matrix(angle, e)

    def path_worker(self, kind, args, R_f, P_i, v_nom, k_n, k_o):
        # Red trail of the TCP in the simulator, only for the paths of this tab (not for the pick-and-place)
        self.arm.set_trail(True)
        try:
            if kind == "line":
                log = follow_line(self.arm, *args, R_f=R_f, P_i=P_i, v_nom=v_nom, k_n=k_n, k_o=k_o,
                                  stop_event=self.stop_event)
            else:
                log = follow_circle(self.arm, *args, R_f=R_f, P_i=P_i, v_nom=v_nom, k_n=k_n, k_o=k_o,
                                    stop_event=self.stop_event)
        except (TimeoutError, ValueError) as e:
            self.post(self.write, self.path_text, str(e))
            return
        finally:
            self.arm.set_trail(False)
        text = log_summary(log)
        if len(log["e"]) > 0:
            path = os.path.join(RESULTS_DIR, time.strftime(f"{kind}_%Y%m%d_%H%M%S.csv"))
            save_log(log, path)
            text += f"\nsaved: {os.path.relpath(path, ROOT)}"
        self.post(self.write, self.path_text, text)

    # ---------------- Pick tab ----------------

    def build_pick_tab(self, parent):
        tab = ttk.Frame(parent, padding=8)
        ttk.Label(tab, text="Tube lying on the table (Section 6.1), scene simulator/run_sim.sh pick. The task starts "
                            "from the current pose of the arm; the tube is carried to the final pose, not released."
                  ).pack(anchor="w", pady=(0, 4))

        grasp = ttk.LabelFrame(tab, text="Grasp", padding=6)
        grasp.pack(fill="x", pady=4)
        self.pick_auto = tk.BooleanVar(value=True)
        ttk.Checkbutton(grasp, text="Tube of the scene (P_g, a and t set for this scene)", variable=self.pick_auto,
                        command=self.update_pick_fields).pack(anchor="w")
        self.grasp_entries = []
        self.pick_pg = vector_entry(grasp, "Centre of the tube P_g (mm)", 1000 * np.array(SCENE_P_G),
                                    entries=self.grasp_entries)
        self.pick_a = vector_entry(grasp, "Approach vector a", SCENE_A, entries=self.grasp_entries)
        self.pick_t = vector_entry(grasp, "Axis of the tube t", SCENE_T, entries=self.grasp_entries)
        row = ttk.Frame(grasp)
        row.pack(anchor="w")
        ttk.Label(row, text="d_a, pre-grasp distance (mm)", width=30).pack(side="left")
        self.pick_da = tk.StringVar(value=str(1000 * D_A))
        ttk.Entry(row, textvariable=self.pick_da, width=8).pack(side="left", padx=2)

        final = ttk.LabelFrame(tab, text="Final pose of the TCP, holding the tube (the pose at the start of the task by default)",
                               padding=6)
        final.pack(fill="x", pady=4)
        self.end_pos_mode = tk.StringVar(value="initial")
        ttk.Radiobutton(final, text="Initial position", value="initial", variable=self.end_pos_mode,
                        command=self.update_pick_fields).pack(anchor="w")
        ttk.Radiobutton(final, text="Position P_end", value="given", variable=self.end_pos_mode,
                        command=self.update_pick_fields).pack(anchor="w")
        self.end_pos_entries = []
        self.pick_pend = vector_entry(final, "P_end (mm)", (450, -250, 200), entries=self.end_pos_entries)
        self.end_orient_mode = tk.StringVar(value="initial")
        ttk.Radiobutton(final, text="Initial orientation", value="initial", variable=self.end_orient_mode,
                        command=self.update_pick_fields).pack(anchor="w", pady=(6, 0))
        row = ttk.Frame(final)
        row.pack(anchor="w")
        ttk.Radiobutton(row, text="Rotate the initial orientation by (deg)", value="rotate",
                        variable=self.end_orient_mode, command=self.update_pick_fields).pack(side="left")
        self.end_angle = tk.StringVar(value="30")
        angle_entry = ttk.Entry(row, textvariable=self.end_angle, width=6)
        angle_entry.pack(side="left", padx=4)
        ttk.Label(row, text="about the tool axis").pack(side="left")
        self.end_axis = tk.StringVar(value="z")
        axis_box = ttk.Combobox(row, textvariable=self.end_axis, values=("x", "y", "z"), width=3, state="readonly")
        axis_box.pack(side="left", padx=4)
        self.end_rot_widgets = [angle_entry, axis_box]
        ttk.Radiobutton(final, text="Axes z and x of the tool (x is made perpendicular to z)", value="axes",
                        variable=self.end_orient_mode, command=self.update_pick_fields).pack(anchor="w")
        self.end_axes_entries = []
        self.pick_endz = vector_entry(final, "Axis z of the tool", (0, 0, -1), entries=self.end_axes_entries)
        self.pick_endx = vector_entry(final, "Axis x of the tool", (1, 0, 0), entries=self.end_axes_entries)
        self.update_pick_fields()

        row = ttk.Frame(tab)
        row.pack(anchor="w", pady=6)
        self.pick_button = ttk.Button(row, text="Run pick-and-place", command=self.start_pick)
        self.pick_button.pack(side="left")
        self.action_buttons.append(self.pick_button)
        button = ttk.Button(row, text="Reset the scene", command=self.start_reset)
        button.pack(side="left", padx=4)
        self.action_buttons.append(button)
        ttk.Button(row, text="Stop", command=self.stop_event.set).pack(side="left")
        self.pick_text = tk.Text(tab, width=90, height=12, font=MONO)
        self.pick_text.pack(fill="both", expand=True)
        return tab

    def update_pick_fields(self):
        """Enable only the fields that the chosen options use (as in the Path tab)."""
        def enable(widgets, on):
            for w in widgets:
                w.state(["!disabled"] if on else ["disabled"])
        enable(self.grasp_entries, not self.pick_auto.get())
        enable(self.end_pos_entries, self.end_pos_mode.get() == "given")
        enable(self.end_rot_widgets, self.end_orient_mode.get() == "rotate")
        enable(self.end_axes_entries, self.end_orient_mode.get() == "axes")

    def start_pick(self):
        try:
            if self.pick_auto.get():
                P_g, a, t = np.array(SCENE_P_G), np.array(SCENE_A), np.array(SCENE_T)
            else:
                P_g = read_vector(self.pick_pg, "P_g") / 1000.0
                a, t = read_vector(self.pick_a, "a"), read_vector(self.pick_t, "t")
            orientation(a, t)                    # checks that a and t are not parallel
            d_a = float(self.pick_da.get()) / 1000.0
            P_end = read_vector(self.pick_pend, "P_end") / 1000.0 if self.end_pos_mode.get() == "given" else None
            # Final orientation: None (initial), ("rotate", angle, axis) applied to the initial one in the worker,
            # or R from the axes z and x
            mode = self.end_orient_mode.get()
            if mode == "initial":
                end_orient = None
            elif mode == "rotate":
                try:
                    angle = np.radians(float(self.end_angle.get().replace("\u2212", "-")))
                except ValueError:
                    raise ValueError("final orientation: the angle must be a number (deg)")
                end_orient = ("rotate", angle, self.end_axis.get())
            else:
                end_orient = orientation(read_vector(self.pick_endz, "axis z"), read_vector(self.pick_endx, "axis x"))
        except ValueError as e:
            self.write(self.pick_text, str(e))
            return
        self.write(self.pick_text, "Running the pick-and-place ...\n")
        self.run_worker(self.pick_worker, P_g, a, t, d_a, P_end, end_orient)

    def start_reset(self):
        self.write(self.pick_text, "Resetting the scene ...\n")
        self.run_worker(self.reset_worker)

    def reset_worker(self):
        """Reset the scene: tube back on the table, arm at q = 0 (the joint angles stored in the scene)."""
        try:
            self.arm.reset_simulation()
        except (RuntimeError, TimeoutError) as e:
            self.post(self.write, self.pick_text, f"Reset: {e}")
            return
        self.post(self.write, self.pick_text, "Scene reset, arm at q = 0.")

    def pick_worker(self, P_g, a, t, d_a, P_end, end_orient):
        try:
            R_end = end_orient
            if isinstance(end_orient, tuple):
                # Rotation about an axis of the tool: R_end = R_0 R(angle, e), R_0 the initial orientation
                _, angle, axis = end_orient
                e = {"x": np.array([1.0, 0, 0]), "y": np.array([0, 1.0, 0]), "z": np.array([0, 0, 1.0])}[axis]
                R_end = fk(self.arm.read_q())[:3, :3] @ rotation_matrix(angle, e)
            result = pick_and_place(self.arm, P_g, a, t, d_a, P_end=P_end, R_end=R_end, stop_event=self.stop_event)
        except (TimeoutError, ValueError) as e:
            self.post(self.write, self.pick_text, str(e))
            return
        lines = [f"Task: {result['end']}", ""]
        stamp = time.strftime("%Y%m%d_%H%M%S")
        for step, log in result["logs"].items():
            if "e" in log:
                path = os.path.join(RESULTS_DIR, f"pick_{stamp}_{step}.csv")
                save_log(log, path)
                lines.append(f"{step} (straight line):\n  " + log_summary(log).replace("\n", "\n  ")
                             + f"\n  saved: {os.path.relpath(path, ROOT)}")
            else:
                lines.append(f"{step} (joint space): {log['end']}")
        self.post(self.write, self.pick_text, "\n".join(lines))

    # ---------------- threads and status ----------------

    def run_worker(self, target, *args):
        """Run a slow task (moving the arm) in a thread, one at a time, so the window does not freeze."""
        if self.busy:
            return
        self.busy = True
        self.stop_event.clear()
        for b in self.action_buttons:
            b.state(["disabled"])

        def wrapper():
            try:
                target(*args)
            finally:
                self.post(self.worker_done)
        threading.Thread(target=wrapper, daemon=True).start()

    def worker_done(self):
        self.busy = False
        for b in self.action_buttons:
            b.state(["!disabled"])

    def post(self, func, *args, **kwargs):
        """Ask the window thread to run func (Tk may only be used from the thread that created it)."""
        self.events.put((func, args, kwargs))

    def poll_events(self):
        while not self.events.empty():
            func, args, kwargs = self.events.get()
            func(*args, **kwargs)
        self.after(POLL_MS, self.poll_events)

    def update_status(self):
        q, T = self.arm.latest()
        if q is None:
            text = "Simulator: no joint_states (not running or not playing) - FK only"
        else:
            text = f"Simulator: connected{'   [moving the arm]' if self.busy else ''}\nq measured = {format_q(q)}"
            if T is not None:
                p = 1000.0 * T[:3, 3]
                text += f"\nTCP (dummy tool) = [{p[0]:.2f} {p[1]:.2f} {p[2]:.2f}] mm"
            else:
                text += "\nTCP (dummy tool): no TF"
        self.status.set(text)
        self.after(STATUS_MS, self.update_status)

    def on_close(self):
        self.stop_event.set()
        self.arm.close()
        self.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--domain", type=int, default=DOMAIN_ID, help="ROS domain of the simulator (default 42)")
    args = parser.parse_args()
    App(args.domain).mainloop()


if __name__ == "__main__":
    main()
