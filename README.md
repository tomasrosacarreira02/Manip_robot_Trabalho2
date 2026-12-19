# Robotic Manipulators 2026/2027 — Bravo 7 Forward and Inverse Kinematics

Forward kinematics (FK), Jacobian and inverse kinematics (IK) of the Reach Robotics Bravo 7
(6 revolute joints + gripper), applied in Isaac Sim to move the arm along straight lines and circular arcs
and to pick a tube from a table.

## Folder structure

```
Trabalho2_Bravo7_FK_IK/
├── README.md
├── USAGE.md               how to run the simulator and the GUI, suggested tests
├── sim_test_cases.md      tests of the report and their results
├── urdf/bravo7_arm.urdf   arm URDF (joint origins, axes and limits)
├── bravo7/                course code: DH, FK, Jacobian, IK, trajectories, pick-and-place, ROS 2 link
├── scripts/               GUI (bravo7_gui.py) and offline debug checks
├── simulator/             Isaac Sim scenes and start scripts (assets/ not in git)
├── results/               CSV files written by the GUI
├── Relatorio/
│   ├── main.tex           report (LaTeX)
│   └── figures/
└── _rascunho/             early draft code, kept for reference only (not part of the work, not in git)
```

## Robot model

- Units: metres and radians. Every joint rotates about its own local Z axis.
- Joint order from the base to the tip: joint7 (base rotation), joint6 (shoulder), joint5 (elbow),
  joint4 (forearm roll), joint3 (wrist pitch), joint2 (wrist roll).
- TCP (fingertips of the closed gripper): fixed in link21 at (0, 0.000144, 0.26299), same orientation
  as link21 (Z = approach direction, X = finger opening direction).

## Plan

| Step | Topic | Code | Report | Status |
|------|-------|------|--------|--------|
| 1 | Forward kinematics (classic DH, numeric) | `bravo7/fk.py` | Sec. 2 | done; validated in Isaac Sim (Sec. 2.3) |
| 2 | Geometric Jacobian | `bravo7/jacobian.py` | Sec. 3 | done (smallest singular value used by the IK and the paths) |
| 3 | Approximate closed-form IK (ideal arm, wrist-centre correction) | `bravo7/ik.py` | Sec. 4.1, 4.2 | done |
| 4 | Numerical IK refinement (damped least squares, seeded by step 3) | `bravo7/ik.py` | Sec. 4.3 | done; validated in Isaac Sim (Sec. 4.4) |
| 5 | Joint limits and singular / unreachable poses | `bravo7/ik.py` | Sec. 4.2 | done |
| 6 | Straight-line and circular-arc trajectories | `bravo7/trajectory.py` | Sec. 5 | done; validated in Isaac Sim (Sec. 5.1.5, 5.2.5) |
| 7 | Pick-and-place of a tube in Isaac Sim | `bravo7/pick_place.py` | Sec. 6 | done; validated in Isaac Sim (Sec. 6.2) |
| 8 | GUI and ROS 2 link to the simulator | `scripts/bravo7_gui.py`, `bravo7/ros_io.py` | - | done (see `USAGE.md`) |

## Requirements

- Python 3.12, NumPy, Tkinter
- Isaac Sim 6.2 + ROS 2 Jazzy (step 6), with the course scenes in `simulator/`

## How to run

See `USAGE.md`: how to start the simulator scenes and the GUI, and suggested tests for each tab.
