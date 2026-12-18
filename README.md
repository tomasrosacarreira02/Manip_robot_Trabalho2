# Robotic Manipulators 2026/2027 — Bravo 7 Forward and Inverse Kinematics

Forward kinematics (FK), Jacobian and inverse kinematics (IK) of the Reach Robotics Bravo 7
(6 revolute joints + gripper), applied in Isaac Sim to move the arm.

## Folder structure

```
Trabalho2_Bravo7_FK_IK/
├── README.md
├── urdf/bravo7_arm.urdf   arm URDF (joint origins, axes and limits)
├── bravo7/                course code (written step by step)
├── Relatorio/
│   ├── main.tex           report (LaTeX)
│   └── figures/
└── _rascunho/             early draft code, kept for reference only (not part of the work)
```

## Robot model

- Units: metres and radians. Every joint rotates about its own local Z axis.
- Joint order from the base to the tip: joint7 (base rotation), joint6 (shoulder), joint5 (elbow),
  joint4 (forearm roll), joint3 (wrist pitch), joint2 (wrist roll).
- TCP (fingertips of the closed gripper): fixed in link21 at (0, 0.000144, 0.26299), same orientation
  as link21 (Z = approach direction, X = finger opening direction).

## Plan

| Step | Topic | Status |
|------|-------|--------|
| 1 | Forward kinematics (from the URDF, numeric and symbolic) | to do |
| 2 | Jacobian and manipulability | to do |
| 3 | Approximate closed-form IK (spherical-wrist approximation) | to do |
| 4 | Exact numerical IK (damped least squares, seeded by step 3) | to do |
| 5 | Joint limits and number of solutions | to do |
| 6 | Moving the arm in Isaac Sim | to do |

## Requirements

- Python 3.12, NumPy, SymPy
- Isaac Sim 6.2 + ROS 2 Jazzy (step 6), with the course scenes in `simulator/`

## How to run

See `USAGE.md`: how to start the simulator scenes and the GUI, and suggested tests for each tab.
