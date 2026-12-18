# Simulator test cases (GUI)

Values to repeat the tests in the course simulator with `scripts/bravo7_gui.py`.
All positions in mm, angles in deg. Results are saved by the GUI in `results/` (one CSV per line or arc).

## Start

1. Open the simulator: `simulator/run_sim.sh` (free scene, no table). Wait ~2.5 min until the GUI status bar
   shows "Simulator: connected".
2. Open the GUI:
   `cd ~/Desktop/Uni/Douturamento/Manip_robot/Trabalho2_Bravo7_FK_IK && source /opt/ros/jazzy/setup.bash && python3 scripts/bravo7_gui.py`
3. **Initial pose** (before every test, so that the tests can be compared): tab FK,
   q = (232, 41, 127, 152, 114, 263) -> "Send to simulator".
   TCP ~ (589.7, -242.3, 341.6) mm, all joints at least 40 deg from their limits, away from singularities.
   Do not start from q = 0 (singular: q5 = 0, arm stretched).

Type the minus signs with the keyboard ("-"); the GUI also accepts the typographic minus since 2026-12-18.

## IK (tab IK)

| Test | How | Expected |
|---|---|---|
| IK 1 | "Use current pose", change p by (+30, 0, -40), "Compute IK", "Move (joint space)" | IK status ok, check FK(q) vs desired < 0.01 mm, final position error of a few mm (gravity) |

## Straight lines (tab Path)

"Use current TCP" fills P_i, P_f and C with the TCP; then add to P_f the values below. Keep "Start at the current
TCP" checked and "Keep the current orientation" selected unless the test says otherwise. V_nom = 50 mm/s unless
stated.

| Test | Add to P_f (x, y, z) | K_n | Orientation | Purpose |
|---|---|---|---|---|
| L1 | (+200, 0, 0) | 0 | constant | no correction (as K_n = 0 in TP1) |
| L2 | (+200, 0, 0) | 1 | constant | nominal correction |
| L3 | (+200, 0, 0) | 5 | constant | strong correction; +x stretches the arm (sigma_min ~ 0.06) |
| L4 | (-200, 0, 0) | best of L1-L3 | constant | |
| L5 | (0, -200, 0) | idem | constant | the line with most margin (start here) |
| L6 | (0, +200, 0) | idem | constant | |
| L7 | (0, 0, -150) | idem | constant | going down, as in the pick approach |
| L8 | (0, 0, +150) | idem | constant | |
| L9 | (0, -200, 0) | idem | **rotate 30 deg about the tool axis z** (section below) | TCP stays on the line while the tool rotates |
| L10 | (0, -200, 0) | idem | constant | V_nom = 25 and 100 mm/s, effect of the speed |

## Circular arcs (tab Path)

**Rule for every arc:** P_i must be in the plane of the circle,

    (P_i - C) . n = 0      (tolerance 1 mm; otherwise "P_i not in the plane" and the arm does not move)

and the radius is R = |P_i - C|. n can be any direction (it is normalised by the code), not only x, y or z.
To choose C for a given n: take for C - P_i a vector perpendicular to n (for n = (a, b, 0), e.g. (-b, a, 0)) and
scale it to the radius. With n along x, y or z this means: change in C only coordinates other than the one of n.

"Use current TCP" fills C with the TCP; then change C as in the table. Radius 80 mm.

| Test | Change in C | Normal n | alpha | K_n | Orientation |
|---|---|---|---|---|---|
| C1 | x + 80 | 0 0 1 (horizontal) | 360 | 1 | constant |
| C2 | x + 80 | 0 0 1 | 360 | 5 | constant |
| C3 | y - 80 | 1 0 0 (vertical) | 360 | 1 | constant |
| C4 | y - 80 | 1 0 0 | 360 | 5 | constant |
| C5 | y - 80 | 1 0 0 | 360 | 5 | **rotate 30 deg about the tool axis z** |
| C6 | x + 80 | 0 0 1 | 180 | 5 | constant (half circle) |
| C7 | x + 80 | 0 1 1 (tilted 45 deg) | 360 | 1 and 5 | constant |
| C8 | x - 56.57, y + 56.57 | 1 1 0 (vertical, diagonal) | 360 | 1 and 5 | constant |

Check (P_i - C) . n = 0 for C7: (-80, 0, 0) . (0, 1, 1) = 0; for C8: (56.57, -56.57, 0) . (1, 1, 0) = 0.

With "Rotate the current orientation" selected, J6 moves at each test and is not reset: go back to the initial pose
before each test, otherwise J6 reaches its limit (360 deg) and the path stops with "joint limits".

Avoid centres below the TCP (C = TCP - 80 in z): the arm leaves the safe region at some points.

## Final orientation for the rotation tests (L9, C5)

Select "Rotate the current orientation by (deg) ... about the tool axis", angle 30, axis z. The GUI computes
R_f = R_i R(30 deg, z) from the current pose, so nothing needs to be computed by hand. Axes x and y can be tested
in the same way (e.g. 20 deg about x, which tilts the tool).

With the option "Axes z and x of the tool", x no longer needs to be exactly perpendicular to z: the GUI removes
the component of x along z (error only if x is almost parallel to z). For the initial pose, the same rotation of
30 deg about z is z = (0.8234, -0.1002, 0.5586), x = (0.0422, -0.9707, -0.2364).

## Start away from the path (as test 5 of TP1)

Uncheck "Start at the current TCP" and type P_i. "Use current TCP" fills P_i with the TCP; then add the offset.
The TCP starts 20 mm away from the path and the term K_n u_n brings it to the path.

| Test | P_i | Path | K_n | Expected |
|---|---|---|---|---|
| S1 | TCP + (0, 0, +20) | line, P_f = TCP + (0, -150, +20) | 1 | deviation from 20 mm decays slowly (time constant 1/K_n = 1 s) |
| S2 | idem | idem | 5 | decays ~5 times faster (0.2 s) |
| S3 | TCP + (+20, 0, 0) | arc, C = TCP + (+20, -80, 0), n = (1 0 0), alpha 180 | 1 | idem for the circle |
| S4 | idem | idem | 5 | idem |

For the arcs, the coordinate of P_i along n must be equal to that of C (P_i in the plane of the circle). The
radius is R = |P_i - C| = 80 mm, so here the TCP starts 20 mm out of the plane of the circle (along n), at the
right distance from C.
Offline (fake arm, instant response), S2 reached P_f with a final error of 0.3 mm.

## Pick-and-place (tab Pick, scene with the table)

1. Close the free simulator and open the pick scene: `simulator/run_sim.sh pick`. The tube
   (assets/objects/Simple_Tube_Largest.usd, diameter 40 mm, length 377 mm, 0.5 kg) lies on the table along x.
   The scene was built by `simulator/add_tube.py` (backup before it: `simulator/backups/course_scene_before_tube.usda`),
   which also sets the gripper physics: rigid mimic joint, jaw friction 1, 240 physics steps per second.
2. The task starts from the current pose of the arm. "Reset the scene" (tab Pick) puts the tube back on the table
   and the arm at q = 0 (upright, TCP ~ 976 mm above the base); the pick can start from there or from the initial
   pose above. From both, the joint-space move to the pre-grasp stays above the table (lowest link frame at
   z = -179 mm, at the pre-grasp itself; table top at z = -250 mm).
3. Tab Pick ("Tube of the scene" checked fills these values):

| Field | Value | Why |
|---|---|---|
| P_g | (449, 1, -229) mm | centre of the tube in base_link (world (0.449, 0.001, 0.771) m, base at z = 1 m) |
| a | (0, 0.087, -0.996) | 5 deg sideways from vertical: straight down puts J4 at its limit (0 deg) |
| t | (1, 0, 0) | axis of the tube |
| d_a | 50 mm | pre-grasp distance |

IK (offline): grasp q = (266, 63, 84, 9, 34, 349) deg, pre-grasp q = (266, 55, 85, 7.5, 41, 350) deg,
sigma_min ~ 0.11.

## Results so far (2026-12-18)

| File | Test | Deviation max / RMS (mm) |
|---|---|---|
| line_20261218_105218 ... 110047 | lines of 15-25 cm in x, y and diagonal, constant orientation | 0.9-2.0 / 0.6-1.3 |
| arc_20261218_111727, 111752, 111859 | partial horizontal arcs, K_n = 1 | 4.8-8.4 / 2.8-6.2 |
| arc_20261218_112606 | not valid: centre almost at the TCP (radius of a few mm) | - |
| arc_20261218_113035 | vertical full circle, n = (1 0 0), constant orientation | 4.8 / 3.7 |
