# Simulator test cases (GUI)

The tests of the report, to repeat them in the course simulator with `scripts/bravo7_gui.py` (how to start the
simulator and the GUI: `USAGE.md`). All positions in mm, angles in deg. The GUI saves the results in `results/`.
The demonstration videos and the logs of each test are in the Drive folder given in the report.

**Initial pose** (start of every test unless said otherwise): tab FK, q = (232, 41, 127, 152, 114, 263) ->
"Send to simulator". TCP ~ P_0 = (589.0, -241.2, 346.0), all joints at least 40 deg from their limits.

Common parameters of the paths: V_nom = 50 mm/s, K_o = 1 1/s, dt = 0.05 s, P_f,thresh = 2 mm.

## FK (Section 2.3) and IK (Section 4.4)

Tab Batch, N = 10, radio button FK or IK (the IK batch used the same random configurations as the FK batch).
CSV files: `results/fk_batch_20261218_173928.csv` and `results/ik_batch_20261218_191943.csv`.

| Section | Error (max) | Positioning error in the simulator (max) |
|---|---|---|
| FK | 0.082 mm / 0.0053 deg | 1.96 mm / 0.197 deg |
| IK | 0.0098 mm / 1.45e-4 deg | 1.93 mm / 0.195 deg |

## Straight line (Section 5.1.5, free scene)

Tab Path -> "Use current TCP" -> P_f = P_0 + (150, -100, -100) -> "Run line".

| Test | K_n | Other | Deviation max / RMS (mm) | Final error (mm) |
|---|---|---|---|---|
| L1 | 0 | | 6.10 / 4.42 (not settled) | 10.09 |
| L2 | 1 | | 1.70 / 1.03 | 2.00 |
| L3 | 5 | | 0.59 / 0.26 | 0.64 |
| L4 | 5 | "Rotate ... 30 deg about z" | 0.92 / 0.28 | 0.05 |
| L5 | 1 | uncheck "Start at the current TCP", P_i = P_0 + (-20, 40, -40) (TCP 52.6 mm from the line) | 52.6 / 16.76 | 1.97 |
| L6 | 5 | idem | 52.6 / 10.36 | 0.46 |
| L7 | 3 | idem | 52.6 / 11.63 | 0.31 |

## Circular arc (Section 5.2.5, free scene)

Tab Path -> "Use current TCP" -> C = P_0 + (56.6, -56.4, 0), n = (1 1 1), alpha = 360 -> "Run arc".
Radius 80 mm. P_i must be in the plane of the circle, (P_i - C) . n = 0 (tolerance 1 mm).

| Test | K_n | Other | Deviation max / RMS (mm) | Final error (mm) |
|---|---|---|---|---|
| C1 | 0 | | 58.09 / 38.25 (not settled) | 58.56 |
| C2 | 1 | | 6.52 / 4.61 | 1.94 |
| C3 | 5 | | 2.11 / 1.22 | 1.65 |
| C4 | 5 | "Rotate ... 30 deg about z" | 1.63 / 1.05 | 0.09 |
| C5 | 1 | uncheck "Start at the current TCP", P_i = P_0 + (28.9, 28.9, 28.9), C = P_0 + (85.5, -27.5, 28.9) (circle 50 mm away along n) | 50.1 / 12.02 | 1.95 |
| C6 | 5 | idem | 50.1 / 7.29 | 1.92 |
| C7 | 3 | idem | 50.1 / 9.40 | 1.45 |

## Pick-and-place (Section 6.2, pick scene)

`simulator/run_sim.sh pick`. "Reset the scene" before each test. Tab Pick, "Tube of the scene" checked:
P_g = (449, 1, -229), a = (0, 0.087, -0.996) (tilted 5 deg), t = (1, 0, 0), d_a = 100 mm (type it, default 50).
Approach and retreat with K_n = 1.

| Test | Start | Final pose | Approach max (mm) | Retreat max (mm) | Final pose error |
|---|---|---|---|---|---|
| P1 | initial pose | initial pose | 1.46 | 5.42 | 8.06 mm / 1.46 deg |
| P2 | initial pose | P_end = (450, -250, 200), initial orientation | 1.60 | 5.39 | 7.67 mm / 1.30 deg |
| P3 | initial pose | P_end = (450, -250, 200), rotate 30 deg about z | 1.60 | 5.40 | 8.27 mm / 1.42 deg |
| P4 | q = 0 | q = 0 | 1.52 | 5.38 | 0.18 mm / 0.03 deg |

The tube was held until the end in the four tests.
