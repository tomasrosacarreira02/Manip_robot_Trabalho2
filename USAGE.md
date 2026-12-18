# Usage — Bravo 7 course simulator and GUI

How to start the simulator, open the GUI and test each part of the work (FK, IK, paths, pick-and-place).
All positions in mm and angles in deg, as typed in the GUI. The full list of test cases and the results so far
are in `sim_test_cases.md`.

## 1. Requirements (already installed on this PC)

| What | Where / how |
|---|---|
| Isaac Sim 6.2 | `~/isaacsim-6.2` (5.1 crashes at start-up on this GPU) |
| ROS 2 Jazzy | `/opt/ros/jazzy` |
| Reset of the scene | `sudo apt install ros-jazzy-simulation-interfaces` (service `/reset_simulation`) |
| Python | system `python3` with NumPy and Tkinter |
| Scene assets | `simulator/assets/` (arm model, tube, room textures; ~122 MB, **not in git**: keep a copy of this folder) |

The course simulator uses its own ROS 2 domain, **42**, and its own topics (`/course/bravo7/...`), so it does not
talk to any other Bravo 7 set-up. Still, run **one Isaac Sim at a time** (GPU memory). Check that no other one
is running:

```bash
pgrep -af isaac-sim
```

## 2. Start the simulator

Two scenes, both in `simulator/`:

| Command | Scene | Use it for |
|---|---|---|
| `./run_sim.sh` (or `./run_sim.sh free`) | `course_scene_free.usda`: arm on its pedestal, **no table and no tube** | FK, Batch, Gripper, IK, Path (lines and arcs) |
| `./run_sim.sh pick` | `course_scene.usda`: arm, table and the tube on the table | Pick |

```bash
cd ~/Desktop/Uni/Douturamento/Manip_robot/Trabalho2_Bravo7_FK_IK/simulator
```

```bash
./run_sim.sh free
```

The script opens the scene and presses Play by itself (`open_and_play.py`). It takes 1–3 min to load. It is ready
when the GUI status bar shows "Simulator: connected". To switch scenes, close the Isaac Sim window and run the
script again with the other scene.

`open_and_play.py` also turns on:
- `/reset_simulation`: the button "Reset the scene" of the Pick tab;
- the **red trail of the TCP**, drawn in the air only during the lines and arcs of the Path tab (not during the
  pick). Each new line or arc clears the previous trail.

## 3. Open the GUI

In another terminal:

```bash
cd ~/Desktop/Uni/Douturamento/Manip_robot/Trabalho2_Bravo7_FK_IK && source /opt/ros/jazzy/setup.bash && python3 scripts/bravo7_gui.py
```

The bar at the bottom shows, live, whether the simulator answers, the measured q and the TCP pose. Without the
simulator the GUI still computes the FK and the IK.

**Initial pose** (use it before every test, so that the tests can be compared):

    q = (232, 41, 127, 152, 114, 263)  ->  TCP ~ (589.7, -242.3, 341.6) mm

Tab FK -> type the 6 values -> "Send to simulator". All joints are at least 40 deg from their limits, away from
singular configurations. q = 0 is the arm upright (TCP ~ 976 mm above the base) and is singular (q5 = 0).

Type the minus sign with the keyboard ("-"). The GUI also accepts the typographic minus ("−").

## 4. Tabs and suggested tests

### FK (free scene)
Set q with the sliders or the boxes -> "Compute FK" (prediction only) or "Send to simulator" (moves the arm and
compares the FK with the TCP measured in the simulator). "Use measured q" copies the current q of the arm.

| Test | q (deg) | Expected |
|---|---|---|
| Initial pose | (232, 41, 127, 152, 114, 263) | TCP ~ (589.7, -242.3, 341.6) |
| Upright | (0, 0, 0, 0, 0, 0) | TCP ~ (2.5, -0.1, 975.6) |

### Batch (free scene)
N random configurations: move, measure, compare with the FK; table, summary and CSV in `results/fk_batch_*.csv`.
Suggested: N = 10, seed 0, margin 5 deg, "Upper hemisphere" checked (keeps the gripper away from the base).

### Gripper (either scene)
0 deg = open, 50 deg = closed. Buttons "Open" and "Close", or the slider and "Send".

### IK (free scene)
1. Initial pose -> "Use current pose" (fills p, z and x with the current TCP).
2. Change p by (+30, 0, -40) -> "Compute IK": status ok, FK(q) vs desired < 0.01 mm.
3. "Move (joint space)": the arm moves; the final error is a few mm (gravity).

### Path — straight lines and arcs (free scene)
Before each test: initial pose -> tab Path -> "Use current TCP" (fills P_i, P_f, C and the axes with the current
TCP) -> change only the field of the test. Keep "Start at the current TCP" checked and "Keep the current
orientation" unless the test says otherwise. V_nom = 50 mm/s, K_n = 1, K_o = 1.

| Test | Button | Change (from "Use current TCP") | Expected |
|---|---|---|---|
| Line y | Run line | P_f: y - 200 | 20 cm line, deviation ~1-2 mm |
| Line x | Run line | P_f: x + 200 | arm stretches (sigma_min ~ 0.06) |
| Line z | Run line | P_f: z - 150 | going down, as in the pick approach |
| Rotate | Run line | P_f: y - 200, "Rotate ... 30 deg about z" | TCP on the line while the tool turns |
| Horizontal circle | Run arc | C: x + 80, n = (0 0 1), alpha = 360 | circle of radius 80 |
| Vertical circle | Run arc | C: y - 80, n = (1 0 0), alpha = 360 | circle facing the base |
| Tilted circle | Run arc | C: x + 80, n = (0 1 1), alpha = 360 | circle tilted 45 deg |
| Start off the path | Run arc | uncheck "Start at the current TCP"; P_i: x + 20; C: x + 20, y - 80; n = (1 0 0); alpha = 180 | the trail joins the half circle |

Rules for the arcs:
- P_i must be in the plane of the circle: (P_i - C) . n = 0 (1 mm tolerance), otherwise "P_i not in the plane"
  and the arm does not move. The radius is R = |P_i - C|.
- n can be any direction (it is normalised), not only x, y or z.
- Always start from the initial pose with "Use current TCP": a C typed for another pose gives another radius
  (e.g. 217 mm instead of 80), and a large circle ends with "joint limits".
- With "Rotate ...", J6 moves at each test and is not reset: go back to the initial pose before the next test,
  otherwise J6 reaches 360 deg and the path stops with "joint limits".
- Avoid centres below the TCP (C = TCP - 80 in z): the arm leaves the safe region.

Each line or arc saves `results/line_*.csv` or `results/arc_*.csv`: time, TCP position, deviation from the path
and measured q. The text box shows the end, duration, maximum and RMS deviation and final error.

### Pick — pick-and-place of the tube (pick scene)
The tube (diameter 40 mm, length 377 mm, 0.5 kg) lies on the table along x. The task starts **from the current pose
of the arm**: open the gripper -> joint-space motion to the pre-grasp (5 cm above the tube) -> straight-line approach
-> close -> straight-line retreat -> joint-space motion to the final pose. The tube is carried, not released.

1. "Reset the scene" (optional): tube back on the table, arm at q = 0 (upright). The pick can start from there,
   or first send the initial pose in tab FK.
2. "Tube of the scene" checked: P_g = (449, 1, -229) mm, a = (0, 0.087, -0.996), t = (1, 0, 0), d_a = 50 mm
   (a is tilted 5 deg: straight down puts J4 at its limit, 0 deg).
3. Final pose: by default the pose at the start of the task. Suggested variants:

| Test | Final position | Final orientation | Expected |
|---|---|---|---|
| P1 | Initial position | Initial orientation | back to the start pose, tube in the gripper |
| P2 | P_end = (450, -250, 200) | Initial orientation | tube carried to the side |
| P3 | P_end = (450, -250, 200) | Rotate 30 deg about z | same point, tool turned 30 deg |

4. "Run pick-and-place". The text box shows "Task: done" or the step that failed. The approach and retreat are
   saved as `results/pick_*_approach.csv` and `results/pick_*_retreat.csv`.

If the final pose cannot be reached, the task stops before moving ("final pose: ..."). Run "Reset the scene"
between tests to put the tube back on the table.

## 5. When something goes wrong

| Message / symptom | Cause | What to do |
|---|---|---|
| Status bar not "connected" | simulator still loading, paused, or another ROS domain | wait; press Play in Isaac Sim; the GUI uses domain 42 |
| "P_i not in the plane" | (P_i - C) . n != 0 | change C only in coordinates other than the one of n (see the arc rules) |
| "joint limits" | a joint reached its range (often J6 after rotations, or a too large circle) | back to the initial pose; smaller radius |
| "not settled" | the arm still moves 0.5 s after the end of a joint-space motion | run again; check that nothing blocks the arm |
| "Reset: no /reset_simulation service" | package missing, or simulator started before it was installed | install `ros-jazzy-simulation-interfaces`, restart the simulator |
| No red trail | simulator started with an old `open_and_play.py` | restart the simulator; its log must say "trail of the TCP ready" |
| Warnings "[PoseTree] ... link21/tcp" in Isaac Sim | harmless | ignore |

## 6. Report

```bash
cd ~/Desktop/Uni/Douturamento/Manip_robot/Trabalho2_Bravo7_FK_IK/Relatorio && pdflatex main.tex && pdflatex main.tex
```

Compile twice: the first pass only collects the section and equation numbers (otherwise "??" in the PDF).

## 7. Files

| File | What it is |
|---|---|
| `bravo7/dh_params.py` | DH table, joint limits, names of the joints in the simulator |
| `bravo7/fk.py`, `jacobian.py`, `ik.py` | forward kinematics, geometric Jacobian, inverse kinematics |
| `bravo7/trajectory.py` | straight line, circular arc, joint-space motion |
| `bravo7/pick_place.py` | pick-and-place of the tube |
| `bravo7/ros_io.py` | ROS 2 link to the simulator (q, TCP, gripper, reset, trail) |
| `bravo7/validation.py` | random configurations for the Batch tab |
| `scripts/bravo7_gui.py` | the GUI |
| `simulator/run_sim.sh`, `open_and_play.py` | start Isaac Sim with a scene |
| `simulator/add_tube.py` | built the pick scene (run once; backup in `simulator/backups/`) |
| `sim_test_cases.md` | all test cases and results |
| `results/` | CSV files written by the GUI |
