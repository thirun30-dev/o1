# UMBmark odometry test

UMBmark (Borenstein & Feng, 1996) measures the **systematic** odometry error of a differential-drive robot. The robot drives a square using only its wheel odometry, 5 times clockwise (CW) and 5 times counter-clockwise (CCW). Each time, you measure how far the real end position is from the start.

* CW and CCW end points form two clusters. Find each cluster's centre of gravity (x_cg, y_cg).
* r_cw = √(x_cg,cw² + y_cg,cw²), and r_ccw is computed the same way.
* **Score: E_max,syst = max(r_cw, r_ccw). Lower is better.**

The test tool also estimates the two systematic errors behind the score, the wheel diameter ratio **E_d** and the wheelbase factor **E_b**, and suggests corrected `drivetrain.yaml` values.

| Part | Location |
|---|---|
| Runner (drives the robot, records results) | `optimus_bot/scripts/umbmark_node.py` |
| Analysis (score, plot, calibration) | `optimus_bot/scripts/umbmark_analysis.py` |
| Results | `~/optimus_data/umbmark/<date_time>/` → `runs.csv`, `report.md`, `report.json`, `umbmark.png` |

---

## 1. Before the test day

On the robot computer:

```bash
cd ~/o1 && git pull
cd optimus_ws && colcon build --packages-select optimus_bot && source install/setup.bash
```

Bring:

* a 5 m tape measure and a steel rule
* masking tape and a fine marker
* a set square (or a large book corner) and a plumb line (or a small spirit level held vertically)
* a phone to photograph each end position (a useful backup)

## 2. Floor setup

| Item | Value |
|---|---|
| Square side | **2 m** default (`--side`). The paper uses 4 m; bigger squares show errors more clearly. |
| Clear floor | side + 0.8 m in each direction. For a 2 m square, about 2.8 × 2.8 m with nothing inside. |
| Surface | One flat, clean, hard floor. No mats, cables, joints or slopes along the path. |

The square starts **straight ahead** from the start pose.

* **CCW** (left turns) uses the floor ahead and to the **left** of the start.
* **CW** (right turns) uses the floor ahead and to the **right**.

So you need clear floor on both sides of the start line.

```
            CCW square (left turns)                 CW square (right turns)
        ┌────────────────────┐                ●=R═══F═► start, facing forward
        │                    │                  │                    │
        │                    │                  │                    │
        ●=R═══F═► start  ─────┘                  └────────────────────┘
```

### Measuring points on the robot

Optimus's hub motors sit at the centre of the body, so `base_link` is the body centre. Measure two points on the body centre-line instead of the hidden centre:

* **FRONT point**: middle of the front face, at floor level (0.30 m ahead of the centre)
* **REAR point**: middle of the rear face (0.30 m behind the centre)

These points are **0.60 m apart**, the default for `--point-spacing`. Mark both with tape on the robot. To find the floor spot below each point, use a plumb line or hold a set square against the face.

### Start marks on the floor

1. Lay a straight tape **start line** about 1.5 m long on the floor. This is the x-axis.
2. Put the robot on it so both the FRONT and REAR points sit exactly over the line.
3. Draw a fine cross on the floor directly below each point: these are the **front mark** and **rear mark**.
4. Before every run, put the robot back so both points are over their marks again, within about 1 mm. This placement is the most important part of the test.

## 3. Pre-flight checklist

* [ ] Battery charged. Note the voltage from the dashboard (with the sensor hub connected) in your notes.
* [ ] Robot bringup running. In the dashboard **Map & Nav** screen, the mode is **READY**. Do not start AMCL or Nav2: they would fight the test.
* [ ] Dashboard joystick released; external gamepad joystick **OFF**.
* [ ] Hardware stop button within reach of the operator.
* [ ] The test path is clear. The tool pauses if the LiDAR sees something closer than 0.45 m ahead, but it is not a safety system.
* [ ] **Dry run first:** `--side 1.0 --runs 1` to watch the robot's behaviour before the real session.

## 4. Run the test

```bash
ros2 run optimus_bot umbmark_node.py --side 2.0 --runs 5
```

For each run the tool:

1. asks you to put the robot on the start marks, then waits for **Enter**;
2. counts down 3 s and drives the square: 4 legs, each followed by a 90° turn in place, ending at the start heading;
3. prints where odometry thinks it ended (a few mm from zero);
4. asks for your measurements (below) and saves the run immediately.

It does 5 CW runs, then 5 CCW runs, then prints the report.

| Key | Action |
|---|---|
| Enter | start the run |
| `s` | skip the rest of this direction |
| `q` | quit; the results so far are saved |
| Ctrl+C | stop the robot immediately and end the session |
| E-STOP (dashboard or button) | the run aborts and is not counted; clear the E-STOP, then repeat the run |

Defaults: 0.20 m/s, 0.40 rad/s, with gentle acceleration (slow driving keeps wheel slip out of the result). Change them with `--speed`, `--turn-speed`. Use the same settings for every run in a session.

To continue an interrupted session, pass its folder: `--out ~/optimus_data/umbmark/<date_time>`. Use `--only cw` or `--only ccw` to run a single direction.

## 5. Measure after each run

Do not touch the robot. For each of the two points, find the floor spot directly below it with the plumb line or set square, and measure from that point's own start mark:

| Value | Meaning | Sign |
|---|---|---|
| **dx** | distance **along** the start line | + = further forward than the mark |
| **dy** | distance **across** the start line (perpendicular) | + = to the robot's **left** (as it faced at the start) |

Enter four numbers in **mm**: FRONT dx, FRONT dy, REAR dx, REAR dy. The tool turns them into the position and heading error of the robot centre. If you can't measure right away, type `skip` and fill in the `front_dx_mm … rear_dy_mm` columns in `runs.csv` later. Then compute `ex_m`, `ey_m` by running the analysis again (section 6).

Tip: photograph the end position with the tape in view before you move the robot.

### Data sheet (backup on paper)

| Run | Dir | Front dx | Front dy | Rear dx | Rear dy | Notes |
|---|---|---|---|---|---|---|
| 1 | CW | | | | | |
| 2 | CW | | | | | |
| 3 | CW | | | | | |
| 4 | CW | | | | | |
| 5 | CW | | | | | |
| 6 | CCW | | | | | |
| 7 | CCW | | | | | |
| 8 | CCW | | | | | |
| 9 | CCW | | | | | |
| 10 | CCW | | | | | |

## 6. Results

The report is written automatically at the end. To regenerate it (for example after editing `runs.csv`):

```bash
ros2 run optimus_bot umbmark_analysis.py ~/optimus_data/umbmark/<date_time>
```

* `umbmark.png`: CW (red) and CCW (blue) end points, their centres of gravity, and the r circles
* `report.md`: E_max,syst, the cluster table, E_d / E_b, and suggested `drivetrain.yaml` values

**Reading it:**

* Tight clusters far from the origin mean **systematic** error. Calibration fixes this.
* Large scatter within a cluster means **non-systematic** error: slip, floor, placement. Calibration cannot fix it. The report warns when the E_d / E_b fit does not explain the data, so do not apply the suggested values in that case.
* A scale error common to both wheels does not show up on a closed square. To check distance, drive a measured straight line separately.

## 7. Apply the calibration and verify

1. Put the suggested `wheel_separation` in `optimus_bot/config/drivetrain.yaml`.
2. The drivetrain node has one `wheel_radius`, so a separate left/right correction (E_d) needs a small code change. That is only worth it if |E_d − 1| > 0.001.
3. Rebuild, restart the bringup, and run UMBmark again with the **same** side length and speeds.
4. Compare E_max,syst before and after. Borenstein reported about a 10× improvement after calibration on their robots.

Keep each session folder, and record the before/after scores together with the floor type and battery voltage.
