# Mini Golf Robot — Team Lilliputtians

ME 461 Final Project, Fall 2026 (UIUC)

**Team:** Simi Kama · Grace Carsello · Lucas Lombana Arias · Nick Karamanian

The robot car (car mode, two driven wheels + caster) lawnmower-sweeps a 12×12 ft walled area, finds a brightly colored golf ball and a colored "hole" on the ground with the onboard OpenMV camera, drives to a setup point behind the ball, aligns, and pushes the ball into the hole with a passive mechanism. A Python GUI (over the ESP32 link) shows the map and lets us tune gains live.

## Success criteria

| # | Goal | Type |
|---|------|------|
| 1 | Sweep the area and detect hole (2D) and ball location by color thresholding within 5 min | Core |
| 2 | Position itself to push the ball into the hole 80% of the time | Core |
| 3 | Push the ball in with a passive mechanism | Core |
| 4 | 3D hole: detect the open side and push the ball in through it | Stretch |

## System

```
 Dist Sensor 1 ─┐                 ┌─ OpenMV (color thresholding)
 Dist Sensor 2 ─┴── CAN ──┐  ┌── UART ─┘
                          ▼  ▼
                 RedBoard (F28379D, C)
              path planning & calculations
                          │
                        ESP32 ──── Python GUI (map display, gain tuning)
```

## Ownership

| Area | Owner | Scope |
|------|-------|-------|
| Vision | Nick | Color thresholding, tuning, sending the right data for the right colored objects |
| Sweep + car position | Grace | Basic movement for sweeping (modifying Lab 6 code), calculating car position |
| Camera data + locating | Lucas | Receiving OpenMV data, turning to and locating the ball and hole; correcting drift from the walls during the sweep; checking both were found before the push (`FOUND_CHECK` state) |
| Setup + push | Simi | Best location + angle to hit the ball from, going there, motor commands to push it |

Open: moving around the ball if it's in the sweep path and the hole hasn't been found yet.

## Timeline

| Week | Milestones |
|------|-----------|
| Nov 11–15 | Camera mount + color detection · state machine skeleton · sweep path |
| Nov 16–22 | Camera → RedBoard link · full 12×12 sweep with wall re-zero · GUI map |
| Nov 23–29 | Ball + hole (x, y) from pixel-row range · sweep → detect → stop |
| Nov 30–Dec 2 | **Midpoint check-in:** finds ball + hole, shows on map |
| Dec 3–9 | Drive behind ball · align · push |
| Dec 10–13 | Full runs + tuning · stretch goals if time |
| **Dec 14, 8–11 AM** | **Final demo** |

## Risks / fallbacks

- Ball doesn't go straight or far enough → add a servo swing, switch to pushing, or give more run-up room.
- Camera can't localize ball/hole accurately → sweep the camera angle, add distance sensing.
- Odometry drift → more wall re-zero points.
- Car needs to go past the wall to reach the ball → tighter bounding box for ball placement.

## Motion functions

In `workspace/MiniGolf/FinalProject_main.c` (Dan's final-project starter with our MiniGolf code moved in; the old `MiniGolf_main.c` has been deleted, it is still in the git history). Each one is called once per 4 ms SWI tick from a state and sets `Vref`/`turn` for that tick only; it never waits inside (that would freeze the robot). Most return a status each tick:

- `MOTION_RUNNING`: not there yet, call it again next tick
- `MOTION_DONE`: finished and stopped, move to the next step
- `MOTION_BLOCKED`: can't finish (wall in the way), robot stopped

| Function | What it does | Finishes when | Returns |
|---|---|---|---|
| `driveHeading(heading, speed)` | Drives while steering to hold a direction; pivots in place first if more than ~30° off | Never: "keep going this way" has no end, so the caller decides when to stop | nothing (`void`) |
| `turnTo(heading)` | Turns in place to face a direction | Within 3° for 100 ms | `MOTION_DONE` |
| `goToPoint(x, y, speed)` | Turns toward the point and drives there, slowing near it (doesn't avoid the ball yet) | Within `goal_tol` (5 cm) | `MOTION_DONE`, or `MOTION_BLOCKED` if something is within 100 mm in front |
| `sweepStep()` | Whole lawnmower sweep in six steps (`sweep_phase`): 0 drive the lane to the wall (slowing over the last 300 mm) → 1 stop + re-zero on the wall → 2 turn 90° toward the next lane → 3 shift forward one lane → 4 turn 90° to face down the new lane → back to 0, or 5 done. Turns left on even lanes, right on odd lanes. Call `sweepReset()` once before the first `sweepStep()` (it sets the first lane line to the robot's current y; without it the robot steers toward y = 0). Stop calling `sweepStep()` to look at the ball, call it again to resume; `sweepReset()` also starts over | Arena covered (no room for another lane) | `MOTION_DONE` |
| `stopRobot()` | Sets `Vref` and `turn` to 0 for this tick | Immediately | nothing (`void`) |

`setupPoint()` doesn't move the robot: from `ball_x`, `ball_y`, `hole_x`, `hole_y` it computes the spot 9 in behind the ball (on the hole → ball line) into `setup_x`, `setup_y`, and the heading that faces the hole into `setup_h`. It returns the hole-to-ball distance (m).

Example (in a state):

```c
case POSITION:
    if (goToPoint(setup_x, setup_y, drive_speed) == MOTION_DONE) curr_state = STOPPED;
    break;
```

### Tuning values

Globals near the top of `FinalProject_main.c` (`Kct` is with the motion functions). The GUI can set the first six while driving, through slots 3–8 of the packet it sends; a box left at 0 keeps the current value.

| Value | Default | What it is | Raise if | Lower if |
|---|---|---|---|---|
| `drive_speed` (GUI) | 0.25 m/s | Cruise speed | | |
| `Kh` (GUI) | 0.6 | Heading gain: how hard it steers toward the target heading | It drifts off course | It wobbles side to side |
| `turn_max` (GUI) | 0.25 m/s | Largest turn a motion function can command | Turns are too slow | It spins or overshoots |
| `KPturn` (GUI) | 3.0 | Turn gain of the wheel PI: how hard the wheels correct to make the commanded turn | Turns lag | It wobbles |
| `goal_tol` (GUI) | 0.05 m | `goToPoint` counts as arrived within this distance | It drives back and forth at the goal | Stops need to be more precise |
| `wall_stop_mm` (GUI) | 250 mm | Sweep stops this far from the front wall | | |
| `goal_near` | 0.12 m | `goToPoint` stops steering and drives straight in within this distance | It still circles the goal | It stops off to the side of the goal |
| `Kct` | 2.0 | Sweep: how hard it steers back onto the lane line | Lanes drift | It snakes |
| `cam_frames` | 3 | Camera packets in a row needed to change `ball_seen` / `hole_seen` | One bad frame still flips it | It reacts too slowly |
| `Kcam` | 0.002 | `centerBlob` turn gain (m/s per column) | Centering is slow or stops short | It swings past center |
| `cam_center_col` | 160 | Image column that is straight ahead of the robot | It ends up aimed right of the ball | It ends up aimed left |
| `cam_deadband` | 6 columns | `centerBlob` counts as centered within this | It keeps hunting left/right | The aim needs to be more exact |
| `ball_k`, `ball_c` | 18.21, -0.0744 | Ball distance (m) = `ball_k`/sqrt(area) + `ball_c` | Distances read too short (raise `ball_k`) | Distances read too long (lower `ball_k`) |
| `hole_k`, `hole_c` | 6.363, -0.0777 | Hole distance (m) = `hole_k`/cube root(area) + `hole_c` | Distances read too short (raise `hole_k`) | Distances read too long (lower `hole_k`) |
| `cam_dist_max` | 2.0 m | Farthest distance `ballDist` and `holeDist` return | Far balls all read the same distance | Far readings are too noisy |

Measured Dec 2: arena 125 in × 11 ft (`ARENA_X`, `ARENA_Y`); front sensor 2 in ahead of robot center, right sensor 4 in right of it and angled 45°; both distance sensors read about 25 mm too long (280 mm at 10 in, 380 mm at 14 in), which is `sensor_bias_mm`. Measured Dec 8: blob area with the ball 7 to 12 in and the hole 8 to 16 in from the robot front, used to fit `ball_k`, `ball_c`, `hole_k` and `hole_c`. `cam_offset` is 2 in, assuming those were measured from the front sensor.

## Repo layout

This is a standard ME 461 repo (course code from `COECSL/ME461Fall26` merged in) plus our project files.

| Path | What |
|------|------|
| `C2000Ware_26_01_00_00/device_support/f2837xd/examples/cpu1/MiniGolf/` | Team CCS starter — a copy of `LAB6starter` renamed to `MiniGolf` |
| `workspace/MiniGolf/` | Our CCS project once imported (this is where the RedBoard code lives) |
| `final_project/openmv/` | OpenMV MicroPython scripts (vision) |
| `final_project/python_gui/` | Python GUI / ESP32 client |
| `final_project/cad/` | 3D-printed enclosure and mounts |
| `final_project/docs/` | Pitch deck, assignment, midpoint/final material |
| `final_project/progress_log.md` | Dated work record (graded — see below) |

## Setup (each person, each PC)

1. Accept the GitHub collaborator invite.
2. Make the **same** root folder on every PC: `C:\lucas16` (exact name; the CCS project has `C:/lucas16/ME461_repo_final/...` paths baked in, so any other location will not build)
3. In that folder, open Terminal:
   ```
   git clone <this repo's URL>
   cd ME461_repo_final
   InitialGitMergeForME461Fall26.bat
   ```
4. In CCS, open workspace `C:\lucas16\ME461_repo_final\workspace`.

**Already done:** `workspace/MiniGolf` is imported and committed. Do not import from `examples\cpu1\MiniGolf` again. After cloning, open the workspace above and, if MiniGolf does not show up, File → Import Projects → browse to `workspace\MiniGolf` (leave "copy into workspace" unchecked).

## Day-to-day

```
git pull                      # always first
git add workspace final_project
git commit -m "what you did"
git push origin main
```

- Pull before you start, push when you stop. Small commits, clear messages.
- Pick up course updates (e.g. LAB6/LAB7 starter changes) with `CheckForCourseFileUpdates.bat`. They land in the `examples` folder — copy what you need into `workspace/MiniGolf` by hand.
- Two people editing the main `.c` at once = merge conflicts. Coordinate in the group chat, or keep your piece in its own `.c/.h` file (e.g. `pathplan.c`, `statemachine.c`, `vision_uart.c`).

## Progress records

Individual effort is a big part of the grade. Add a dated entry to [`progress_log.md`](progress_log.md) for each work session.
