# Progress Log — Team Lilliputtians

Dated record of work, for the TAs and Dan. Newest at the top. Copy the template for each session.

<!--
## YYYY-MM-DD — short title
**Who:** 
**Where / staffed?:** lab, OH / outside staffed hours
**Done:** 
**Test results / evidence:** (numbers, photos, video links, commit hashes)
**Next:** 
-->

## 2026-12-13 — Full runs working: straight push, wall position fixes off, camera range test
**Who:** Simi, Grace, Lucas, Nick
**Where / staffed?:** ECEB / seen by Dan and Neel
**Done:**
- Driving around the ball finished: `goToPoint()` steers around it only when `avoid_on` is 1, inside a 0.3 m circle (at 0.2 m the front of the robot still reached the ball). In the sweep, the robot goes around only if the ball is in its lane, and goes back to sweeping once it is 0.4 m past it. Avoidance is off during the push.
- Measured what the camera can see with the ball at known spots (table below). `cam_center_col` changed from 160 to 200 because a ball straight ahead shows up near column 200.
- Tried looking for the ball again right before the push, since the saved position was off by about 0.3 to 0.5 m. In the two runs we filmed, the robot timed out without seeing it, so this was taken out. The sweep now goes straight to the push once both are found.
- Turned off the x/y corrections from the walls (`fixFromWall()`), which we suspected were shifting the robot's position after the ball was saved. The heading correction from the right wall is still on.
- `ball_seen` and `hole_seen` go back to 0 after 15 empty camera packets in a row (`cam_lost`), instead of never.
- The robot now waits 4 s after the gyro calibration before it starts sweeping.
- Push: tried driving to the ball, then to a point past it, but the robot swerved right and shook at the end. It now turns to face the hole and drives straight on that heading for 0.5 m, which ends 0.1 m past the ball, then stops for good (`ball_has_been_hit`).
- More exact lineup: `goal_tol` from 0.05 to 0.01 m and the `turnTo()` tolerance from 0.05 to 0.015 rad.
- Top push speed lowered from 2 to 1 m/s. Tried a 0.5 m/s sweep and went back to 0.25 m/s.
- GUI start script: clearer messages when the robot's Wi-Fi program is already running, and the window closes with the GUI.

**Test results / evidence:** Commits f4d2380 to 295ab2e. Phone videos of the runs (IMG_7147, IMG_7149, IMG_1197).
- Last version (295ab2e): finds the ball and hole, lines up and pushes with a good heading, no swerving or shaking. Not perfectly accurate, but good enough.
- Before that, the robot drifted about 5° right during the push (IMG_1197).
- Camera range test:

| Ball position from the robot front | Seen | Area (pixels) | Column |
|---|---|---|---|
| 0.4 m ahead | 100% | 1034 | 194 |
| 0.3 m ahead | 100% | 2186 | 204 |
| 0.3 m ahead, no glare | 100% | 2325 | 230 |
| 0.2 m ahead | 100% | 4484 | 199 |
| 0.1 m ahead | 0% | - | - |
| 0.2 m ahead, 0.1 m left | 100% | 2568 | 17 |
| 0.2 m ahead, 0.1 m right | 0% | - | - |

**Next:** final demo, Dec 14.

## 2026-12-12 — Driving around the ball, sweep straight to the push
**Who:** Simi, Grace, Lucas, Nick
**Where / staffed?:** ECEB / seen by Dan and Neel
**Done:**
- First version of driving around the ball did not work and was undone, then rebuilt: near the ball, `goToPoint()` drives 90° left of the goal direction until it is clear. Added a sweep step that goes to a point past the ball and then continues the sweep.
- Found why going home drove into the wall: the home position 0.5 m was stored as an integer, so it became 0 (the corner). Fixed it, then skipped the HOME state so the robot goes from the sweep straight to the push.
- Sweep lanes are 0.20 m apart instead of 0.30 m, because the camera view is narrow.
- The spot behind the ball moved back from 9 in to 12 in, then to 0.4 m, so it stays clear of the area the robot steers around.

**Test results / evidence:** Commits 7d07c09 to 6209fec. Driving around the ball partly worked by the end of the night (fbece88, 6209fec).
**Next:** make driving around the ball reliable; get the push to line up with the ball.

## 2026-12-11 — Distance curves on the robot, push steps, HOME state, one-click GUI start
**Who:** Simi, Grace, Lucas, Nick
**Where / staffed?:** ECEB / seen by Dan and Neel
**Done:**
- New fourth-degree curves for ball and hole distance from blob area, in the camera script and in `ballDist()` / `holeDist()`. Fixed an inches-to-meters mistake in the C version. Added the script that finds the curves (`openmv/line_of_best_fit_code.py`).
- The push now runs as three steps that each wait for the last one to finish: go to the spot behind the ball, turn toward the hole, push. Before, all three were called in the same tick.
- Fixed `ball_seen` and `hole_seen` always being set back to 0.
- Added a HOME state that drives the robot home between the sweep and the push.
- Added `start_robot.bat` and `robot_connect.py`: one double-click checks that the robot is on, starts its Wi-Fi program and opens the GUI, without PuTTY.

**Test results / evidence:** Commits 55d2faa to 883f7a1. The robot went home after the sweep, but drove into the wall when switching to the push.
**Next:** fix the drive into the wall; add driving around the ball; check the spot behind the ball.

## 2026-12-10 — Ball distance tuning
**Who:** Simi, Nick
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Simi and Nick to check)
**Done:**
- Simi: tuned the ball distance in the camera script, and gave `goToPoint()` a `slowdown` option so the push doesn't slow down before it reaches the ball.
- Nick: replaced the ball distance equation in the camera script with a line of best fit, and raised its blob area threshold from 200 to 2000.

**Test results / evidence:** Commits e9f6d43 (Simi), cf0ca47 (Nick). Distances were consistently off by about half an inch.
**Next:** take better distance measurements and redo the fit.

## 2026-12-09 — Code cleanup, push speed from distance
**Who:** Simi, Lucas
**Where / staffed?:** not recorded (Simi's part written by Lucas from the git history; Simi to check)
**Done:**
- Simi: cleaned up `FinalProject_main.c`. States are now SWEEP 1, POSITION 2 and STOPPED 3, and the check that both the ball and hole were found moved from `FOUND_CHECK` into the last sweep step.
- Simi: push speed now depends on the ball-to-hole distance, up to 2 m/s.
- Lucas: put back the ball and hole distance from blob area (`ballDist()`, `holeDist()`) and merged it with Simi's cleanup.

**Test results / evidence:** Commits c2c715b, 9ce61a1 (Simi), 1a7fa52, b54e66b (Lucas). No robot tests recorded.
**Next:** tune the ball distance.

## 2026-12-08 (afternoon) — Camera sees the ball and hole, distance from blob area
**Who:** Grace, Nick, Lucas
**Where / staffed?:** not recorded / Dan helped with the serial problem (Grace's and Nick's parts written by Lucas from the git history; Grace and Nick to check)
**Done:**
- Grace: got the camera to see the ball and hole and plot both on the GUI map, after Dan fixed a serial problem. Worked out how to reset the ESP32.
- Nick: raised the blob area threshold to 2000 in `threshold_test.py`.
- Lucas: wrote `ballDist()` and `holeDist()`, which turn blob area into distance and replace the row-based `rowToDist()`. Fit to measurements with the ball 7 to 12 in and the hole 8 to 16 in from the robot front. Undone the same evening, put back Dec 9.

**Test results / evidence:** Commits 2895d85 (Grace), 682ed80 (Nick), bdb66b0, d871d54 (Lucas). The ball and hole show up on the map, but the color thresholds and distances still need work.
**Next:** fix the thresholds and distances, then test the steps after the sweep.

## 2026-12-08 — Found check between the sweep and the push, why the sweep misses the ball
**Who:** Lucas
**Where / staffed?:** home / outside staffed hours
**Done:**
- The `HOME` state is now `FOUND_CHECK` (`runRobotFoundCheck()`, still state 20). It goes to POSITION only if both the ball and the hole were located, and to STOPPED if not. Before, it was a placeholder that always went to POSITION, so a missing ball or hole would have been used as (0, 0).
- Decided not to drive home before the push: the sweep already fixes its position from the walls, and the extra trip takes time and could hit the ball.
- Moved Simi's push speed (depends on the ball-to-hole distance, up to 2 m/s) from the old `MiniGolf_main.c` to `FinalProject_main.c` and added a missing semicolon. Not committed yet.
- README: ownership table and `goToPoint` example updated for `FOUND_CHECK`.
- Looked into why the sweep drives past the ball even though the robot reacts to it when stationary. Two possible causes, neither tested yet:
  - The camera script skips blobs under 200 pixels. Estimated from the ball size and a standard lens, that hides the ball past about 0.6 m.
  - The code reacts to the ball only once per run (`ball_located`), so if it saw the ball before the sweep and was not reset, it drives past.
- Grace's all-zero camera readings from Dec 7: the camera was not connected.

**Test results / evidence:** Commits b505bef (found check), 7cf97d2 (rename), 1964ee3 (README). Compiled with the CCS compiler, no new warnings. Not run on the robot yet.

**Next:** ball test at 0.3, 0.6, 1.0 and 1.5 m (seen and row), then the same for the hole, which has not been detected yet; use the rows to calibrate `cam_row0` and `cam_k`, and measure `cam_offset`; try a smaller blob limit with Nick if the ball is only seen up close; make POSITION step through its moves (Simi), starting with a lower `max_speed`; decide who writes driving around the ball.

## 2026-12-03 — 8-lane sweep on the measured arena, motion code cleanup
**Who:** Lucas
**Where / staffed?:** ECEB / staffed (Neel and Dan saw)
**Done:**
- Ran the full 8-lane sweep with the measured arena size (yesterday's build, 60c7f2a) and watched it on the GUI map over Wi-Fi.
- Started the stationary ball test (robot in STOPPED, ball on the floor, camera plugged into the OpenMV IDE) to find why the sweep drives past the ball. The distance test (0.3, 0.6, 1.0, 1.5 m) is not done yet.
- Cleaned up the motion and camera code in `FinalProject_main.c`, with no change in behavior:
  - `snapToWall` folded into `fixFromWall`; `motionTick` and `resetPose` folded into `SWI_isr`.
  - `driveToWall`, `uTurn` and `rezeroFrontWall` folded into `sweepStep`, which is now one list of six steps (`sweep_phase` 0 to 5: lane, wait at wall, turn, shift a lane, turn, done). `uturn_phase` is gone.
  - No `? :` ternaries, one statement per line, shorter comments, and every function has a short description with Inputs and Outputs.
  - Removed the unused `driveUntil`, `wallfollow_on` and the leftover Lab 6 wall-follow variables.
- README: new "Tuning values" table (what to raise or lower for each gain), and the motion table updated for the six-step sweep. GUI status labels updated for the six sweep steps.
- Fixed two stale comments: `ball_col` / `ball_row` ranges now match the 320 x 240 image (rows 120-239), and `setupPoint` returns the hole-to-ball distance.

**Test results / evidence:** Commits b1be40f (cleanup), 3b199a2 (comments), b470250 (sweep fold). Photo of the GUI map from the 8-lane sweep.
- 8-lane sweep (60c7f2a): all 8 lanes straight, clean U-turns, lanes reach both end walls, and the map fills the measured arena with no jumps. A few odd steps near (0.3, 3.0) at the very end, where the robot runs out of room for another lane.
- Camera: in the OpenMV IDE the ball on the floor gets a box.
- Cleanup check on the PC: compiled with the CCS compiler (same 3 old warnings), and the old and new motion code gave identical results over 400,000 simulated ticks.
- Sweep on the robot with the cleaned-up code (b470250): works, it does the sweep.

**Next:** ball test at 0.3, 0.6, 1.0 and 1.5 m (seen and row) to find why the sweep misses it; new camera mount CAD angled more toward the floor, then calibrate `cam_row0`, `cam_k`, `cam_offset` and re-check the thresholds and `lane_width`; `runRobotPosition` runs for only one tick, so make it step through its moves (go to the setup point, turn, push); write `runRobotHome`; re-check the `y` jump from the Dec 2 push test with the robot in STOPPED.

## 2026-12-02 — First robot tests: U-turns, camera script, sensors, wheel radius, GUI over Wi-Fi, arena size
**Who:** Lucas
**Where / staffed?:** ECEB / staffed (Neel saw)
**Done:**
- `uTurn()`: both U-turns now turn toward the next lane and slide forward, so the camera stays at the front. Before, every U-turn pivoted left, so on odd lanes the robot slid over in reverse with the camera at the back (done that way to keep the end wall on the right sensor). Now right U-turns only re-zero from the front wall. `uTurn()` works out which way to turn from `lane` instead of a `left` parameter.
- Found why the RedBoard never saw the ball: the camera was still running Dan's starter script from Nov 25, whose `threshold1` is an orange-red range, not green. Put Nick's newest thresholds into `openmv/main.py` (green ball v2 as threshold1, pink hole v1 as threshold2, gain 15.48; they were only in `threshold_test.py`) and loaded it on the camera.
- Distance sensors: both read about 25 mm too long, so `sensor_bias_mm = 25` is taken off both. The right sensor points about 45° right of straight ahead, so its reading is multiplied by sin(45°) to get the sideways distance to the wall (`right_sensor_angle`). Measured offsets: front sensor 2 in ahead of the axle (`front_sensor_offset = 0.051`), right sensor 4 in right of center and in line with the axle (`right_sensor_offset = 0.1016`).
- GUI default robot IP changed to 192.168.1.60. Removed the old `MiniGolf_main.c` (still in git history).
- Start pose changed to `x_start = y_start = 0.20` m so lane 0 runs further from the right wall (it was driving too close).
- Fixed the robot "jumping south" on the GUI map: near the end of a lane the 45° right sensor sees the end wall ahead, and the right-wall re-zero used that as the side wall and reset `y` (up to 0.4 m). Now a right-sensor reading is skipped if it is more than `rw_gate` (0.15 m) from where odometry says the side wall is.
- Measured the arena: 125 in (3.175 m) along the lanes and 11 ft (3.353 m) across, not 12 ft square. The code now uses `ARENA_X` and `ARENA_Y` instead of one `ARENA_SIZE`, and the GUI map draws the same rectangle.
- `maxLane` from 5 to 8 so the sweep reaches the far corner and covers the whole arena.

**Test results / evidence:** Commits 4d2d96d (U-turn), 8008787 (camera, sensors, GUI IP), c309dde (start pose), 3b8b3d5 (re-zero fix, `maxLane` 7), 60c7f2a (arena size, `maxLane` 8). Videos of the U-turns before and after the fix; photos of the GUI maps.
- U-turns: before the fix, every other U-turn slid in reverse; after, both slide forward with the camera in front.
- Camera: in the OpenMV IDE the green ball held in front of the camera gets a box. On the RedBoard: `Ball: seen 1`, area 3000–3300, col about 190, row about 157. Ball taken away: `seen 0`. `Hole: seen` stayed 0 the whole time.
- Heading: turning the robot left (CCW) by hand makes yaw and bearing go up, as the code expects.
- Distance sensors (measured along each sensor's beam): 254 mm read as 280 mm, 356 mm read as 380 mm, same for both sensors.
- Wheel radius push test (battery off, USB on): pushed 32 in (0.813 m). `x` went 0.15 to 0.95 (0.80 m); wheel angles Left 13.478, Right 13.434 rad. That gives a 0.0604 m radius vs the 0.0595 m in the code (1.5%), so we kept 0.119/2. `y` went from 0.15 to 0.43 during the push even though bearing stayed about -0.03; not explained yet (robot was in SWEEP, so the wall re-zero may have changed it).
- Camera turn direction (wheels off the ground): the robot turns toward the ball, so `Kcam` stays 0.002.
- Sweep on the floor: stops 8–10 in from the end wall (`wall_stop_mm` = 250 mm), U-turns cleanly, lanes look good.
- Sweep with the ball on the floor: the robot drove past without stopping for it.
- GUI sweep, 5 lanes: the robot physically swept well, but the map showed the robot jumping south near the ends of lanes (e.g. lane 2 at y ≈ 1.0 snapped to ≈ 0.55), and lanes ended at x ≈ 2.8 on a 12 ft map.
- GUI sweep after the re-zero fix, 7 lanes: clean lanes with no jumps, ending at x ≈ 2.85 and reaching y ≈ 2.8, then stopped (status 40). One lane measured about 2.7 m on the floor, which matches 3.175 m − 0.30 m stop − 0.2 m start, so `x` was right and only the arena size was wrong.
- Not tested yet: the 8-lane sweep with the measured arena size (60c7f2a).

**Next:** run the 8-lane sweep with the arena-size build and check the last lane reaches the far corner; with the robot stopped on the floor, check ball detection at 0.3, 0.6, 1 and 1.5 m (seen and row) to find why the sweep misses it; new camera mount CAD angled more toward the floor, then calibrate `cam_row0`, `cam_k`, `cam_offset`, re-check the thresholds and `lane_width`; re-check the `y` jump from the push test with the robot in STOPPED; write HOME and make POSITION step through its moves.

## 2026-12-01 — Camera color thresholds
**Who:** Nick
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Nick to check)
**Done:**
- Color thresholds for the OpenMV script: green golf ball `(10, 80, -85, -40, 35, 60)` as threshold 1 and a general red `(30, 100, 15, 127, 15, 127)` as threshold 2 (hole).
- Raised `pixels_threshold` and `area_threshold` from 5/20 to 200 so small noise blobs are not sent.
- Added `threshold_test.py`, a script that prints the blob positions for both thresholds in the OpenMV IDE.
- Lucas moved the thresholds and the 200 filter into `openmv/main.py` (the script that goes on the camera) and restored Dan's starter script, which had merge conflict markers in it.

**Test results / evidence:** Commits 923cb79, 5f540ab, 97d76db. No detection results recorded.
**Next:** load `openmv/main.py` on the camera; tune the red (hole) threshold, which is still the OpenMV example value; check the ball threshold with the fixed gain (`gain_db=11.4801`) that `main.py` uses.

## 2026-12-01 — Stop button (Grace's "wait state")
**Who:** Grace
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Grace to check)
**Done:**
- In `cpu_timer0_isr()`, holding the second push button (`ReadPushButtons() == 0x2`) sets `curr_state = STOPPED`.
- The robot still starts in SWEEP, and nothing starts it again yet: the line that would set `curr_state = SWEEP` is commented out.
- CCS project settings changed (`.clangd`, `.settings`).

**Test results / evidence:** Commit 723e3ee. No robot tests recorded.
**Next:** decide on a start button so the car waits after it is set down.

## 2026-12-01 — goToPoint stops circling the goal
**Who:** Lucas
**Where / staffed?:** not recorded
**Done:**
- `goToPoint()`: within `goal_near` (0.12 m) of the goal it stops steering and drives straight in, and backs up if it has gone past the goal (from Dan's `xy_control`). Before, the direction to the goal swung a lot that close, so the robot circled it.

**Test results / evidence:** Commit c587fb3. No robot tests yet.
**Next:** tune `goal_near` and `goal_tol` on the robot.

## 2026-11-30 (late) — Merged Grace's sweep sub-states, fixed it to compile
**Who:** Lucas
**Where / staffed?:** not recorded
**Done:**
- Merged Grace's sweep into main.
- Fixed the compile error: `temp` was declared in two `case`s of the same `switch`. Both cases now share one `r` declared at the top of `runRobotSweep()`.
- When a ball or hole is spotted, the sweep now stops for that tick and goes straight to centering. Before, `sweepStep()` still ran on the same tick and overwrote the stop.
- `ball_located` and `hole_located` are now cleared when a new sweep starts, so a second sweep looks for both again.

**Test results / evidence:** Commits 7fd45f2 (merge), 38c1525. No robot tests yet.
**Next:** robot-test the sweep on its own; write the HOME state; make POSITION step through its moves over several ticks.

## 2026-11-30 (late) — Sweep sub-states using the motion functions
**Who:** Grace
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Grace to check)
**Done:**
- Rewrote `runRobotSweep()` in `FinalProject_main.c` on top of Lucas's motion functions, as sub-states (`sweep_mode`):
  - 0: `sweepReset()` and stop.
  - 1: `sweepStep()` drives the lawnmower sweep. If the ball or hole is seen but not yet located, it stops and goes to 2 or 3. When the sweep finishes it goes to 4. If the sweep is blocked it goes to `STOPPED`.
  - 2 / 3: `centerBlob()` turns until the ball (2) or hole (3) is centered, then `locateBall()` / `locateHole()` saves its (x, y). It goes back to sweeping, or to 4 if both are located.
  - 4: stop and go to HOME.
- Uses `ball_seen` / `hole_seen` from `readCamera()` instead of her old `checkCamera()`. Removed `checkCamera()` and the old drive/180° turn code (kept as comments).
- Committed straight to main as a new file because committing to her branch wasn't working.

**Test results / evidence:** Commits 766b189, f9a877f. Did not compile as pushed (fixed in 38c1525). No robot tests recorded.
**Next:** test the sweep on the robot.

## 2026-11-30 — Merged everyone's code, combined with Dan's starter, camera locate, GUI
**Who:** Lucas
**Where / staffed?:** ECEB, group meeting / staffed (Dan was there)
**Done:**
- Merged Grace's and Simi's branches into main and fixed what stopped the file from compiling: Grace's sweep `switch` (case labels, missing brace and semicolon, `turnRate` → `turn`, `void` return types), Simi's `setupPoint` (declared `float`, uses `ball_x`/`ball_y`, 9 in back-off), and the `vRef`/`Vref` mix in the wheel controller.
- Combined Dan's final-project starter with our code in `FinalProject_main.c`, which is now the file CCS builds (`MiniGolf_main.c` is kept for reference but excluded). From Dan: setup, IMU read and gyro calibration, encoders, wheel PI, button prints. From us: motion functions, wall re-zero, camera read, the SWEEP/HOME/POSITION/STOPPED states and the Python link.
- Heading is now the gyro yaw corrected by the wall re-zero (`bearing = yaw + bearing_offset`). Speed and position both use Dan's wheel radius; the old 11.4 rad/m constant is gone.
- Camera turn and locate: `centerBlob()` turns in place until the ball or hole is in the center column, `rowToDist()` turns the camera row into a floor distance, and `locateBall()`/`locateHole()` set the (x, y).
- Matched the camera values to Grace's OpenMV script (`openmv/main.py`, 320×240, rows 120–239): center column 160, turn gain and deadband rescaled.
- Added `minigolf_gui.py`: arena map (path, robot heading, ball, hole) and sending Vref, turn and the six tuning values over the ESP32 link.

**Test results / evidence:** Commits 45e7c10, 57240bd, 9006b0a, 585eac1, 9c350d1. CCS RAM build: 0 errors, 3 warnings. No robot tests yet.
**Next:** 1 m push test to check the wheel radius; measure `cam_row0`, `cam_k`, `cam_offset` and the sensor offsets on the robot; check the `Kcam` turn sign; fix the sweep's 180° check and its camera check (the sweep never sees the ball/hole flags); write the HOME state; make POSITION step through its moves over several ticks; try the GUI on the robot.

## 2026-11-30 — Sweep drive/turn steps, Dan's starter files, OpenMV script
**Who:** Grace
**Where / staffed?:** ECEB, group meeting / staffed (Dan was there) (entry written by Lucas from the git history; Grace to check)
**Done:**
- Rewrote `runRobotSweep()` as two steps: drive straight until the front wall is closer than `wallThreshold`, then turn until the bearing has changed 180°, switch turn direction and count the lane. The sweep ends when the ball and hole are both found or after `maxLanes` (6) lanes.
- Replaced the `numSensed`/`toBeFound` counters with `ballFound` and `holeFound` flags set in `checkCamera()`.
- Added Dan's final-project starter from the N drive to `workspace/MiniGolf` (`FinalProject_main.c`, `ME461Functions.c/.h`, `user_xy.c`, `xy.h`).
- Added `openmv/main.py`, the script that is on the camera: 320×240 image, bottom half only, two color thresholds, sends area, column and row for up to 3 blobs per color.

**Test results / evidence:** Commits f89af89, 62c16df, 6351fc9.
**Next:** tune the turn speed and `wallThreshold` on the robot; fix the 180° check (the starting bearing is reset every tick).

## 2026-11-29 — Position state and push
**Who:** Simi
**Where / staffed?:** home over break / outside staffed hours (entry written by Lucas from the git history; Simi to check)
**Done:**
- Wrote `runRobotPosition()`: find the setup point behind the ball, `goToPoint()` there, `turnTo()` the hole, drive at the ball to push it, then stop.
- Added a `STOPPED` state for when the push is done.
- Added `driveUntil(heading, speed, stop)`: drives a heading until the wheels have gone a set distance.
- Changed `setupPoint()` to use the global ball and hole positions, back off 9 in behind the ball, and return the hole-to-ball distance (for choosing the push speed later).

**Test results / evidence:** Commit 2a7b747 (branch `simi`, merged Nov 30). No robot tests recorded.
**Next:** make the position state wait for each move to finish before starting the next; set the push speed from the hole-to-ball distance.

## 2026-11-24/25 — Motion code pushed, OpenMV link, camera read
**Who:** Lucas
**Where / staffed?:** home over break / outside staffed hours
**Done:**
- Pushed the motion functions to main (`driveHeading`, `turnTo`, `driveToWall`, `goToPoint`, `uTurn`, `sweepStep`, `setupPoint`) with wall re-zero from the front and right sensors.
- Added `sweepReset()`, which sets the first lane to the robot's current y. Call it once before the first `sweepStep()`, or the robot steers toward y = 0.
- OpenMV camera link on SerialB (`F28379dSerial.c`). `readCamera()` runs every tick and saves the newest ball and hole blobs (row, column) and whether each is seen. A blob needs 3 packets in a row before it counts as seen, and 200 ms with no packet counts as camera unplugged.
- GUI slots printPY3-8 now set drive_speed, Kh, turn_max, KPturn, goal_tol and wall_stop_mm live over Wi-Fi (0 = keep the current value).
- Cleaned up stale comments, renamed the right-wall re-zero variables to be clearer, and added a motion-function table to the README.

**Test results / evidence:** Commits 7bc2349 and 972cd82. No robot tests yet.
**Next:** camera turn-to-center and ball/hole (x, y) from the camera row; measure the camera constants on the robot; GUI map; calibrate Rwh and Wr and the sensor offsets; robot-test driveToWall → uTurn → sweepStep; Grace hooks sweepStep() into the SWEEP state.

## 2026-11-21 — Sweep driving code
**Who:** Grace
**Where / staffed?:** home over break / outside staffed hours (entry written by Lucas from the git history; Grace to check)
**Done:**
- First driving code in `runRobotSweep()`: drive forward at 0.25 m/s, and at a front wall (`distfront < wallThreshold`, 400 mm) turn left or right, alternating each lane and counting lanes with `laneNum`.
- Moved the camera check into its own `checkCamera()` function.
- Renumbered the states to 10/20/30 so a sub-step can be added to the number.

**Test results / evidence:** Commit 82f0841 (branch `grace`, merged Nov 30). No robot tests recorded.
**Next:** find the speed and turn values for a 180° turn by trial and error in lab.

## 2026-11-17 — Motion primitives, wall re-zero
**Who:** Lucas
**Done:**
- `MiniGolf_main.c`: non-blocking motion functions the states call once per 4 ms tick: `driveHeading` (P on bearing error into `turn`), `driveToWall` (stops at `distfront`), `uTurn` (U-turn + lane shift), `goToPoint`, `turnTo`, `setupPoint` (point behind ball on hole→ball line), `sweepStep` (full lawnmower sweep, resumable).
- Wall re-zero: x from `distfront` at each end wall; x/y and bearing from the slope of `distright` along the first wall and during every U-turn shift (U-turns keep the end wall on the right side).
- Each tick Vref/turn start at the values Python sent (0 if none), and a state/motion function overwrites them when it runs; Lab 6 wall following off by default (it overwrote the states' Vref/turn).
- Python link: RedBoard sends x, y, bearing, ball x/y, hole x/y, status (Lab 6 receive of Vref/turn unchanged).

**Next:** calibrate Rwh (per wheel) and Wr; measure sensor offsets and start pose (`front_sensor_offset`, `right_sensor_offset`, `x_start`/`y_start`); robot tests of driveToWall → uTurn → sweepStep; consider gyro heading; Grace/Simi call `sweepStep()` from SWEEP.

## 2026-11-17 — Camera data receive
**Who:** Grace
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Grace to check)
**Done:**
- Receives the OpenMV blobs on the RedBoard: for each color, area, x and y of up to 3 blobs (color 1 = ball, color 2 = hole), copied out of the serial buffers when a new packet arrives.
- Changes in `F28379dSerial.c` for the camera serial port.

**Test results / evidence:** Commit 352d93e.
**Next:** use the blob data in the sweep to stop and locate the ball and hole.

## 2026-11-15 — Lab 6 code moved in, sweep plan
**Who:** Simi, Grace
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Simi and Grace to check)
**Done:**
- Simi: moved our Lab 6 code into `MiniGolf_main.c` as the base: encoders, wheel PI speed control, steering, pose (x, y, bearing), Python link and right-wall following with the CAN distance sensors.
- Grace: wrote the sweep plan in comments in `runRobotSweep()`, added the ball/hole sensed flags and position variables, and the SWEEP → HOME change once both are sensed. Labeled the timers and turned off the debug prints.

**Test results / evidence:** Commits 020b4f1 (Simi), 356218a (Grace).
**Next:** sweep driving code; receive the camera data.

## 2026-11-12 — State machine skeleton
**Who:** Grace
**Where / staffed?:** not recorded (entry written by Lucas from the git history; Grace to check)
**Done:** Added the `RobotState` type (SWEEP, HOME, POSITION), `curr_state`, and empty `runRobotSweep()`, `runRobotHome()` and `runRobotPosition()` functions to `MiniGolf_main.c`.
**Test results / evidence:** Commit dbe2e47.
**Next:** fill in the sweep.

## 2026-11-11 — Pitch
**Who:** Simi, Grace, Lucas, Nick
**Done:** Presented project pitch; repo created.
**Next:** Camera mount + color detection, state machine skeleton, sweep path (Nov 11–15).
