# Progress Log — Team Lilliputtians

Dated record of work, for the TAs and Dan. Newest at the top. Copy the template for each session.

<!--
## YYYY-MM-DD — short title
**Who:** 
**Where / staffed?:** lab, OH / outside staffed hours
**Done:** 
**Test results / evidence:** (numbers, photos, video links, commit hashes)
**Next:** 
**Emailed TAs + Dan:** yes / no / n/a (staffed)
-->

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
**Emailed TAs + Dan:** no

## 2026-11-17 — Motion primitives, wall re-zero
**Who:** Lucas
**Done:**
- `MiniGolf_main.c`: non-blocking motion functions the states call once per 4 ms tick: `driveHeading` (P on bearing error into `turn`), `driveToWall` (stops at `distfront`), `uTurn` (U-turn + lane shift), `goToPoint`, `turnTo`, `setupPoint` (point behind ball on hole→ball line), `sweepStep` (full lawnmower sweep, resumable).
- Wall re-zero: x from `distfront` at each end wall; x/y and bearing from the slope of `distright` along the first wall and during every U-turn shift (U-turns keep the end wall on the right side).
- Each tick Vref/turn start at the values Python sent (0 if none), and a state/motion function overwrites them when it runs; Lab 6 wall following off by default (it overwrote the states' Vref/turn).
- Python link: RedBoard sends x, y, bearing, ball x/y, hole x/y, status (Lab 6 receive of Vref/turn unchanged).

**Next:** calibrate Rwh (per wheel) and Wr; measure sensor offsets and start pose (`front_sensor_offset`, `right_sensor_offset`, `x_start`/`y_start`); robot tests of driveToWall → uTurn → sweepStep; consider gyro heading; Grace/Simi call `sweepStep()` from SWEEP.

## 2026-11-11 — Pitch
**Who:** Simi, Grace, Lucas, Nick
**Done:** Presented project pitch; repo created.
**Next:** Camera mount + color detection, state machine skeleton, sweep path (Nov 11–15).
