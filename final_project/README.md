# Mini Golf Robot: Team Lilliputtians

ME 461 Final Project, Fall 2026 (UIUC)

**Team:** Simi Kama · Grace Carsello · Lucas Lombana Arias · Nick Karamanian

Our robot car finds a green golf ball and a pink "hole" on the floor of a walled arena, lines up behind the ball, and pushes it into the hole on its own. It sweeps the arena in lanes and uses an OpenMV camera to find both. A Python GUI shows the robot, ball and hole on a live map over Wi-Fi.

<a href="https://www.youtube.com/watch?v=VWn4gn_4Bn4"><img src="docs/visuals/robot_photo.jpg" alt="The robot in the arena with the green ball and the pink hole" width="450"></a>

## Results

**[Watch a full run on YouTube](https://www.youtube.com/watch?v=VWn4gn_4Bn4)** (22 s)

| Goal | Type | Result |
|------|------|--------|
| Sweep the arena and find the ball and hole by color | Core | Works |
| Line up behind the ball, facing the hole | Core | Works |
| Push the ball into the hole with a passive mechanism | Core | Works |
| 3D hole: find the open side and push the ball in through it | Stretch | Not done |

## How it works

<img src="docs/visuals/system_design.png" alt="System design: sensors, RedBoard, motors, ESP32 and laptop" width="650">

Every 4 ms the RedBoard updates the robot's position from the encoders and gyro, reads the camera, runs the current state, and controls the wheel speeds.

| State | What the robot does |
|-------|---------------------|
| `SWEEP` (1) | Drives back and forth in lanes 0.20 m apart. When it sees the ball or hole, it stops, turns until it is centered in the image, and saves its position. If the ball is in the current lane, it drives around it and keeps sweeping. |
| `POSITION` (2) | Once both are found: drives to a spot 0.4 m behind the ball, turns to face the hole, then drives straight for 0.5 m to push the ball. |
| `STOPPED` (3) | Motors hold at zero. The robot ends here after the push, or if the sweep doesn't find both. |

<img src="docs/visuals/state_machine.png" alt="State machine: SWEEP, POSITION and STOPPED, with the steps inside each" width="650">

- **Ball and hole position:** the camera sends each blob's area and center. A curve fit to our measurements turns the area into a distance, and the robot's position and heading turn that into an (x, y) in the arena.
- **Push speed:** depends on the ball-to-hole distance, up to 1 m/s at 1.5 m or more.

## Running it

1. **Camera:** load `openmv/main_1207.py` onto the OpenMV camera as `main.py`.
2. **RedBoard:** in CCS, open the workspace `C:\lucas16\ME461_repo_final\workspace`, then build and load `MiniGolf`.
3. **Place the robot:** the code assumes it starts 0.20 m from both walls of the start corner, facing along the first lane.
4. **Turn it on and keep it still.** It calibrates the gyro for about 4 s (blue LED blinking), then starts sweeping about 4 s later.
5. **GUI (optional):** double-click `python_gui/start_robot.bat`. It connects to the robot and opens the map. It needs Python with `matplotlib`, and the robot's IP is set at the top of the file.

To stop the robot, press the push button on GPIO5. Reset the board to run again.

## Setup on a new PC

The CCS project has `C:/lucas16/ME461_repo_final/...` paths built in, so the repo must be in `C:\lucas16`:

```
cd C:\lucas16
git clone https://github.com/lucaslombanaarias/ME461_repo_final.git
```

If `MiniGolf` doesn't show up in the CCS workspace, use File → Import Projects, browse to `workspace\MiniGolf`, and leave "copy into workspace" unchecked.

## Code

The robot code is in `workspace/MiniGolf/FinalProject_main.c`. The states call these functions once per 4 ms tick. They never wait inside; most return `MOTION_RUNNING`, `MOTION_DONE` or `MOTION_BLOCKED`.

| Function | What it does |
|----------|--------------|
| `sweepStep()` | Runs the lane sweep, one step per tick |
| `driveHeading(heading, speed)` | Drives while holding a heading |
| `turnTo(heading)` | Turns in place to a heading |
| `goToPoint(x, y, speed)` | Drives to a point, steering around the ball when `avoid_on` is 1 |
| `setupPoint()` | Works out where to stand behind the ball and which way to face |
| `readCamera()` | Reads the newest ball and hole blobs and decides if each one is seen |
| `centerBlob(col, seen)` | Turns until the ball or hole is centered in the image |
| `locateBall()`, `locateHole()` | Save the ball or hole position in the arena |

### Main tuning values

Values marked GUI can be changed while the robot is running.

| Value | Setting | What it is |
|-------|---------|------------|
| `drive_speed` (GUI) | 0.25 m/s | Sweep speed |
| `Kh` (GUI) | 0.6 | How hard it steers toward a heading |
| `turn_max` (GUI) | 0.25 m/s | Largest turn command |
| `KPturn` (GUI) | 3.0 | Turn gain in the wheel speed control |
| `goal_tol` (GUI) | 0.01 m | How close counts as arrived |
| `wall_stop_mm` (GUI) | 250 mm | How far from the wall a lane ends |
| `lane_width` | 0.20 m | Distance between lanes |
| `maxLane` | 8 | Lanes before the sweep gives up |
| `cam_center_col` | 200 | Image column that is straight ahead of the robot |
| `push_dist` | 0.5 m | How far it drives during the push |
| `max_speed` | 1.0 m/s | Fastest push |

## Known limits

- The camera only sees the ball from about 0.18 to 0.45 m in front of the robot, so the lanes have to be close together.
- The sweep stops after 8 lanes, which covers about half of the 3.18 × 3.35 m arena.
- Position comes from the encoders and gyro, so small errors build up during the sweep.
- The robot only drives around the ball in the lane where it found it. Later lanes don't check for it.

## Who did what

| Area | Owner |
|------|-------|
| Camera color thresholds, ball and hole distance curves | Nick |
| State machine, sweep logic | Grace |
| Motion functions, sweep driving (lanes, U-turns, and wall corrections), driving around the ball, setup point, reading the camera, locating the ball and hole, push tuning, Python GUI, merging the code, sensor and arena measurements | Lucas |
| Push | Simi |

Dated work records are in [`progress_log.md`](progress_log.md).

## Repo layout

| Path | What |
|------|------|
| `workspace/MiniGolf/` | CCS project with the robot code |
| `final_project/openmv/` | Camera scripts |
| `final_project/python_gui/` | GUI and connection scripts |
| `final_project/cad/` | CAD files for the 3D-printed parts |
| `final_project/docs/` | Assignment and pitch |
| Everything else | ME 461 course files |

Built on the ME 461 course code from [COECSL/ME461Fall26](https://github.com/COECSL/ME461Fall26), including Dan Block's final project starter.
