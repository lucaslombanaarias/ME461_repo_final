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
| Vision | Nick | OpenMV color thresholding; ball + hole (x, y) |
| State machine | Grace, Simi | Sweep → detect → approach → align → push |
| Path planning + GUI | Lucas | Lawnmower sweep, odometry, setup point behind ball, Python GUI map, ESP32 link |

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

Individual effort is a big part of the grade. When you work outside staffed hours, add a dated entry to [`progress_log.md`](progress_log.md) and email the TAs and Dan a short summary of it.
