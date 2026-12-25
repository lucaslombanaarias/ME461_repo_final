# Python GUI

Written by Lucas.

`minigolf_gui.py` runs on a laptop and connects to the robot over Wi-Fi. It draws a live map of the arena with the robot's path and heading, the ball and the hole. It can also send the robot a speed and a turn command, along with six extra values used for tuning.

## Running it

Double-click `start_robot.bat`. It checks that the robot answers, starts the Wi-Fi link on the robot, and opens the map. The robot's IP address is set at the top of that file. To do the same from a terminal, run `python robot_connect.py [ROBOT_IP]`, or run `python minigolf_gui.py [ESP32_IP]` if the link is already up.

Press Stop before closing the window. The robot keeps the last speed and turn it received, even if the GUI closes or the Wi-Fi drops, and Stop sends zeros.

## How it talks to the robot

The GUI and the robot trade eight numbers in each direction. Their order is listed at the top of `minigolf_gui.py`, and it has to match the Python block in `SWI_isr` in `workspace/MiniGolf/FinalProject_main.c`.

The GUI started from `full_client.py`, the Python program the course provides in Lab 6.
