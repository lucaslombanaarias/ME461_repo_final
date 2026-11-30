# Python GUI — Lucas

Map display and Lab 6 Vref/turn sending over the ESP32 link. Starting point: `full_client.py` from `LAB6starter` (copied into `workspace/MiniGolf/python` on import).

`minigolf_gui.py`: arena map (path, robot heading, ball, hole) and sending the Lab 6 values (Vref, turn, printPY3-8). Run `python minigolf_gui.py [ESP32_IP]`. The RedBoard keeps the last Vref/turn it received (also if the GUI closes or Wi-Fi drops), so press Stop to send zeros before closing. The 8-float order each way is in the file's docstring and must match the Python block in `SWI_isr` (`workspace/MiniGolf/FinalProject_main.c`).
