# OpenMV camera

Written by Nick.

These are the scripts for the OpenMV camera on the robot. The camera picks out the ball and the hole by color. For each one it sends the size of the colored area and where its center is in the image to the RedBoard over a serial wire.

| File | What it is |
|------|------------|
| `main_1207.py` | The script that runs on the camera. Load it onto the camera as `main.py`. |
| `threshold_test.py` | Used to find the color settings for the ball and the hole. |
| `line_of_best_fit_code.py` | Fits a curve to our measurements so the size of the colored area can be turned into a distance. |
