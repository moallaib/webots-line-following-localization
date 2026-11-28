# Line Following with Localization (Webots + Python)

This project uses an e-puck robot in Webots to follow a line with its ground
sensors and visualize LiDAR returns on the robot's display.

## Requirements

- Webots (tested with R2023b)
- Python 3.8+
- NumPy (`pip install numpy`)

## Controller setup

Configure the robot in your Webots world with the following devices:

- Motors: `left wheel motor`, `right wheel motor`
- Ground sensors: `gs0`, `gs1`, `gs2`
- Sensors: `gps`, `compass`, `LDS-01`
- Display: `display`

Run `line_following_Localization.py` as the robot's Python controller. The
controller follows the line using the three ground sensors and overlays valid
LiDAR returns on the display. The displayed map covers world X/Y coordinates
from -0.3 m to 0.3 m and scales to the display's actual dimensions. Returns
that are infinite, outside the LiDAR's supported range, or outside the map
bounds are not drawn.
