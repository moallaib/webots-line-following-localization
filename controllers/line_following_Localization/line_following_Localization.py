"""line_following_Localization controller."""

# You may need to import some classes of the controller module. Ex:
#  from controller import Robot, Motor, DistanceSensor
from controller import Robot
import json
import math
from pathlib import Path
from differential_drive_odometry import (
    DifferentialDriveOdometry,
    gps_to_robot_pose,
)
from line_follower import LineFollower, LineFollowerConfig
from lidar_mapping import beam_angles, lidar_scan_to_world, world_to_map
from webots_devices import count_device_instances, require_device

# Create the Robot instance
robot = Robot()

# Time step of the simulation
timestep = int(robot.getBasicTimeStep())
if timestep <= 0:
    raise RuntimeError("Webots returned an invalid basic time step")

# Load project configuration while keeping the controller entry point unchanged.
PROJECT_ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = PROJECT_ROOT / "config" / "controller.json"
with CONFIG_PATH.open("r", encoding="utf-8") as config_file:
    PROJECT_CONFIG = json.load(config_file)

LINE_CONFIG = PROJECT_CONFIG["line_follower"]
ROBOT_CONFIG = PROJECT_CONFIG["robot"]
MAP_CONFIG = PROJECT_CONFIG["map"]
MAX_SPEED = float(LINE_CONFIG["max_speed"])
WHEEL_RADIUS = float(ROBOT_CONFIG["wheel_radius"])
TRACK_WIDTH = float(ROBOT_CONFIG["track_width"])
GPS_OFFSET_X = float(ROBOT_CONFIG["gps_offset_x"])
GPS_OFFSET_Y = float(ROBOT_CONFIG["gps_offset_y"])
MAP_MIN_X = float(MAP_CONFIG["min_x"])
MAP_MAX_X = float(MAP_CONFIG["max_x"])
MAP_MIN_Y = float(MAP_CONFIG["min_y"])
MAP_MAX_Y = float(MAP_CONFIG["max_y"])

# Initialize motors
left_motor = require_device(robot, 'left wheel motor')
right_motor = require_device(robot, 'right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
display = require_device(robot, 'display')

left_encoder = require_device(robot, 'left wheel sensor')
right_encoder = require_device(robot, 'right wheel sensor')
left_encoder.enable(timestep)
right_encoder.enable(timestep)

gps = require_device(robot, 'gps')
gps.enable(timestep)

compass = require_device(robot, 'compass')
compass.enable(timestep)

lidar = require_device(robot, 'LDS-01')
lidar.enable(timestep)
if count_device_instances(robot, 'LDS-01') > 1:
    print(
        "Warning: multiple Webots devices are named 'LDS-01'; "
        "the Python controller registry uses the last matching device"
    )

gs = [
    require_device(robot, name)
    for name in ('gs0', 'gs1', 'gs2')
]
for sensor in gs:
    sensor.enable(timestep)

line_follower = LineFollower(
    LineFollowerConfig(**LINE_CONFIG),
    timestep_seconds=timestep / 1000.0,
)

odometry = DifferentialDriveOdometry(WHEEL_RADIUS, TRACK_WIDTH)
report_interval_steps = max(1, int(round(1.0 / (timestep / 1000.0))))
step_count = 0

display_width = display.getWidth()
display_height = display.getHeight()
if display_width <= 0 or display_height <= 0:
    raise RuntimeError("Webots returned invalid display dimensions")

angles = beam_angles(lidar.getHorizontalResolution(), lidar.getFov())
min_range = lidar.getMinRange()
max_range = lidar.getMaxRange()
if (
    not math.isfinite(min_range)
    or not math.isfinite(max_range)
    or min_range < 0.0
    or max_range < min_range
):
    raise RuntimeError("Webots returned invalid LiDAR range limits")

while robot.step(timestep) != -1:
 

    # Read ground sensor values
    g = [gs[i].getValue() for i in range(3)]
    wheel_speed_left, wheel_speed_right = line_follower.update(g)

    gps_values = gps.getValues()
    xw, yw = gps_values[0], gps_values[1]
    compass_values = compass.getValues()
    theta = math.atan2(compass_values[0], compass_values[1])
    left_position = left_encoder.getValue()
    right_position = right_encoder.getValue()
    gps_reference = gps_to_robot_pose(
        xw, yw, theta, GPS_OFFSET_X, GPS_OFFSET_Y
    )
    if not odometry.initialized:
        odometry.initialize(left_position, right_position, gps_reference)
    else:
        odometry.update(left_position, right_position)

    position_error = math.hypot(
        odometry.pose.x - gps_reference.x,
        odometry.pose.y - gps_reference.y,
    )
    heading_error = math.atan2(
        math.sin(odometry.pose.heading - gps_reference.heading),
        math.cos(odometry.pose.heading - gps_reference.heading),
    )
    step_count += 1
    if step_count % report_interval_steps == 0:
        print(
            "Odometry reference error: "
            f"position={position_error:.4f} m, "
            f"heading={heading_error:.4f} rad"
        )
    
    # GPS and LiDAR share the same horizontal turret-slot origin in this world.
    points = lidar_scan_to_world(
        lidar.getRangeImage(),
        angles,
        xw,
        yw,
        theta,
        min_range,
        max_range,
    )
    display.setColor(0xFFFFFF)  # Set ink color to white
    for point_x, point_y in points:
        pixel = world_to_map(
            point_x,
            point_y,
            display_width,
            display_height,
            MAP_MIN_X,
            MAP_MAX_X,
            MAP_MIN_Y,
            MAP_MAX_Y,
        )
        if pixel is not None:
            display.drawPixel(*pixel)

    robot_pixel = world_to_map(
        xw,
        yw,
        display_width,
        display_height,
        MAP_MIN_X,
        MAP_MAX_X,
        MAP_MIN_Y,
        MAP_MAX_Y,
    )
    if robot_pixel is not None:
        display.setColor(0xFF0000)
        display.drawPixel(*robot_pixel)

    left_motor.setVelocity(wheel_speed_left)
    right_motor.setVelocity(wheel_speed_right)

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
