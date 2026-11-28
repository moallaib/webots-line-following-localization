"""Line-following controller with LiDAR mapping."""

from controller import Robot
import numpy as np

robot = Robot()
timestep = int(robot.getBasicTimeStep())

MAX_SPEED = 6.28
MAP_MIN_X = -0.3
MAP_MAX_X = 0.3
MAP_MIN_Y = -0.3
MAP_MAX_Y = 0.3

left_motor = robot.getDevice('left wheel motor')
right_motor = robot.getDevice('right wheel motor')
left_motor.setPosition(float('inf'))
right_motor.setPosition(float('inf'))
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

display = robot.getDevice('display')
display_width = display.getWidth()
display_height = display.getHeight()

gps = robot.getDevice('gps')
gps.enable(timestep)

compass = robot.getDevice('compass')
compass.enable(timestep)

lidar = robot.getDevice('LDS-01')
lidar.enable(timestep)
lidar.enablePointCloud()

gs = []
for name in ('gs0', 'gs1', 'gs2'):
    sensor = robot.getDevice(name)
    sensor.enable(timestep)
    gs.append(sensor)


def world2map(xw, yw):
    if not (MAP_MIN_X <= xw <= MAP_MAX_X and MAP_MIN_Y <= yw <= MAP_MAX_Y):
        return None

    px = int((xw - MAP_MIN_X) / (MAP_MAX_X - MAP_MIN_X) * display_width)
    py = int((MAP_MAX_Y - yw) / (MAP_MAX_Y - MAP_MIN_Y) * display_height)
    return min(px, display_width - 1), min(py, display_height - 1)


angles = np.linspace(np.pi, -np.pi, lidar.getHorizontalResolution())
min_range = lidar.getMinRange()
max_range = lidar.getMaxRange()

while robot.step(timestep) != -1:
    g = [sensor.getValue() for sensor in gs]
    if g[0] > 500 and g[1] < 350 and g[2] > 500:
        wheel_speed_left, wheel_speed_right = MAX_SPEED, MAX_SPEED
    elif g[2] < 550:
        wheel_speed_left, wheel_speed_right = 0.25 * MAX_SPEED, -0.109 * MAX_SPEED
    elif g[0] < 550:
        wheel_speed_left, wheel_speed_right = -0.109 * MAX_SPEED, 0.25 * MAX_SPEED
    else:
        wheel_speed_left, wheel_speed_right = 0, 0

    xw = gps.getValues()[0]
    yw = gps.getValues()[1]
    theta = np.arctan2(compass.getValues()[0], compass.getValues()[1])

    ranges = np.asarray(lidar.getRangeImage())
    valid = np.isfinite(ranges) & (ranges >= min_range) & (ranges <= max_range)
    ranges = ranges[valid]
    scan_angles = angles[valid]

    cos_theta = np.cos(theta)
    sin_theta = np.sin(theta)
    local_x = ranges * np.cos(scan_angles)
    local_y = ranges * np.sin(scan_angles)
    world_x = xw + cos_theta * local_x - sin_theta * local_y
    world_y = yw + sin_theta * local_x + cos_theta * local_y

    display.setColor(0xFFFFFF)
    for point_x, point_y in zip(world_x, world_y):
        pixel = world2map(point_x, point_y)
        if pixel is not None:
            display.drawPixel(*pixel)

    robot_pixel = world2map(xw, yw)
    if robot_pixel is not None:
        display.setColor(0xFF0000)
        display.drawPixel(*robot_pixel)

    left_motor.setVelocity(wheel_speed_left)
    right_motor.setVelocity(wheel_speed_right)
