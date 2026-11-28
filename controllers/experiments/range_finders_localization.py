"""Legacy experimental range-finder localization controller."""

import math

from controller import Robot


robot = Robot()
timestep = int(robot.getBasicTimeStep())

MAX_SPEED = 6.28
left_motor = robot.getDevice("left wheel motor")
right_motor = robot.getDevice("right wheel motor")
left_motor.setPosition(math.inf)
right_motor.setPosition(math.inf)
left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)

lidar = robot.getDevice("LDS-01")
lidar.enable(timestep)

while robot.step(timestep) != -1:
    range_image = lidar.getRangeImage()
    valid_count = sum(
        1
        for distance in range_image
        if math.isfinite(distance)
        and lidar.getMinRange() <= distance <= lidar.getMaxRange()
    )
    if valid_count == 0:
        left_motor.setVelocity(0.0)
        right_motor.setVelocity(0.0)

left_motor.setVelocity(0.0)
right_motor.setVelocity(0.0)
