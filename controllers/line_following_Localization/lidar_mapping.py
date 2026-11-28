"""Planar LiDAR scan projection and display-coordinate helpers."""

import math
from typing import List, Optional, Sequence, Tuple


Point2D = Tuple[float, float]
Pixel = Tuple[int, int]


def beam_angles(horizontal_resolution: int, field_of_view: float) -> Tuple[float, ...]:
    """Return fixed-LiDAR beam angles in Webots range-image order."""
    if horizontal_resolution < 2:
        raise ValueError("horizontal_resolution must be at least two")
    if not math.isfinite(field_of_view) or field_of_view <= 0.0:
        raise ValueError("field_of_view must be finite and positive")

    angle_step = field_of_view / (horizontal_resolution - 1)
    return tuple(
        field_of_view / 2.0 - index * angle_step
        for index in range(horizontal_resolution)
    )


def lidar_scan_to_world(
    ranges: Sequence[float],
    angles: Sequence[float],
    sensor_x: float,
    sensor_y: float,
    heading: float,
    min_range: float,
    max_range: float,
) -> List[Point2D]:
    """Project valid planar ranges from the LiDAR frame into world X/Y."""
    if len(ranges) != len(angles):
        raise ValueError("ranges and angles must have the same length")
    if not all(
        math.isfinite(value)
        for value in (sensor_x, sensor_y, heading, min_range, max_range)
    ):
        raise ValueError("sensor pose and range limits must be finite")
    if min_range < 0.0 or max_range < min_range:
        raise ValueError("range limits must satisfy 0 <= min_range <= max_range")

    cos_heading = math.cos(heading)
    sin_heading = math.sin(heading)
    points = []
    for distance, angle in zip(ranges, angles):
        if not math.isfinite(distance) or not min_range <= distance <= max_range:
            continue
        if not math.isfinite(angle):
            raise ValueError("beam angles must be finite")

        local_x = distance * math.cos(angle)
        local_y = distance * math.sin(angle)
        points.append(
            (
                sensor_x + cos_heading * local_x - sin_heading * local_y,
                sensor_y + sin_heading * local_x + cos_heading * local_y,
            )
        )
    return points


def world_to_map(
    x: float,
    y: float,
    width: int,
    height: int,
    min_x: float,
    max_x: float,
    min_y: float,
    max_y: float,
) -> Optional[Pixel]:
    """Map a world point into a top-left-origin display, or return None."""
    bounds = (min_x, max_x, min_y, max_y)
    if not all(math.isfinite(value) for value in bounds):
        raise ValueError("map bounds must be finite")
    if min_x >= max_x or min_y >= max_y:
        raise ValueError("map bounds must have positive width and height")
    if width <= 0 or height <= 0:
        raise ValueError("display dimensions must be positive")
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("world coordinates must be finite")
    if not min_x <= x <= max_x or not min_y <= y <= max_y:
        return None

    pixel_x = int((x - min_x) / (max_x - min_x) * (width - 1))
    pixel_y = int((max_y - y) / (max_y - min_y) * (height - 1))
    return pixel_x, pixel_y
