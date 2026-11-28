"""Encoder-based differential-drive odometry for the e-puck."""

from dataclasses import dataclass
import math
from typing import Optional


@dataclass(frozen=True)
class OdometryPose:
    x: float
    y: float
    heading: float


def gps_to_robot_pose(
    gps_x: float,
    gps_y: float,
    heading: float,
    sensor_offset_x: float,
    sensor_offset_y: float,
) -> OdometryPose:
    """Convert a sensor position into the robot-center pose."""
    values = (gps_x, gps_y, heading, sensor_offset_x, sensor_offset_y)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("GPS pose and sensor offsets must be finite")

    cos_heading = math.cos(heading)
    sin_heading = math.sin(heading)
    offset_world_x = cos_heading * sensor_offset_x - sin_heading * sensor_offset_y
    offset_world_y = sin_heading * sensor_offset_x + cos_heading * sensor_offset_y
    return OdometryPose(
        x=gps_x - offset_world_x,
        y=gps_y - offset_world_y,
        heading=_normalize_angle(heading),
    )


class DifferentialDriveOdometry:
    """Integrate absolute wheel-encoder angles into a planar robot pose."""

    def __init__(self, wheel_radius: float, track_width: float) -> None:
        if not math.isfinite(wheel_radius) or wheel_radius <= 0.0:
            raise ValueError("wheel_radius must be finite and positive")
        if not math.isfinite(track_width) or track_width <= 0.0:
            raise ValueError("track_width must be finite and positive")

        self._wheel_radius = wheel_radius
        self._track_width = track_width
        self._previous_left_position: Optional[float] = None
        self._previous_right_position: Optional[float] = None
        self._pose: Optional[OdometryPose] = None

    @property
    def initialized(self) -> bool:
        return self._pose is not None

    @property
    def pose(self) -> OdometryPose:
        if self._pose is None:
            raise RuntimeError("odometry must be initialized before reading its pose")
        return self._pose

    def initialize(
        self,
        left_position: float,
        right_position: float,
        initial_pose: OdometryPose,
    ) -> None:
        self._validate_encoder_positions(left_position, right_position)
        if not all(
            math.isfinite(value)
            for value in (initial_pose.x, initial_pose.y, initial_pose.heading)
        ):
            raise ValueError("initial pose values must be finite")

        self._previous_left_position = left_position
        self._previous_right_position = right_position
        self._pose = OdometryPose(
            initial_pose.x,
            initial_pose.y,
            _normalize_angle(initial_pose.heading),
        )

    def update(self, left_position: float, right_position: float) -> OdometryPose:
        pose = self._pose
        previous_left_position = self._previous_left_position
        previous_right_position = self._previous_right_position
        if (
            pose is None
            or previous_left_position is None
            or previous_right_position is None
        ):
            raise RuntimeError("initialize odometry before updating it")
        self._validate_encoder_positions(left_position, right_position)

        delta_left = (
            left_position - previous_left_position
        ) * self._wheel_radius
        delta_right = (
            right_position - previous_right_position
        ) * self._wheel_radius
        self._previous_left_position = left_position
        self._previous_right_position = right_position

        distance = (delta_left + delta_right) / 2.0
        delta_heading = (delta_right - delta_left) / self._track_width
        heading = pose.heading

        if abs(delta_heading) < 1e-12:
            delta_x = distance * math.cos(heading)
            delta_y = distance * math.sin(heading)
        else:
            turn_radius = distance / delta_heading
            next_heading = heading + delta_heading
            delta_x = turn_radius * (
                math.sin(next_heading) - math.sin(heading)
            )
            delta_y = turn_radius * (
                math.cos(heading) - math.cos(next_heading)
            )

        self._pose = OdometryPose(
            pose.x + delta_x,
            pose.y + delta_y,
            _normalize_angle(heading + delta_heading),
        )
        return self._pose

    @staticmethod
    def _validate_encoder_positions(left_position: float, right_position: float) -> None:
        if not all(math.isfinite(value) for value in (left_position, right_position)):
            raise ValueError("wheel encoder positions must be finite")


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))
