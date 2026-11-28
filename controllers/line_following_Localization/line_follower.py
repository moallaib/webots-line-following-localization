"""Ground-sensor line-following control for the e-puck."""

from dataclasses import dataclass
import math
from typing import Sequence, Tuple


@dataclass(frozen=True)
class LineFollowerConfig:
    max_speed: float = 6.28
    base_speed: float = 6.28
    # Legacy controller thresholds; verify these readings against the world.
    dark_reading: float = 350.0
    light_reading: float = 500.0
    line_detection_strength: float = 0.25
    proportional_gain: float = 0.5
    recovery_speed: float = 1.57
    recovery_timeout_seconds: float = 1.0
    initial_recovery_direction: int = 1


class LineFollower:
    """Convert gs0/gs1/gs2 readings into bounded differential wheel speeds."""

    _SENSOR_POSITIONS = (1.0, 0.0, -1.0)

    def __init__(
        self,
        config: LineFollowerConfig = LineFollowerConfig(),
        timestep_seconds: float = 0.032,
    ) -> None:
        if not math.isfinite(timestep_seconds) or timestep_seconds <= 0.0:
            raise ValueError("timestep_seconds must be finite and positive")
        if not math.isfinite(config.max_speed) or config.max_speed <= 0.0:
            raise ValueError("max_speed must be finite and positive")
        if not math.isfinite(config.base_speed) or not 0.0 <= config.base_speed <= config.max_speed:
            raise ValueError("base_speed must be between zero and max_speed")
        if not math.isfinite(config.dark_reading) or not math.isfinite(config.light_reading):
            raise ValueError("sensor calibration readings must be finite")
        if config.dark_reading >= config.light_reading:
            raise ValueError("dark_reading must be less than light_reading")
        if not 0.0 < config.line_detection_strength <= 1.0:
            raise ValueError("line_detection_strength must be in (0, 1]")
        if not math.isfinite(config.proportional_gain) or config.proportional_gain < 0.0:
            raise ValueError("proportional_gain must be finite and non-negative")
        if not math.isfinite(config.recovery_speed) or not 0.0 < config.recovery_speed <= config.max_speed:
            raise ValueError("recovery_speed must be between zero and max_speed")
        if not math.isfinite(config.recovery_timeout_seconds) or config.recovery_timeout_seconds <= 0.0:
            raise ValueError("recovery_timeout_seconds must be finite and positive")
        if config.initial_recovery_direction not in (-1, 1):
            raise ValueError("initial_recovery_direction must be -1 or 1")

        self.config = config
        self._max_recovery_steps = max(
            1, int(round(config.recovery_timeout_seconds / timestep_seconds))
        )
        self._lost_steps = 0
        self._last_line_direction = config.initial_recovery_direction

    def update(self, readings: Sequence[float]) -> Tuple[float, float]:
        """Return wheel speeds for readings ordered gs0 (left), gs1, gs2 (right)."""
        if len(readings) != len(self._SENSOR_POSITIONS):
            raise ValueError("exactly three ground sensor readings are required")

        values = tuple(float(value) for value in readings)
        if not all(math.isfinite(value) for value in values):
            raise ValueError("ground sensor readings must be finite")

        strengths = tuple(
            max(
                0.0,
                min(
                    1.0,
                    (self.config.light_reading - value)
                    / (self.config.light_reading - self.config.dark_reading),
                ),
            )
            for value in values
        )

        if max(strengths) < self.config.line_detection_strength:
            self._lost_steps += 1
            if self._lost_steps > self._max_recovery_steps:
                return 0.0, 0.0
            direction = self._last_line_direction
            return (
                -direction * self.config.recovery_speed,
                direction * self.config.recovery_speed,
            )

        self._lost_steps = 0
        total_strength = sum(strengths)
        error = sum(
            position * strength
            for position, strength in zip(self._SENSOR_POSITIONS, strengths)
        ) / total_strength
        if error != 0.0:
            self._last_line_direction = 1 if error > 0.0 else -1

        correction = (
            self.config.proportional_gain * self.config.max_speed * error
        )
        left_speed = self.config.base_speed - correction
        right_speed = self.config.base_speed + correction
        return (
            self._clamp_speed(left_speed),
            self._clamp_speed(right_speed),
        )

    def _clamp_speed(self, speed: float) -> float:
        return max(-self.config.max_speed, min(self.config.max_speed, speed))
