"""Stanley-style lateral path-tracking controller."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class StanleyOutput:
    steering_command: float
    feedforward_steering: float
    heading_correction: float
    cross_track_correction: float


class StanleyController:
    def __init__(
        self,
        wheelbase: float,
        cross_track_gain: float = 2.15,
        speed_softening: float = 1.8,
        maximum_steering: float = math.radians(28.0),
    ) -> None:
        self.wheelbase = float(wheelbase)
        self.cross_track_gain = float(cross_track_gain)
        self.speed_softening = float(speed_softening)
        self.maximum_steering = abs(float(maximum_steering))

    def compute(
        self,
        cross_track_error: float,
        heading_error: float,
        curvature: float,
        speed: float,
    ) -> StanleyOutput:
        feedforward_steering = math.atan(
            self.wheelbase * curvature
        )

        heading_correction = float(heading_error)

        cross_track_correction = math.atan2(
            -self.cross_track_gain * cross_track_error,
            max(0.0, float(speed)) + self.speed_softening,
        )

        steering_command = (
            feedforward_steering
            + heading_correction
            + cross_track_correction
        )

        steering_command = min(
            self.maximum_steering,
            max(-self.maximum_steering, steering_command),
        )

        return StanleyOutput(
            steering_command=steering_command,
            feedforward_steering=feedforward_steering,
            heading_correction=heading_correction,
            cross_track_correction=cross_track_correction,
        )
