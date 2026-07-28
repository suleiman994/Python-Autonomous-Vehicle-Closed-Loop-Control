"""Kinematic bicycle vehicle with steering and acceleration actuator dynamics."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass
class VehicleState:
    x: float
    y: float
    yaw: float
    speed: float
    steering: float
    acceleration: float


class ActuatedBicycleModel:
    """Vehicle model used for closed-loop trajectory tracking."""

    def __init__(
        self,
        wheelbase: float,
        dt: float,
        maximum_speed: float = 18.0,
        maximum_steering: float = math.radians(30.0),
        maximum_acceleration: float = 3.0,
        maximum_braking: float = 6.0,
        steering_time_constant: float = 0.22,
        acceleration_time_constant: float = 0.30,
    ) -> None:
        if wheelbase <= 0.0:
            raise ValueError("wheelbase must be positive.")
        if dt <= 0.0:
            raise ValueError("dt must be positive.")

        self.wheelbase = float(wheelbase)
        self.dt = float(dt)
        self.maximum_speed = float(maximum_speed)
        self.maximum_steering = abs(float(maximum_steering))
        self.maximum_acceleration = float(maximum_acceleration)
        self.maximum_braking = abs(float(maximum_braking))
        self.steering_time_constant = float(steering_time_constant)
        self.acceleration_time_constant = float(acceleration_time_constant)

    def step(
        self,
        state: VehicleState,
        steering_command: float,
        acceleration_command: float,
        lateral_disturbance: float = 0.0,
        yaw_rate_disturbance: float = 0.0,
        longitudinal_disturbance: float = 0.0,
    ) -> VehicleState:
        steering_command = min(
            self.maximum_steering,
            max(-self.maximum_steering, float(steering_command)),
        )
        acceleration_command = min(
            self.maximum_acceleration,
            max(-self.maximum_braking, float(acceleration_command)),
        )

        steering_rate = (
            steering_command - state.steering
        ) / self.steering_time_constant

        acceleration_rate = (
            acceleration_command - state.acceleration
        ) / self.acceleration_time_constant

        next_steering = state.steering + self.dt * steering_rate
        next_steering = min(
            self.maximum_steering,
            max(-self.maximum_steering, next_steering),
        )

        next_acceleration = (
            state.acceleration + self.dt * acceleration_rate
        )
        next_acceleration = min(
            self.maximum_acceleration,
            max(-self.maximum_braking, next_acceleration),
        )

        effective_acceleration = (
            next_acceleration + float(longitudinal_disturbance)
        )

        next_speed = max(
            0.0,
            min(
                self.maximum_speed,
                state.speed + self.dt * effective_acceleration,
            ),
        )

        yaw_rate = (
            next_speed
            / self.wheelbase
            * math.tan(next_steering)
            + float(yaw_rate_disturbance)
        )

        next_yaw = self.wrap_angle(
            state.yaw + self.dt * yaw_rate
        )

        next_x = (
            state.x
            + self.dt * next_speed * math.cos(next_yaw)
        )

        next_y = (
            state.y
            + self.dt
            * (
                next_speed * math.sin(next_yaw)
                + float(lateral_disturbance)
            )
        )

        return VehicleState(
            x=next_x,
            y=next_y,
            yaw=next_yaw,
            speed=next_speed,
            steering=next_steering,
            acceleration=next_acceleration,
        )

    @staticmethod
    def wrap_angle(angle: float) -> float:
        return (
            angle + math.pi
        ) % (2.0 * math.pi) - math.pi
