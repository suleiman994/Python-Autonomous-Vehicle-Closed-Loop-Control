"""Longitudinal PID speed controller with anti-windup."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PIDOutput:
    acceleration_command: float
    error: float
    proportional_term: float
    integral_term: float
    derivative_term: float


class LongitudinalPID:
    def __init__(
        self,
        dt: float,
        kp: float = 1.20,
        ki: float = 0.28,
        kd: float = 0.12,
        minimum_command: float = -5.0,
        maximum_command: float = 2.5,
        integral_limit: float = 8.0,
        derivative_filter: float = 0.72,
    ) -> None:
        self.dt = float(dt)
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.minimum_command = float(minimum_command)
        self.maximum_command = float(maximum_command)
        self.integral_limit = abs(float(integral_limit))
        self.derivative_filter = float(derivative_filter)

        self.integral_state = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0

    def reset(self) -> None:
        self.integral_state = 0.0
        self.previous_error = 0.0
        self.filtered_derivative = 0.0

    def compute(
        self,
        desired_speed: float,
        measured_speed: float,
    ) -> PIDOutput:
        error = float(desired_speed) - float(measured_speed)

        raw_derivative = (
            error - self.previous_error
        ) / self.dt

        self.filtered_derivative = (
            self.derivative_filter * self.filtered_derivative
            + (1.0 - self.derivative_filter) * raw_derivative
        )

        proposed_integral = (
            self.integral_state + self.dt * error
        )
        proposed_integral = min(
            self.integral_limit,
            max(-self.integral_limit, proposed_integral),
        )

        proportional_term = self.kp * error
        derivative_term = self.kd * self.filtered_derivative
        proposed_integral_term = self.ki * proposed_integral

        unsaturated = (
            proportional_term
            + proposed_integral_term
            + derivative_term
        )

        saturated = min(
            self.maximum_command,
            max(self.minimum_command, unsaturated),
        )

        saturation_blocks_integration = (
            (unsaturated > self.maximum_command and error > 0.0)
            or
            (unsaturated < self.minimum_command and error < 0.0)
        )

        if not saturation_blocks_integration:
            self.integral_state = proposed_integral

        integral_term = self.ki * self.integral_state

        command = (
            proportional_term
            + integral_term
            + derivative_term
        )
        command = min(
            self.maximum_command,
            max(self.minimum_command, command),
        )

        self.previous_error = error

        return PIDOutput(
            acceleration_command=command,
            error=error,
            proportional_term=proportional_term,
            integral_term=integral_term,
            derivative_term=derivative_term,
        )
