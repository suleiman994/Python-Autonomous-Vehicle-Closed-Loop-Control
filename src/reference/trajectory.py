"""Reference trajectory and speed-profile generation."""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass
class ReferenceSample:
    index: int
    x: float
    y: float
    heading: float
    curvature: float
    desired_speed: float
    cross_track_error: float
    heading_error: float


def create_reference_trajectory(
    end_x: float = 135.0,
    spacing: float = 0.15,
) -> np.ndarray:
    x = np.arange(
        0.0,
        end_x + spacing,
        spacing,
    )

    y = (
        3.5 * np.sin(x / 21.0)
        + 1.15 * np.sin(x / 7.5)
    )

    first_derivative = (
        3.5 / 21.0 * np.cos(x / 21.0)
        + 1.15 / 7.5 * np.cos(x / 7.5)
    )

    second_derivative = (
        -3.5 / (21.0**2) * np.sin(x / 21.0)
        -1.15 / (7.5**2) * np.sin(x / 7.5)
    )

    heading = np.arctan(first_derivative)

    curvature = second_derivative / (
        1.0 + first_derivative**2
    ) ** 1.5

    curvature_speed = (
        14.5 / (1.0 + 24.0 * np.abs(curvature))
    )

    speed_zone = (
        1.0
        - 0.20
        * np.exp(
            -0.5 * ((x - 74.0) / 13.0) ** 2
        )
    )

    desired_speed = np.clip(
        curvature_speed * speed_zone,
        8.0,
        14.0,
    )

    return np.column_stack(
        (
            x,
            y,
            heading,
            curvature,
            desired_speed,
        )
    )


def nearest_index(
    trajectory: np.ndarray,
    x: float,
    y: float,
    previous_index: int = 0,
    search_back: int = 20,
    search_forward: int = 180,
) -> int:
    start = max(
        0,
        int(previous_index) - int(search_back),
    )
    end = min(
        len(trajectory),
        int(previous_index) + int(search_forward),
    )

    points = trajectory[start:end, :2]
    difference = points - np.array([x, y], dtype=float)
    distance = np.linalg.norm(difference, axis=1)

    return start + int(np.argmin(distance))


def reference_sample(
    trajectory: np.ndarray,
    x: float,
    y: float,
    yaw: float,
    previous_index: int,
) -> ReferenceSample:
    index = nearest_index(
        trajectory,
        x,
        y,
        previous_index=previous_index,
    )

    reference_x = float(trajectory[index, 0])
    reference_y = float(trajectory[index, 1])
    reference_heading = float(trajectory[index, 2])
    curvature = float(trajectory[index, 3])
    desired_speed = float(trajectory[index, 4])

    delta_x = x - reference_x
    delta_y = y - reference_y

    normal_x = -math.sin(reference_heading)
    normal_y = math.cos(reference_heading)

    cross_track_error = (
        delta_x * normal_x
        + delta_y * normal_y
    )

    heading_error = wrap_angle(
        reference_heading - yaw
    )

    return ReferenceSample(
        index=index,
        x=reference_x,
        y=reference_y,
        heading=reference_heading,
        curvature=curvature,
        desired_speed=desired_speed,
        cross_track_error=cross_track_error,
        heading_error=heading_error,
    )


def wrap_angle(angle: float) -> float:
    return (
        angle + math.pi
    ) % (2.0 * math.pi) - math.pi
