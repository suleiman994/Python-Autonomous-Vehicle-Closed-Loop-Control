"""Closed-loop longitudinal and lateral vehicle-control experiment."""

from __future__ import annotations

import csv
import math
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.patches import Polygon
import numpy as np

PROJECT_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_ROOT))

from src.control.longitudinal_pid import LongitudinalPID
from src.control.stanley_controller import StanleyController
from src.reference.trajectory import (
    create_reference_trajectory,
    reference_sample,
)
from src.vehicle.actuated_bicycle import (
    ActuatedBicycleModel,
    VehicleState,
)


DT = 0.02
TOTAL_TIME = 18.0
WHEELBASE = 2.8
GOAL_TOLERANCE = 2.0


def lateral_disturbance(time: float) -> float:
    if 4.0 <= time < 6.0:
        return 0.85
    if 10.0 <= time < 12.5:
        return -0.70
    return 0.0


def yaw_rate_disturbance(time: float) -> float:
    if 5.0 <= time < 6.2:
        return 0.022
    if 11.5 <= time < 13.0:
        return -0.018
    return 0.0


def longitudinal_disturbance(time: float) -> float:
    if 7.0 <= time < 9.0:
        return -1.20
    if 13.5 <= time < 14.5:
        return 0.70
    return 0.0


def initial_state(
    reference: np.ndarray,
) -> VehicleState:
    return VehicleState(
        x=float(reference[0, 0]),
        y=float(reference[0, 1] + 1.35),
        yaw=float(reference[0, 2] + math.radians(6.0)),
        speed=7.0,
        steering=0.0,
        acceleration=0.0,
    )


def goal_reached(
    state: VehicleState,
    reference: np.ndarray,
) -> bool:
    return math.hypot(
        state.x - float(reference[-1, 0]),
        state.y - float(reference[-1, 1]),
    ) <= GOAL_TOLERANCE


def run_case(
    name: str,
    closed_loop: bool,
    reference: np.ndarray,
) -> dict:
    model = ActuatedBicycleModel(
        wheelbase=WHEELBASE,
        dt=DT,
    )
    pid = LongitudinalPID(dt=DT)
    stanley = StanleyController(
        wheelbase=WHEELBASE,
    )

    state = initial_state(reference)
    reference_index = 0
    rows = []
    states = []
    reached_goal = False

    times = np.arange(
        0.0,
        TOTAL_TIME + DT,
        DT,
    )

    for time in times:
        sample = reference_sample(
            reference,
            state.x,
            state.y,
            state.yaw,
            previous_index=reference_index,
        )
        reference_index = max(
            reference_index,
            sample.index,
        )

        feedforward_steering = math.atan(
            WHEELBASE * sample.curvature
        )

        if closed_loop:
            lateral_output = stanley.compute(
                cross_track_error=sample.cross_track_error,
                heading_error=sample.heading_error,
                curvature=sample.curvature,
                speed=state.speed,
            )
            longitudinal_output = pid.compute(
                desired_speed=sample.desired_speed,
                measured_speed=state.speed,
            )

            steering_command = lateral_output.steering_command
            acceleration_command = (
                longitudinal_output.acceleration_command
            )

            heading_correction = (
                lateral_output.heading_correction
            )
            cross_track_correction = (
                lateral_output.cross_track_correction
            )
            speed_error = longitudinal_output.error
        else:
            steering_command = 0.90 * feedforward_steering
            acceleration_command = 0.0
            heading_correction = 0.0
            cross_track_correction = 0.0
            speed_error = (
                sample.desired_speed - state.speed
            )

        states.append(state)

        rows.append(
            {
                "time": float(time),
                "x": state.x,
                "y": state.y,
                "yaw": state.yaw,
                "speed": state.speed,
                "steering": state.steering,
                "acceleration": state.acceleration,
                "reference_index": reference_index,
                "reference_x": sample.x,
                "reference_y": sample.y,
                "reference_heading": sample.heading,
                "reference_curvature": sample.curvature,
                "desired_speed": sample.desired_speed,
                "cross_track_error": sample.cross_track_error,
                "heading_error": sample.heading_error,
                "speed_error": speed_error,
                "feedforward_steering": feedforward_steering,
                "heading_correction": heading_correction,
                "cross_track_correction": cross_track_correction,
                "steering_command": steering_command,
                "acceleration_command": acceleration_command,
                "lateral_disturbance": lateral_disturbance(float(time)),
                "yaw_rate_disturbance": yaw_rate_disturbance(float(time)),
                "longitudinal_disturbance": longitudinal_disturbance(float(time)),
                "goal_reached": goal_reached(state, reference),
            }
        )

        if goal_reached(state, reference):
            reached_goal = True
            break

        state = model.step(
            state=state,
            steering_command=steering_command,
            acceleration_command=acceleration_command,
            lateral_disturbance=lateral_disturbance(float(time)),
            yaw_rate_disturbance=yaw_rate_disturbance(float(time)),
            longitudinal_disturbance=longitudinal_disturbance(float(time)),
        )

    return {
        "name": name,
        "rows": rows,
        "states": states,
        "goal_reached": reached_goal,
    }


def array(
    case: dict,
    key: str,
) -> np.ndarray:
    return np.array(
        [row[key] for row in case["rows"]],
        dtype=float,
    )


def path_length(case: dict) -> float:
    x = array(case, "x")
    y = array(case, "y")

    if len(x) < 2:
        return 0.0

    return float(
        np.sum(
            np.hypot(
                np.diff(x),
                np.diff(y),
            )
        )
    )


def rmse(values: np.ndarray) -> float:
    return math.sqrt(float(np.mean(values**2)))


def calculate_metrics(
    cases: dict,
) -> list[dict]:
    output = []

    for key in ("open_loop", "closed_loop"):
        case = cases[key]

        lateral_error = array(
            case,
            "cross_track_error",
        )
        speed_error = array(
            case,
            "speed_error",
        )
        steering_command = array(
            case,
            "steering_command",
        )
        acceleration_command = array(
            case,
            "acceleration_command",
        )

        output.append(
            {
                "case": case["name"],
                "goal_reached": case["goal_reached"],
                "completion_time_s": (
                    case["rows"][-1]["time"]
                    if case["goal_reached"]
                    else float("nan")
                ),
                "path_length_m": path_length(case),
                "lateral_rmse_m": rmse(lateral_error),
                "maximum_lateral_error_m": float(
                    np.max(np.abs(lateral_error))
                ),
                "speed_rmse_mps": rmse(speed_error),
                "maximum_speed_error_mps": float(
                    np.max(np.abs(speed_error))
                ),
                "mean_absolute_steering_deg": float(
                    np.mean(
                        np.abs(
                            np.degrees(steering_command)
                        )
                    )
                ),
                "mean_absolute_acceleration_command_mps2": float(
                    np.mean(
                        np.abs(acceleration_command)
                    )
                ),
            }
        )

    return output


def save_csv(
    cases: dict,
    metrics: list[dict],
    reference: np.ndarray,
) -> None:
    log_file = (
        PROJECT_ROOT
        / "results"
        / "metrics"
        / "closed_loop_control_log.csv"
    )

    with log_file.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                "case",
                "time_s",
                "x_m",
                "y_m",
                "yaw_rad",
                "speed_mps",
                "steering_rad",
                "acceleration_mps2",
                "reference_index",
                "reference_x_m",
                "reference_y_m",
                "desired_speed_mps",
                "cross_track_error_m",
                "heading_error_rad",
                "speed_error_mps",
                "feedforward_steering_rad",
                "heading_correction_rad",
                "cross_track_correction_rad",
                "steering_command_rad",
                "acceleration_command_mps2",
                "lateral_disturbance_mps",
                "yaw_rate_disturbance_radps",
                "longitudinal_disturbance_mps2",
                "goal_reached",
            ]
        )

        for case in cases.values():
            for row in case["rows"]:
                writer.writerow(
                    [
                        case["name"],
                        f"{row['time']:.6f}",
                        f"{row['x']:.6f}",
                        f"{row['y']:.6f}",
                        f"{row['yaw']:.6f}",
                        f"{row['speed']:.6f}",
                        f"{row['steering']:.6f}",
                        f"{row['acceleration']:.6f}",
                        row["reference_index"],
                        f"{row['reference_x']:.6f}",
                        f"{row['reference_y']:.6f}",
                        f"{row['desired_speed']:.6f}",
                        f"{row['cross_track_error']:.6f}",
                        f"{row['heading_error']:.6f}",
                        f"{row['speed_error']:.6f}",
                        f"{row['feedforward_steering']:.6f}",
                        f"{row['heading_correction']:.6f}",
                        f"{row['cross_track_correction']:.6f}",
                        f"{row['steering_command']:.6f}",
                        f"{row['acceleration_command']:.6f}",
                        f"{row['lateral_disturbance']:.6f}",
                        f"{row['yaw_rate_disturbance']:.6f}",
                        f"{row['longitudinal_disturbance']:.6f}",
                        int(row["goal_reached"]),
                    ]
                )

    summary_file = (
        PROJECT_ROOT
        / "results"
        / "metrics"
        / "summary_metrics.csv"
    )

    with summary_file.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                "case",
                "goal_reached",
                "completion_time_s",
                "path_length_m",
                "lateral_error_rmse_m",
                "maximum_lateral_error_m",
                "speed_error_rmse_mps",
                "maximum_speed_error_mps",
                "mean_absolute_steering_deg",
                "mean_absolute_acceleration_command_mps2",
            ]
        )

        for row in metrics:
            writer.writerow(
                [
                    row["case"],
                    int(row["goal_reached"]),
                    (
                        f"{row['completion_time_s']:.6f}"
                        if math.isfinite(
                            row["completion_time_s"]
                        )
                        else ""
                    ),
                    f"{row['path_length_m']:.6f}",
                    f"{row['lateral_rmse_m']:.6f}",
                    f"{row['maximum_lateral_error_m']:.6f}",
                    f"{row['speed_rmse_mps']:.6f}",
                    f"{row['maximum_speed_error_mps']:.6f}",
                    f"{row['mean_absolute_steering_deg']:.6f}",
                    f"{row['mean_absolute_acceleration_command_mps2']:.6f}",
                ]
            )

    reference_file = (
        PROJECT_ROOT
        / "results"
        / "metrics"
        / "reference_trajectory.csv"
    )

    with reference_file.open(
        "w",
        newline="",
        encoding="utf-8",
    ) as file:
        writer = csv.writer(file)
        writer.writerow(
            [
                "index",
                "x_m",
                "y_m",
                "heading_rad",
                "curvature_1pm",
                "desired_speed_mps",
            ]
        )

        for index, point in enumerate(reference):
            writer.writerow(
                [
                    index,
                    f"{point[0]:.6f}",
                    f"{point[1]:.6f}",
                    f"{point[2]:.6f}",
                    f"{point[3]:.6f}",
                    f"{point[4]:.6f}",
                ]
            )


def save_trajectory_plot(
    cases: dict,
    reference: np.ndarray,
) -> None:
    fig, ax = plt.subplots(figsize=(12, 7))

    ax.plot(
        reference[:, 0],
        reference[:, 1],
        linestyle="--",
        linewidth=2.4,
        label="Reference trajectory",
    )

    for key in ("open_loop", "closed_loop"):
        case = cases[key]
        ax.plot(
            array(case, "x"),
            array(case, "y"),
            linewidth=2.2,
            label=case["name"],
        )

    ax.scatter(
        [reference[0, 0]],
        [reference[0, 1]],
        marker="o",
        s=90,
        label="Start",
    )
    ax.scatter(
        [reference[-1, 0]],
        [reference[-1, 1]],
        marker="*",
        s=160,
        label="Goal",
    )

    ax.set_title(
        "Open-Loop Commands versus Closed-Loop Trajectory Tracking"
    )
    ax.set_xlabel("Global x position [m]")
    ax.set_ylabel("Global y position [m]")
    ax.set_aspect("equal", adjustable="box")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "01_trajectory_tracking_comparison.png",
        dpi=190,
    )
    plt.close(fig)


def save_lateral_error_plot(
    cases: dict,
) -> None:
    fig, ax = plt.subplots(figsize=(10, 5))

    for key in ("open_loop", "closed_loop"):
        case = cases[key]
        ax.plot(
            array(case, "time"),
            array(case, "cross_track_error"),
            linewidth=2,
            label=case["name"],
        )

    ax.axhline(0.0, linewidth=1.0)
    ax.set_title("Cross-Track Error")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Lateral error [m]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "02_lateral_error.png",
        dpi=190,
    )
    plt.close(fig)


def save_speed_plot(
    cases: dict,
) -> None:
    fig, ax = plt.subplots(figsize=(10, 5))

    closed = cases["closed_loop"]

    ax.plot(
        array(closed, "time"),
        array(closed, "desired_speed"),
        linestyle="--",
        linewidth=2.2,
        label="Desired speed",
    )

    for key in ("open_loop", "closed_loop"):
        case = cases[key]
        ax.plot(
            array(case, "time"),
            array(case, "speed"),
            linewidth=1.9,
            label=case["name"],
        )

    ax.set_title("Longitudinal Speed Tracking")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Speed [m/s]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "03_speed_tracking.png",
        dpi=190,
    )
    plt.close(fig)


def save_steering_plot(
    closed_case: dict,
) -> None:
    fig, ax = plt.subplots(figsize=(10, 5))

    ax.plot(
        array(closed_case, "time"),
        np.degrees(
            array(
                closed_case,
                "feedforward_steering",
            )
        ),
        linewidth=1.6,
        label="Curvature feedforward",
    )

    ax.plot(
        array(closed_case, "time"),
        np.degrees(
            array(
                closed_case,
                "heading_correction",
            )
        ),
        linewidth=1.4,
        label="Heading correction",
    )

    ax.plot(
        array(closed_case, "time"),
        np.degrees(
            array(
                closed_case,
                "cross_track_correction",
            )
        ),
        linewidth=1.4,
        label="Cross-track correction",
    )

    ax.plot(
        array(closed_case, "time"),
        np.degrees(
            array(
                closed_case,
                "steering_command",
            )
        ),
        linewidth=2.2,
        label="Final steering command",
    )

    ax.set_title("Closed-Loop Lateral-Control Components")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Steering angle [deg]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "04_steering_control.png",
        dpi=190,
    )
    plt.close(fig)


def save_acceleration_plot(
    closed_case: dict,
) -> None:
    fig, ax = plt.subplots(figsize=(10, 5))

    ax.plot(
        array(closed_case, "time"),
        array(
            closed_case,
            "acceleration_command",
        ),
        linewidth=2.1,
        label="PID acceleration command",
    )

    ax.plot(
        array(closed_case, "time"),
        array(closed_case, "acceleration"),
        linewidth=1.7,
        label="Actual acceleration",
    )

    ax.plot(
        array(closed_case, "time"),
        array(
            closed_case,
            "longitudinal_disturbance",
        ),
        linewidth=1.4,
        label="Longitudinal disturbance",
    )

    ax.set_title("Closed-Loop Longitudinal Control")
    ax.set_xlabel("Time [s]")
    ax.set_ylabel("Acceleration [m/s²]")
    ax.grid(True, alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "05_acceleration_control.png",
        dpi=190,
    )
    plt.close(fig)


def save_metrics_plot(
    metrics: list[dict],
) -> None:
    names = [row["case"] for row in metrics]
    lateral = [row["lateral_rmse_m"] for row in metrics]
    speed = [row["speed_rmse_mps"] for row in metrics]

    fig, ax = plt.subplots(figsize=(9, 5))
    index = np.arange(len(names))
    width = 0.36

    ax.bar(
        index - width / 2.0,
        lateral,
        width,
        label="Lateral RMSE [m]",
    )
    ax.bar(
        index + width / 2.0,
        speed,
        width,
        label="Speed RMSE [m/s]",
    )

    ax.set_xticks(index, names)
    ax.set_title("Tracking-Error Comparison")
    ax.set_ylabel("RMSE")
    ax.grid(True, axis="y", alpha=0.3)
    ax.legend()
    fig.tight_layout()
    fig.savefig(
        PROJECT_ROOT
        / "results"
        / "figures"
        / "06_tracking_metrics.png",
        dpi=190,
    )
    plt.close(fig)


def vehicle_polygon(
    state: VehicleState,
) -> np.ndarray:
    length = 4.5
    width = 1.9

    local = np.array(
        [
            [length / 2.0, width / 2.0],
            [length / 2.0, -width / 2.0],
            [-length / 2.0, -width / 2.0],
            [-length / 2.0, width / 2.0],
        ]
    )

    rotation = np.array(
        [
            [
                math.cos(state.yaw),
                -math.sin(state.yaw),
            ],
            [
                math.sin(state.yaw),
                math.cos(state.yaw),
            ],
        ]
    )

    return (
        local @ rotation.T
        + np.array([state.x, state.y])
    )


def save_animation(
    closed_case: dict,
    reference: np.ndarray,
) -> None:
    fig, ax = plt.subplots(figsize=(11, 7))

    frame_step = 5
    frames = range(
        0,
        len(closed_case["states"]),
        frame_step,
    )

    def update(index: int):
        ax.clear()

        state = closed_case["states"][index]
        row = closed_case["rows"][index]

        ax.plot(
            reference[:, 0],
            reference[:, 1],
            linestyle="--",
            linewidth=1.8,
            label="Reference trajectory",
        )

        ax.plot(
            array(closed_case, "x")[: index + 1],
            array(closed_case, "y")[: index + 1],
            linewidth=2.3,
            label="Executed trajectory",
        )

        ax.scatter(
            [row["reference_x"]],
            [row["reference_y"]],
            marker="x",
            s=100,
            label="Nearest reference point",
        )

        ax.add_patch(
            Polygon(
                vehicle_polygon(state),
                closed=True,
                fill=False,
                linewidth=2.4,
            )
        )

        ax.text(
            0.02,
            0.98,
            (
                f"t = {row['time']:.1f} s\n"
                f"cross-track error = {row['cross_track_error']:.2f} m\n"
                f"heading error = {math.degrees(row['heading_error']):.2f} deg\n"
                f"desired speed = {row['desired_speed']:.2f} m/s\n"
                f"actual speed = {row['speed']:.2f} m/s\n"
                f"steering command = {math.degrees(row['steering_command']):.2f} deg\n"
                f"acceleration command = {row['acceleration_command']:.2f} m/s²"
            ),
            transform=ax.transAxes,
            va="top",
            bbox={"boxstyle": "round", "alpha": 0.88},
        )

        ax.set_xlim(
            max(-5.0, state.x - 18.0),
            state.x + 38.0,
        )
        ax.set_ylim(
            state.y - 12.0,
            state.y + 12.0,
        )
        ax.set_aspect("equal", adjustable="box")
        ax.set_title(
            "Closed-Loop Longitudinal and Lateral Control"
        )
        ax.set_xlabel("Global x position [m]")
        ax.set_ylabel("Global y position [m]")
        ax.grid(True, alpha=0.25)
        ax.legend(loc="lower right", fontsize=8)

        return []

    animation = FuncAnimation(
        fig,
        update,
        frames=frames,
        interval=DT * frame_step * 1000,
        blit=False,
    )

    animation.save(
        PROJECT_ROOT
        / "results"
        / "animations"
        / "closed_loop_vehicle_control.gif",
        writer=PillowWriter(fps=10),
    )
    plt.close(fig)


def print_summary(
    metrics: list[dict],
) -> None:
    print(
        "Closed-loop vehicle-control experiment completed successfully."
    )

    for row in metrics:
        completion = (
            f"{row['completion_time_s']:.2f} s"
            if math.isfinite(
                row["completion_time_s"]
            )
            else "not reached"
        )

        print(
            f"{row['case']}: "
            f"goal = {row['goal_reached']}, "
            f"completion = {completion}, "
            f"lateral RMSE = {row['lateral_rmse_m']:.3f} m, "
            f"speed RMSE = {row['speed_rmse_mps']:.3f} m/s"
        )

    print("Results saved under results/.")


def main() -> None:
    reference = create_reference_trajectory()

    cases = {
        "open_loop": run_case(
            name="Open-Loop Feedforward",
            closed_loop=False,
            reference=reference,
        ),
        "closed_loop": run_case(
            name="PID + Stanley Closed Loop",
            closed_loop=True,
            reference=reference,
        ),
    }

    metrics = calculate_metrics(cases)

    save_csv(
        cases,
        metrics,
        reference,
    )
    save_trajectory_plot(
        cases,
        reference,
    )
    save_lateral_error_plot(cases)
    save_speed_plot(cases)
    save_steering_plot(
        cases["closed_loop"]
    )
    save_acceleration_plot(
        cases["closed_loop"]
    )
    save_metrics_plot(metrics)
    save_animation(
        cases["closed_loop"],
        reference,
    )
    print_summary(metrics)


if __name__ == "__main__":
    main()
