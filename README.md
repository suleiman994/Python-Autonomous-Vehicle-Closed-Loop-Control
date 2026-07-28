<div align="center">

# Closed-Loop Longitudinal and Lateral Vehicle Control

### Longitudinal PID · Stanley Lateral Control · Actuator Dynamics · Disturbance Rejection · Trajectory Tracking

**A standalone educational Python project for low-level autonomous-vehicle control**

</div>

---

## README Formatting

All equations use plain-text code blocks.

No LaTeX dollar delimiters are used.

---

## Project Overview

The previous planning projects selected where the vehicle should move.

This project calculates low-level commands that make the vehicle follow a reference trajectory and speed profile.

The closed-loop architecture is:

```mermaid
flowchart LR
    A[Reference Trajectory] --> B[Lateral Error Calculation]
    C[Reference Speed] --> D[Speed Error Calculation]
    B --> E[Stanley Lateral Controller]
    D --> F[Longitudinal PID Controller]
    E --> G[Steering Command]
    F --> H[Acceleration Command]
    G --> I[Vehicle with Actuator Dynamics]
    H --> I
    I --> J[Measured Vehicle State]
    J --> B
    J --> D
```

Two cases are compared:

1. Open-loop feedforward commands
2. Closed-loop PID and Stanley control

---

## Table of Contents

1. [What Low-Level Control Means](#1-what-low-level-control-means)
2. [Planning versus Control](#2-planning-versus-control)
3. [Reference Trajectory](#3-reference-trajectory)
4. [Vehicle State and Actuators](#4-vehicle-state-and-actuators)
5. [Longitudinal Control Objective](#5-longitudinal-control-objective)
6. [PID Speed Controller](#6-pid-speed-controller)
7. [PID Anti-Windup](#7-pid-anti-windup)
8. [Lateral Control Objective](#8-lateral-control-objective)
9. [Cross-Track Error](#9-cross-track-error)
10. [Heading Error](#10-heading-error)
11. [Stanley Steering Controller](#11-stanley-steering-controller)
12. [Curvature Feedforward](#12-curvature-feedforward)
13. [Steering Actuator Dynamics](#13-steering-actuator-dynamics)
14. [Acceleration Actuator Dynamics](#14-acceleration-actuator-dynamics)
15. [External Disturbances](#15-external-disturbances)
16. [Open Loop versus Closed Loop](#16-open-loop-versus-closed-loop)
17. [How One Control Sample Works](#17-how-one-control-sample-works)
18. [Simulation Results](#18-simulation-results)
19. [Code Structure](#19-code-structure)
20. [CSV Outputs](#20-csv-outputs)
21. [Installation and Run](#21-installation-and-run)
22. [What Is Not Implemented](#22-what-is-not-implemented)
23. [Main Learning Outcomes](#23-main-learning-outcomes)
24. [Questions and Short Answers](#24-questions-and-short-answers)
25. [Portfolio Roadmap](#25-portfolio-roadmap)

---

# 1. What Low-Level Control Means

Low-level control answers:

> Which steering and acceleration commands should be applied now so the vehicle follows the selected trajectory?

Inputs:

```text
reference position
reference heading
reference curvature
reference speed
current vehicle state
```

Outputs:

```text
steering command
acceleration command
```

The controller runs continuously while the vehicle moves.

---

# 2. Planning versus Control

## Planning

Planning selects:

```text
where the vehicle should go
```

A planner may output:

```text
positions
headings
speed targets
future times
```

## Control

Control calculates:

```text
how the vehicle should actuate now
```

This project controls:

```text
steering
longitudinal acceleration
```

---

# 3. Reference Trajectory

The reference contains:

```text
x position
y position
heading
curvature
desired speed
```

The desired speed decreases in higher-curvature regions.

Conceptually:

```text
high curvature
    ↓
lower desired speed
```

The controller finds the nearest reference point at every sample.

---

# 4. Vehicle State and Actuators

The simulated state is:

```text
state =
    [x, y, yaw, speed, steering, acceleration]
```

The commands are:

```text
steering_command
acceleration_command
```

The actual steering and acceleration do not change instantly.

The model includes:

```text
steering actuator lag
acceleration actuator lag
command saturation
```

The simulation uses:

```text
sample_time = 0.02 s
control_rate = 50 Hz
```

---

# 5. Longitudinal Control Objective

The speed error is:

```text
speed_error =
    desired_speed - measured_speed
```

The objective is:

```text
speed_error approaches zero
```

Positive error means the vehicle is too slow.

Negative error means the vehicle is too fast.

---

# 6. PID Speed Controller

The acceleration command is:

```text
acceleration_command =
    proportional_term
    + integral_term
    + derivative_term
```

The proportional term is:

```text
proportional_term =
    proportional_gain * speed_error
```

The integral state is updated as:

```text
integral_state =
    integral_state
    + sample_time * speed_error
```

The integral term is:

```text
integral_term =
    integral_gain * integral_state
```

The derivative term uses error change:

```text
error_derivative =
    (current_error - previous_error)
    / sample_time
```

```text
derivative_term =
    derivative_gain * filtered_error_derivative
```

---

# 7. PID Anti-Windup

Acceleration commands have limits.

When the unsaturated command exceeds the actuator limit, continuing to integrate error may make the integral state too large.

The project blocks integration when:

```text
command is saturated
and
the error pushes farther into saturation
```

This is a simple anti-windup method.

---

# 8. Lateral Control Objective

Lateral control attempts to reduce:

```text
cross-track error
heading error
```

The controller also uses road curvature as feedforward information.

---

# 9. Cross-Track Error

Cross-track error is the signed perpendicular distance from the vehicle to the nearest reference point.

The sign convention is:

```text
positive error =
    vehicle is left of the reference direction

negative error =
    vehicle is right of the reference direction
```

The lateral correction must oppose this error.

---

# 10. Heading Error

Heading error is:

```text
heading_error =
    reference_heading - vehicle_heading
```

Interpretation:

```text
heading_error > 0
vehicle must rotate left

heading_error < 0
vehicle must rotate right
```

---

# 11. Stanley Steering Controller

The final steering command is:

```text
steering_command =
    curvature_feedforward
    + heading_correction
    + cross_track_correction
```

Heading correction:

```text
heading_correction =
    heading_error
```

Cross-track correction:

```text
cross_track_correction =
    atan2(
        -cross_track_gain * cross_track_error,
        vehicle_speed + speed_softening
    )
```

The speed term prevents excessive steering correction at high speed.

---

# 12. Curvature Feedforward

The reference curvature predicts the steering needed for the road shape.

```text
feedforward_steering =
    atan(
        wheelbase * reference_curvature
    )
```

Feedforward acts before tracking error appears.

Feedback corrects the remaining error.

---

# 13. Steering Actuator Dynamics

The actual steering approaches the commanded steering gradually.

```text
steering_rate =
    (steering_command - actual_steering)
    / steering_time_constant
```

```text
actual_steering_next =
    actual_steering
    + sample_time * steering_rate
```

The steering angle is also limited.

---

# 14. Acceleration Actuator Dynamics

The actual acceleration approaches the command gradually.

```text
acceleration_rate =
    (acceleration_command - actual_acceleration)
    / acceleration_time_constant
```

```text
actual_acceleration_next =
    actual_acceleration
    + sample_time * acceleration_rate
```

This prevents unrealistic instantaneous acceleration changes.

---

# 15. External Disturbances

The experiment applies:

```text
lateral disturbance
yaw-rate disturbance
longitudinal disturbance
```

These represent effects such as:

- Crosswind
- Road asymmetry
- Modeling error
- Grade or drag changes

A closed-loop controller measures the resulting error and corrects it.

---

# 16. Open Loop versus Closed Loop

## Open loop

The open-loop case uses approximate curvature feedforward.

```text
reference curvature
        ↓
steering command
        ↓
vehicle
```

It does not correct measured lateral or speed error.

## Closed loop

The closed-loop case uses feedback.

```text
measure error
      ↓
calculate correction
      ↓
apply command
      ↓
measure new result
      ↓
correct again
```

The project uses:

```text
PID for speed
Stanley control for lateral tracking
```

---

# 17. How One Control Sample Works

```text
1. Read the current vehicle state
2. Find the nearest reference point
3. Read reference heading, curvature, and desired speed
4. Calculate cross-track error
5. Calculate heading error
6. Calculate speed error
7. Calculate curvature feedforward steering
8. Calculate Stanley feedback steering
9. Calculate PID acceleration command
10. Apply steering and acceleration limits
11. Pass commands through actuator dynamics
12. Apply disturbances
13. Update vehicle position, heading, and speed
14. Save errors, commands, and states
15. Repeat
```

---

# 18. Simulation Results

## Trajectory Tracking

<p align="center">
  <img src="./results/figures/01_trajectory_tracking_comparison.png" alt="Open-loop and closed-loop trajectory tracking comparison" width="930">
</p>

---

## Cross-Track Error

<p align="center">
  <img src="./results/figures/02_lateral_error.png" alt="Cross-track error comparison" width="900">
</p>

---

## Speed Tracking

<p align="center">
  <img src="./results/figures/03_speed_tracking.png" alt="Reference and actual speed tracking" width="900">
</p>

---

## Steering Control

<p align="center">
  <img src="./results/figures/04_steering_control.png" alt="Stanley steering-control components" width="900">
</p>

---

## Acceleration Control

<p align="center">
  <img src="./results/figures/05_acceleration_control.png" alt="PID acceleration command and actuator response" width="900">
</p>

---

## Tracking Metrics

<p align="center">
  <img src="./results/figures/06_tracking_metrics.png" alt="Open-loop and closed-loop tracking metrics" width="850">
</p>

---

## Closed-Loop Animation

<p align="center">
  <img src="./results/animations/closed_loop_vehicle_control.gif" alt="Animated closed-loop longitudinal and lateral control" width="930">
</p>

---

# 19. Code Structure

```text
python-closed-loop-vehicle-control-simulation/
│
├── README.md
├── requirements.txt
├── run.py
│
├── src/
│   ├── vehicle/
│   │   └── actuated_bicycle.py
│   ├── reference/
│   │   └── trajectory.py
│   └── control/
│       ├── longitudinal_pid.py
│       └── stanley_controller.py
│
├── experiments/
│   └── closed_loop_vehicle_control.py
│
├── results/
│   ├── figures/
│   ├── animations/
│   └── metrics/
│
└── docs/
    └── exam_notes_ar.md
```

---

# 20. CSV Outputs

## Complete control log

```text
results/metrics/closed_loop_control_log.csv
```

Important columns:

| Column | Meaning |
|---|---|
| `case` | Open-loop or closed-loop case |
| `x_m`, `y_m` | Vehicle position |
| `yaw_rad` | Vehicle heading |
| `speed_mps` | Actual speed |
| `desired_speed_mps` | Reference speed |
| `cross_track_error_m` | Lateral tracking error |
| `heading_error_rad` | Heading tracking error |
| `speed_error_mps` | Longitudinal tracking error |
| `steering_command_rad` | Requested steering |
| `acceleration_command_mps2` | Requested acceleration |
| `steering_rad` | Actual steering |
| `acceleration_mps2` | Actual acceleration |

## Summary metrics

```text
results/metrics/summary_metrics.csv
```

The file contains:

- Goal status
- Completion time
- Path length
- Lateral RMSE
- Maximum lateral error
- Speed RMSE
- Maximum speed error
- Mean steering effort
- Mean acceleration-command effort

## Reference trajectory

```text
results/metrics/reference_trajectory.csv
```

---

# 21. Installation and Run

Clone the repository:

```bash
git clone https://github.com/suleiman994/Python-Autonomous-Vehicle-Closed-Loop-Control.git
```

Enter the project:

```bash
cd Python-Autonomous-Vehicle-Closed-Loop-Control
```

Create a virtual environment:

```bash
python3 -m venv .venv
```

Activate it:

```bash
source .venv/bin/activate
```

Install dependencies:

```bash
pip install -r requirements.txt
```

Run:

```bash
python3 run.py
```

---

# 22. What Is Not Implemented

This repository does not contain:

- Full dynamic tire model
- Slip-angle estimation
- Road friction variation
- Steering torque control
- Brake-pressure control
- Model Predictive Control
- LQR control
- Control Barrier Functions
- Sensor-estimation uncertainty
- Delay compensation
- Hardware communication
- End-to-end perception integration

The controller uses the simulated vehicle state directly.

---

# 23. Main Learning Outcomes

After studying this project, the reader should understand:

1. The difference between planning and control.
2. What longitudinal control regulates.
3. What lateral control regulates.
4. How speed error is calculated.
5. How PID terms affect acceleration command.
6. Why integral anti-windup is needed.
7. What cross-track error means.
8. What heading error means.
9. How Stanley feedback works.
10. Why curvature feedforward is useful.
11. Why feedforward alone cannot reject disturbances.
12. Why actuator dynamics matter.
13. Why command saturation matters.
14. How closed-loop feedback rejects disturbances.
15. Why speed-dependent lateral correction is used.
16. How reference speed may depend on curvature.
17. Which metrics evaluate trajectory tracking.
18. Why open-loop and closed-loop results differ.
19. Why low-level control must run continuously.
20. Why this stage follows trajectory planning.

---

# 24. Questions and Short Answers

## What is the input to the controller?

**Short answer:** Reference trajectory data and the current vehicle state.

## What is the output?

**Short answer:** Steering and acceleration commands.

## What controls speed?

**Short answer:** The longitudinal PID controller.

## What controls lateral position?

**Short answer:** The Stanley lateral controller.

## What is cross-track error?

**Short answer:** Signed perpendicular distance from the vehicle to the reference path.

## What is heading error?

**Short answer:** Difference between reference heading and vehicle heading.

## What does feedforward steering use?

**Short answer:** Reference-path curvature.

## What does feedback steering use?

**Short answer:** Measured heading and cross-track errors.

## Why combine feedforward and feedback?

**Short answer:** Feedforward predicts required steering, while feedback corrects remaining error.

## What does the proportional PID term do?

**Short answer:** Responds to the current speed error.

## What does the integral term do?

**Short answer:** Removes persistent steady-state speed error.

## What does the derivative term do?

**Short answer:** Reacts to the speed-error rate of change.

## Why use anti-windup?

**Short answer:** To stop integral buildup while the acceleration command is saturated.

## Why does actual steering lag the command?

**Short answer:** The steering actuator has finite response speed.

## Why does actual acceleration lag the command?

**Short answer:** The powertrain and brake actuators are not instantaneous.

## Does open-loop feedforward correct disturbances?

**Short answer:** No. It does not use measured tracking error.

## Does closed-loop control guarantee zero error?

**Short answer:** No. It reduces error but actuator limits, disturbances, and model mismatch remain.

## Why reduce desired speed in curves?

**Short answer:** Lower speed makes curved-path tracking safer and easier.

## Is this project a planner?

**Short answer:** No. It tracks a trajectory selected by a planner.

## Is this full vehicle dynamics?

**Short answer:** No. It uses an actuated kinematic bicycle model.

## What comes next?

**Short answer:** End-to-end integration of sensing, estimation, planning, and control.

---

# 25. Portfolio Roadmap

- [x] **Phase 1:** Kinematic bicycle model and open-loop motion
- [x] **Phase 2:** LiDAR, Camera, Radar, GPS, and IMU simulation
- [x] **Phase 3A:** LiDAR point-cloud perception and clustering
- [x] **Phase 3B:** LiDAR multi-object tracking
- [x] **Phase 3C:** LiDAR-radar multi-sensor object fusion
- [x] **Phase 4:** GPS-IMU localization and Extended Kalman Filter
- [x] **Phase 5A:** ACC, FCW, and AEB longitudinal ADAS
- [x] **Phase 5B:** Lane Departure Warning and Lane Keeping Assistance
- [x] **Phase 6A:** Global path planning
- [x] **Phase 6B:** Local trajectory planning and dynamic obstacle avoidance
- [x] **Phase 7:** Closed-loop longitudinal and lateral control
- [ ] **Phase 8:** End-to-end autonomous-driving scenario
- [ ] **Phase 9:** Dataset analysis and machine learning

---

<div align="center">

**Python · PID · Stanley Controller · Closed-Loop Control · Trajectory Tracking**

</div>
