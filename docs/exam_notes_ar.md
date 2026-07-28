# شرح مشروع Closed-Loop Vehicle Control بالعربي

## الفكرة

Planner تختار Trajectory.

Controller تحسب Steering وAcceleration حتى السيارة تتبعها.

## Longitudinal Controller

PID تستخدم Speed Error:

desired speed - actual speed

وتنتج Acceleration Command.

## Lateral Controller

Stanley تستخدم:

- Cross-Track Error
- Heading Error
- Reference Curvature

وتنتج Steering Command.

## Feedforward

تستخدم Curvature وتتوقع Steering المطلوبة.

## Feedback

تستخدم Error الحالي وتصححه باستمرار.

## Actuator Dynamics

Actual Steering وActual Acceleration لا تصل إلى Command فورًا.

## Disturbances

المشروع يضيف:

- Lateral disturbance
- Yaw-rate disturbance
- Longitudinal disturbance

## مقارنة

Open Loop لا تصحح Error.

Closed Loop تقيس Error وتصححها كل Sample.

## التالي

End-to-End integration يجمع Perception وLocalization وPlanning وControl.
