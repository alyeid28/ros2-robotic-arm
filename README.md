# ROS 2 Robotic Arm Project

This repository contains two ROS 2 robotic arm laboratory projects developed using ROS 2 Humble, Ubuntu 22.04, and Gazebo.

## Repository Structure

```text
ros2-robotic-arm/
├── Lab2/
│   └── robotic_arm_ws/
│       └── src/
│           ├── robotic_arm_control/
│           └── robotic_arm_description/
│
├── Lab3/
│   └── robotic_arm_ws_lab3/
│       └── src/
│           ├── robotic_arm_control/
│           ├── robotic_arm_description/
│           └── robotic_arm_interfaces/
│
├── .gitignore
└── README.md
```

## Lab 2 — Robotic Arm Control

Includes the robotic arm description, simulation, ROS 2 control configuration, kinematics, and control programs developed in the previous laboratory.

## Lab 3 — Autonomous Pick and Place

Extends the previous robotic arm project with:

- Forward Kinematics (FK).
- Inverse Kinematics (IK).
- Joint-limit checking.
- Custom ROS 2 PickAndPlace action interface.
- Python action server.
- Four-stage pick-and-place sequence.
- End-effector distance feedback in millimeters.
- Gazebo simulation and joint trajectory control.
- Logical gripper open/close feedback.

### Action Interface

Action name:

`/pick_and_place`

Goal:
- `pick_pose`
- `drop_pose`

Result:
- `success`

Feedback:
- `distance`
- `status`
- `status_name`

### Feedback Statuses

| Status | Description |
|---|---|
| 0 | MOVING_TO_PICK |
| 1 | GRIPPER_CLOSED |
| 2 | MOVING_TO_DROP |
| 3 | GRIPPER_OPENED |

## Requirements

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Fortress / Ignition Gazebo
- Python 3
- Xacro
- ros2_control

## Notes

The Lab 3 simulation uses the four-joint robotic arm from Lab 2. Gripper operation is represented logically through action feedback; no physical gripper is included in the simulation.
