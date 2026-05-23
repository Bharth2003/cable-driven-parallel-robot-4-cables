# 4-Cable Driven Parallel Robot

Simulation, firmware, and ROS2 control stack for a **cable-driven parallel robot (CDPR)** with 4 cables. The robot positions an end-effector platform by independently controlling four cables via Dynamixel servo motors, with a stepper motor gripper for pick-and-place operations.

## Overview

- **Simulation**: MuJoCo physics simulation with PD controller tracking 5-DOF (x, y, z, pitch, roll) target trajectories.
- **Firmware** (Arduino/OpenCR): Real-time inverse kinematics (IK), 6-DOF wrench balance solver, current-based position control, home calibration, friction identification, and weight estimation. Controls 4× Dynamixel XM430-W210-T motors.
- **ROS2 Nodes**: IK node subscribing to `/target_pose`, keyboard teleoperation node, RViz visualization markers.

## Repository Structure

```
├── kinematics.py              # Python inverse kinematics library
├── generator.py               # MuJoCo XML model generator
├── mujoco_runner.py           # MuJoCo simulation with PD controller
├── runner2.py                 # Simple MuJoCo simulation (WIP)
├── node.py                    # ROS2 IK node
├── teleop_node.py             # ROS2 keyboard teleoperation
├── cable_robot.xml            # MuJoCo model (auto-generated)
│
├── arduino_all/               # Unified OpenCR firmware (recommended)
│   ├── cdpr_controller/       # Standalone CDPR controller (no gripper)
│   ├── gripper/               # Stepper gripper standalone firmware
│   └── main/                  # Unified CDPR + gripper firmware
│       ├── main.ino           # Entry point & serial command parser
│       ├── config.h           # All tunable parameters
│       ├── cdpr_kinematics.*  # Inverse kinematics & 6-DOF wrench solver
│       ├── cdpr_motors.*      # Dynamixel motor control & calibration
│       └── gripper.*          # Non-blocking stepper gripper
│
├── arduino_ik/                # Legacy v1 firmware
└── stepper_motor/test/        # Legacy stepper test sketch
```

## Firmware (Arduino/OpenCR)

The v2.0 firmware (`arduino_all/main/`) features:

- **Inverse Kinematics**: Converts 5-DOF pose to per-cable lengths and motor steps.
- **6-DOF Wrench Solver**: Least-squares optimization with Tikhonov regularization to compute optimal cable tensions minimizing end-effector tilt.
- **Current-Based Position Control**: Dynamixel Mode 5 with tension feedforward for precise cable force management.
- **Calibration Routines**: Home calibration (pause-at-contact), friction identification ramp, and weight estimation from motor currents.
- **Non-blocking Gripper**: Stepper motor with trapezoidal acceleration profile and EEPROM position storage.
- **Serial Protocol**: Pose commands (`x,y,z,pitch,yaw`), gripper open/close, calibration triggers.

### Hardware Requirements

- OpenCR 1.0 microcontroller
- 4× Dynamixel XM430-W210-T motors
- Stepper motor + driver (for gripper)
- Power supply for motors

## Simulation (MuJoCo)

```bash
python mujoco_runner.py
```

Launches a real-time MuJoCo viewer with a PD controller that tracks a circular + oscillating 5-DOF trajectory. Cable forces are visualized via spatial tendons.

## ROS2

### Build & Run

```bash
cd <workspace>
colcon build --symlink-install
source install/setup.zsh  # or setup.bash

# Start IK node
ros2 run cable_robot_kinematics ik_node

# Start teleop node (separate terminal)
ros2 run cable_robot_kinematics teleop_node

# Visualize in RViz
rviz2
```

### Topics

| Topic | Type | Description |
|---|---|---|
| `/target_pose` | `geometry_msgs/Pose` | Desired end-effector pose |
| `/tf` | `tf2_msgs/TFMessage` | Transform from `base_link` to `end_effector` |
| `/visualization_markers` | `visualization_msgs/MarkerArray` | RViz markers (platform, cables) |

## Architecture

```
                        ┌─────────────────────┐
                        │   Teleop Node (ROS)  │
                        │  (keyboard control)  │
                        └─────────┬───────────┘
                                  │ /target_pose
                                  ▼
┌──────────────────────────────────────────────────┐
│              IK Node (ROS) / Python               │
│    Subscribes to /target_pose                    │
│    Computes IK (kinematics.py)                   │
│    Broadcasts TF + RViz markers                  │
└──────────────────────┬───────────────────────────┘
                       │ serial commands
                       ▼
┌──────────────────────────────────────────────────┐
│         OpenCR Firmware (arduino_all/main/)       │
│  Serial parser → IK → Wrench solver → Dynamixel  │
│  Current-based position control + gripper state   │
└──────────────────────────────────────────────────┘
                       │
                       ▼
┌──────────────────────────────────────────────────┐
│         4× Dynamixel XM430-W210-T Motors          │
│         + Stepper Gripper                         │
└──────────────────────────────────────────────────┘
```

## License

MIT
