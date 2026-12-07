# Virtual Hardware-in-the-Loop Co-Simulation for a 5-DOF Robotic Arm

A virtual hardware-in-the-loop (vHIL) platform that runs the **real STM32 joint-controller firmware** of a 5-DOF robotic arm inside emulated microcontrollers, and closes the loop against a physics-accurate digital twin in **NVIDIA Isaac Sim**. A **ROS 2 / MoveIt 2** control stack and a **PySide6** desktop GUI sit on top, so motion plans can be generated, executed and debugged end to end before anything is flashed to the physical robot.

Built during my Summer 2026 Undergraduate Research Internship at the Applied Mechatronics and Robotics Lab, Western University.

<!-- Screenshot suggestion: add docs/rviz_gui.png (RViz + Qt GUI) and docs/isaac_sim.png (arm in Isaac Sim) and uncomment:
![RViz and control GUI](docs/rviz_gui.png)
![Digital twin in Isaac Sim](docs/isaac_sim.png)
-->

## Why

Debugging motor-control firmware on a physical arm is slow and risky: a bad trajectory or a wrong encoder scale can drive a joint into a hard stop. This project lets the unmodified firmware run against a simulated arm, so control logic, communication protocols and telemetry can be validated in software first.

## Architecture

```
 ┌──────────────────────── ROS 2 ────────────────────────┐
 │  PySide6 GUI ──► /joint_commands ──► joint_command_    │
 │  (sliders, live       /system_commands  subscriber     │
 │   telemetry plots)                     (+ MoveIt 2     │
 │        ▲                                FollowJoint-   │
 │        │ /arm_current_data             Trajectory      │
 │  telemetry_publisher                   action server)  │
 └────────┼──────────────────────────────────┼───────────┘
          │ TCP (decoded telemetry frames)   │ TCP / UART commands
 ┌────────┴──────────────────────────────────▼───────────┐
 │  Renode: 5 × emulated STM32F407 boards (one per joint) │
 │  running the real joint firmware, UARTs bridged to TCP │
 └────────┬──────────────────────────────────▲───────────┘
          │ PWM / motor duty                 │ encoder feedback
 ┌────────▼──────────────────────────────────┴───────────┐
 │  NVIDIA Isaac Sim: physics-stepped digital twin of the │
 │  arm (URDF → USD), one TCP server per joint            │
 └────────────────────────────────────────────────────────┘
```

## Features

- **Motion planning and IK:** MoveIt 2 configuration for the arm, using the `pick_ik` solver, with an action server that turns planned trajectories into joint commands.
- **Custom ROS 2 interfaces:** `JointCommand`, `Telemetry` and `SystemCommand` messages that mirror the firmware's binary telemetry layout (joint angle, speed, acceleration, Hall-sensor flux and temperature, motor duty and current).
- **Desktop control GUI:** PySide6 app with per-joint sliders, gripper control and live telemetry charts. ROS runs on a background thread so the UI stays responsive.
- **Firmware emulation:** Renode platform and scripts that boot five STM32F407 joint controllers, expose their UARTs over TCP, and attach GDB servers for step-through debugging.
- **Co-simulation bridge:** Python helpers that stream PWM out of Renode into Isaac Sim and feed simulated encoder readings (with the firmware's CRC-16 framing) back into each board.
- **Digital twin:** URDF exported from the SolidWorks assembly, used for RViz, Gazebo and Isaac Sim.

## Tech stack

ROS 2 · MoveIt 2 · RViz2 · Python · C++ · PySide6 · NVIDIA Isaac Sim 5.1 · Renode · STM32 (Cortex-M4) · GDB · TCP/UART · URDF · Linux/Bash

## Repository layout

| Path | What it contains |
| --- | --- |
| `robot_control_platform/Robot_Control_Platform/src/` | ROS 2 workspace |
| `  robot_control/` | Joint-command subscriber and MoveIt trajectory action server, main launch file |
| `  robot_gui/` | PySide6 control and telemetry GUI |
| `  robot_driver/` | Telemetry publisher that decodes firmware frames into ROS messages |
| `  robot_msgs/` | Custom message definitions |
| `  robot_description/` | URDF, joint config and display/Gazebo launch files for the arm |
| `  movit_config/` | MoveIt 2 configuration (SRDF, controllers, kinematics, joint limits) |
| `  pick_ik/` | Vendored copy of [PickNikRobotics/pick_ik](https://github.com/PickNikRobotics/pick_ik) (BSD-3), not my work |
| `MRC_Robot/` | Isaac Sim co-simulation scripts and the original robot description |
| `USRI_2026/` | Renode board descriptions (`.repl`), launch scripts (`.resc`) and Renode/PWM bridge helpers |

## Getting started

### Prerequisites

- Ubuntu 22.04+ with ROS 2 and MoveIt 2 installed
- NVIDIA Isaac Sim 5.1 (for the digital twin)
- Renode (for firmware emulation) and `arm-none-eabi-gdb` (optional, for debugging)
- Python packages: `PySide6`, `numpy`

> The STM32 joint firmware itself belongs to the lab and is not included in this repository.

### 1. Build the ROS 2 workspace

```bash
cd robot_control_platform/Robot_Control_Platform
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

### 2. Launch the control stack (MoveIt, RViz, GUI, telemetry)

```bash
./start.sh
# or: ros2 launch robot_control robot_control.launch.py
```

### 3. Start the emulated controllers

```bash
cd USRI_2026
./start_sim.sh          # boots the Renode boards
```

### 4. Start the Isaac Sim digital twin

```bash
# from your Isaac Sim install directory
./python.sh /path/to/MRC_Robot/run_co_simulation.py
```

Several scripts still contain absolute paths from my development machine (for example `/home/josh/Documents/...`). Update them to match your setup.

## What I learned

- Lock-step timing between a physics engine and emulated microcontrollers, and why TCP buffering can silently add latency to a control loop.
- Packing and unpacking firmware telemetry with exact byte layouts and CRC checks.
- Integrating MoveIt 2 with a custom hardware interface through a `FollowJointTrajectory` action server.

## Author

**Joshua Ray** · Mechatronic Systems Engineering & Computer Science, Western University · [joshray.ca](https://joshray.ca) · [LinkedIn](https://www.linkedin.com/in/josh-ray-999557232)
