# reBot ROS 2 Control

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Lyrical-blue?logo=ros)](https://docs.ros.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-green.svg)](LICENSE)
[![ros2_control](https://img.shields.io/badge/framework-ros2__control-orange)](https://control.ros.org/)

Driver and control stack for the **Seeed Studio reBot Arm B601-DM** (6-DOF arm with Damiao motors and a parallel gripper), based on the official `ros2_control` framework. It supports **SocketCAN (for example PCAN-USB)** and a **USB-CAN serial bridge**, mock simulation, MoveIt 2, a self-test, zero-gravity teaching, impedance control and teleoperation.

## Repository structure

```text
rebot_msgs/           Custom messages (MitJointCommand)
rebot_description/    URDF / Xacro model, STL meshes, RViz and preview launch file
rebot_hardware/       Damiao CAN protocol, SocketCAN / serial bridge drivers and ros2_control hardware plugin
rebot_controllers/    MIT trajectory, zero-gravity, impedance, teleoperation and passthrough controllers, with unit tests
rebot_bringup/        Top-level launch files, controller parameters and seven-motor self-test script
rebot_moveit_config/  MoveIt 2 configuration and demo launch file
```

## Installation and build

Supported platforms: **Ubuntu 24.04 + ROS 2 Jazzy** and **Ubuntu 26.04 + ROS 2 Lyrical**:

```bash
source /opt/ros/jazzy/setup.bash   # or: /opt/ros/lyrical/setup.bash
mkdir -p ~/rebot_ws/src && cd ~/rebot_ws/src
git clone https://github.com/Eaglewzw/rebot_ros2_control.git

cd ~/rebot_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run the unit tests: `colcon test --event-handlers console_direct+ && colcon test-result --verbose`

## Hardware setup (real arm)

- **SocketCAN (PCAN-USB, CANable, etc.)**: start `can0` at 1 Mbps
  ```bash
  sudo ip link set can0 up type can bitrate 1000000
  ```
- **Damiao USB-CAN serial bridge (`/dev/ttyACM0`)**: set the serial port permissions
  ```bash
  sudo usermod -aG dialout $USER   # takes effect after the next login
  sudo apt remove brltty           # prevents brltty from using ttyACM
  ```

> ⚠️ **Safety**: Before you run the real arm, fix the base, clear the workspace and make sure that the physical emergency stop works. Stop all other processes that use the CAN interface or the serial port (for example `motorbridge-gateway`).

## Quick start

### 1. URDF model preview / mock simulation
```bash
# Preview the URDF model only
ros2 launch rebot_description view_robot.launch.py

# Mock control stack
ros2 launch rebot_bringup bringup.launch.py

# Mock MoveIt 2
ros2 launch rebot_moveit_config demo.launch.py
```

### 2. Start the real arm (example with SocketCAN `can0`; for the serial bridge, use `serial_port:=/dev/ttyACM0` instead)
```bash
# Basic control stack
ros2 launch rebot_bringup bringup.launch.py \
  use_mock_hardware:=false can_interface:=can0

# Sequential self-test of the seven motors (move_duration:=3.0 is recommended for the first run)
ros2 launch rebot_bringup self_test.launch.py \
  use_mock_hardware:=false can_interface:=can0 move_duration:=3.0

# MoveIt 2 planning and execution (use Plan to check that the motion is safe, then Execute)
ros2 launch rebot_moveit_config demo.launch.py \
  use_mock_hardware:=false can_interface:=can0 use_rviz:=true
```

### 3. Activate the hardware and the controllers

The launch files do not switch on the motors. This also applies to the mock hardware. The controllers are loaded, but `inactive`. Activate the hardware first, then the controllers:

```bash
# Switches on the motors (real arm)
ros2 control set_hardware_component_state ReBotB601DM active

ros2 control switch_controllers \
  --activate joint_state_broadcaster mit_trajectory_controller gripper_controller
```

Use the same commands to start again after a hardware error.

> ⚠️ The self-test waits 60 s for these commands. The arm starts to move as soon as the controllers are active.

### 4. Switch controllers at runtime
```bash
# Show the states of all controllers
ros2 control list_controllers

# Switch to zero-gravity hand guiding
ros2 control switch_controllers \
  --deactivate mit_trajectory_controller \
  --activate gravity_compensation_controller
```

## Documentation

- [Controller architecture design](docs/controllers_design.md)
- [Damiao motor protocol and joint mapping](docs/damiao_protocol_notes.md)

## License

[Apache License 2.0](LICENSE)
