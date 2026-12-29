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
git clone https://github.com/ros-controls/foreman.git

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
ros2 launch rebot_description view_robot.launch.xml

# Mock control stack
ros2 launch rebot_bringup bringup_mock.launch.xml

# Mock MoveIt 2
ros2 launch rebot_moveit_config demo.launch.xml
```

### 2. Start the real arm on this PC (example with SocketCAN `can0`; for the serial bridge, use `serial_port:=/dev/ttyACM0` instead)
```bash
# Basic control stack
ros2 launch rebot_bringup bringup_mock.launch.xml \
  use_mock_hardware:=false can_interface:=can0

# Sequential self-test of the seven motors (move_duration:=3.0 is recommended for the first run)
ros2 launch rebot_bringup self_test.launch.xml \
  use_mock_hardware:=false can_interface:=can0 move_duration:=3.0

# MoveIt 2 planning and execution (use Plan to check that the motion is safe, then Execute)
ros2 launch rebot_moveit_config demo.launch.xml \
  use_mock_hardware:=false can_interface:=can0 use_rviz:=true
```

### 3. Start the real arm on the b»controlled box

`bringup_real.launch.xml` starts no controller manager. It uses `/b_controlled_box_cm` on the box.

1. Copy `rebot_bringup/config/ros2_control_controllers.yaml` to the folder `b-controlled-box` in the active configuration of the box. Copy it again after each change.
2. Start the launch file on the PC. `serial_port` and `can_interface` are the devices on the box:

```bash
ros2 launch rebot_bringup bringup_real.launch.xml serial_port:=/dev/ttyACM0
```

> ⚠️ Use this launch file only with the b»controlled box. The controller manager of the standard ros2_control switches on the motors as soon as it gets the robot description.

For the `ros2 control` commands in the next sections, add `-c /b_controlled_box_cm`.

### 4. Start the arm with a Foreman profile

The launch files do not switch on the motors. This also applies to the mock hardware. The controllers are loaded, but `inactive`. [Foreman](https://github.com/ros-controls/foreman) activates the hardware and the controllers when you request a profile:

```bash
# Switches on the motors (real arm)
ros2 service call /foreman/set_profile foreman_msgs/srv/SetProfile "{profile: 'mit_trajectory'}"
```

| Profile | Motors | Active arm controller |
|---|---|---|
| `inactive` | off | none, also no joint states |
| `hold` | on | none, the driver holds the position without gravity compensation: the arm can sink a few degrees |
| `mit_trajectory` | on | `mit_trajectory_controller` (also for MoveIt and the self-test) |
| `mit_joint` | on | `mit_joint_controller` |
| `gravity_compensation` | on | `gravity_compensation_controller` (hand guiding) |
| `joint_impedance` | on | `joint_impedance_controller` |
| `teleop_stream` | on | `teleop_stream_controller` |

Request another profile to switch the controller. `/foreman/status` shows the current profile and the errors.

After a hardware error, request the profile again. The first answer can still show the old error. On Lyrical, Foreman does not notice the hardware error. Run this command first (the motors stay off):

```bash
ros2 control set_hardware_component_state ReBotB601DM unconfigured
```

> ⚠️ The motors do not hold the arm in the profile `inactive`, after a hardware error or without power. Assume that the arm falls: move it to a rest position or support it first. Use `hold` for a pause.

> ⚠️ The self-test waits 60 s for the profile `mit_trajectory`. The arm starts to move as soon as the controllers are active.

### 5. Start the arm without Foreman
```bash
ros2 control set_hardware_component_state ReBotB601DM active
ros2 control switch_controllers \
  --activate joint_state_broadcaster mit_trajectory_controller gripper_controller

# Show the states of all controllers
ros2 control list_controllers
```

## Documentation

- [Controller architecture design](docs/controllers_design.md)
- [Damiao motor protocol and joint mapping](docs/damiao_protocol_notes.md)

## License

[Apache License 2.0](LICENSE)
