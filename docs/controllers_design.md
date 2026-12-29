# Controller architecture design (`rebot_controllers`)

## 1. Hardware command interfaces and NaN safety semantics

Each joint exports the full Damiao MIT five-value command tuple. When an interface is `NaN` (not written, or its controller is inactive), the hardware layer uses a safe default value. When a controller is deactivated, `ReBotSystemHardware::perform_command_mode_switch()` resets all released interfaces to `NaN`, so that the switch causes no torque jump:

| Interface | Meaning | Behavior for `NaN` |
| :--- | :--- | :--- |
| `<joint>/position` | Target position `p_des` (rad / m) | Hold the last sent position (the measured position if `kp=0`) |
| `<joint>/velocity` | Target velocity `v_des` (rad/s) | `0` |
| `<joint>/kp` | Position stiffness `[0, 500]` | Default `kp` from the URDF |
| `<joint>/kd` | Velocity damping `[0, 5]` | Default `kd` from the URDF |
| `<joint>/effort` | Feed-forward torque `t_ff` (N·m) | `0` |

The hardware `write()` clamps the joint-space position, velocity and torque, and `kp/kd`, to their software limits.

### Diagnostic state interfaces

The driver adds these state interfaces to each joint. They are not in the URDF:

| Interface | Meaning |
| :--- | :--- |
| `<joint>/mos_temperature` | MOSFET temperature (°C) |
| `<joint>/rotor_temperature` | Motor coil temperature (°C) |
| `<joint>/fault_code` | Motor status code. `0x0` is disabled, `0x1` is enabled, `0x8` or higher is a fault (see [Damiao motor protocol](damiao_protocol_notes.md)) |
| `<joint>/missed_replies` | Write cycles since the last motor feedback |

- `joint_state_broadcaster` publishes them on `/dynamic_joint_states`.
- The temperatures and `fault_code` are `NaN` until the first feedback.
- They are not available with mock hardware or in Gazebo.
- Do not declare them in the URDF. The driver then stops with an error at startup.

---

## 2. Controller list

The 5 custom arm controllers below each claim the full MIT tuple of `joint1` to `joint6`. They are mutually exclusive: only 1 can be active at a time. They are compatible with the always-active `joint_state_broadcaster` and `gripper_controller`. You can also switch to the official `joint_trajectory_controller` at any time:

| Controller | Base class | Input | Control law and features |
| :--- | :--- | :--- | :--- |
| `MitTrajectoryController` (default) | `ControllerInterface` | Action `~/follow_joint_trajectory` | Quintic Hermite spline (falls back to cubic / linear when acceleration / velocity is missing) + KDL gravity feed-forward `g(q)` + path / goal tolerance checks; connects directly to MoveIt 2 |
| `GravityCompensationController` | `ControllerInterface` | None (internal KDL `g(q)`) | `kp=0, kd=kd_damping, t_ff=clamp(s·g(q))` for zero-gravity hand guiding; publishes `~/gravity_torques` in real time |
| `JointImpedanceController` | `ChainableControllerInterface` | Reference interface `<ctrl>/<joint>/position` or topic `~/reference` | Two modes: `onboard` (MIT loop on the motor + gravity feed-forward, recommended) and `software` (100 Hz torque loop in software) |
| `TeleopStreamController` | `ControllerInterface` | Topic `~/commands` (`Float64MultiArray`) | Double-integrator smoothing with velocity / acceleration limits; after a command timeout, it latches the current position and increases the `kd` damping for protection |
| `MitJointController` | `ControllerInterface` | Topic `~/commands` (`rebot_msgs/MitJointCommand`) | Passthrough of the Damiao MIT tuple, for low-level tests and custom outer loops |

> **Gravity feed-forward (KDL)**: based on `kdl_parser` + `KDL::ChainDynParam::JntToGravity`. The default chain is `base_link -> gripper_link` (includes the mass of the gripper body). The parameters `payload_mass` / `payload_com` compensate an additional load at the end effector.

---

## 3. Real-time and safety conventions

- **Allocation-free real-time loop**: `update()` does no dynamic memory allocation and does not block on locks. Non-RT callbacks pass commands through `realtime_tools::RealtimeThreadSafeBox`, states are published with `RealtimePublisher`, and parameters are updated at runtime with `generate_parameter_library`.
- **Smooth activation / deactivation**: `on_activate()` initializes the references from the current joint states to prevent jumps. `on_deactivate()` and the hardware `perform_command_mode_switch()` both reset the released interfaces to `NaN` (double protection).
