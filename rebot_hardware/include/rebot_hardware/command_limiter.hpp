// Copyright 2026 reBot ros2_control contributors
// SPDX-License-Identifier: Apache-2.0
#ifndef REBOT_HARDWARE__COMMAND_LIMITER_HPP_
#define REBOT_HARDWARE__COMMAND_LIMITER_HPP_

#include <algorithm>
#include <limits>

namespace rebot_hardware
{

/// Per-joint safety limits applied to every position command before it goes
/// to the motor, whichever controller wrote it. 0 disables a limit.
struct CommandLimits
{
  double min_position{0.0};
  double max_position{0.0};
  /// Max change of the sent position command per second (joint units/s).
  double max_velocity{0.0};
  /// Max distance between the sent command and the measured position
  /// (joint units). Bounds the kp torque when the joint is blocked.
  double max_position_error{0.0};
  /// Same, for a command below the measured position (towards
  /// min_position, e.g. gripper closing). 0 = use max_position_error.
  double max_position_error_below{0.0};
};

/// Return the position command to send this cycle.
/// target: the controller's command; previous: the command sent last cycle;
/// measured: the joint position; dt: cycle time in seconds.
/// A jump in target becomes a ramp at max_velocity. The target is clamped to
/// [min_position, max_position]; the ramp and lag limits are applied last and
/// always win, so a joint that starts outside the range is brought back
/// slowly instead of with one step.
inline double limit_position_command(
  double target, double previous, double measured, double dt, const CommandLimits & l)
{
  double out = std::clamp(target, l.min_position, l.max_position);
  if (l.max_velocity > 0.0) {
    // Cap dt so one late cycle cannot release a large step.
    const double step = l.max_velocity * std::clamp(dt, 0.0, 0.05);
    out = std::clamp(out, previous - step, previous + step);
  }
  const double inf = std::numeric_limits<double>::infinity();
  const double above = l.max_position_error > 0.0 ? l.max_position_error : inf;
  const double below = l.max_position_error_below > 0.0 ? l.max_position_error_below : above;
  return std::clamp(out, measured - below, measured + above);
}

}  // namespace rebot_hardware

#endif  // REBOT_HARDWARE__COMMAND_LIMITER_HPP_
