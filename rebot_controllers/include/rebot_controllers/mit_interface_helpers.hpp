// Copyright 2026 reBot ros2_control contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef REBOT_CONTROLLERS__MIT_INTERFACE_HELPERS_HPP_
#define REBOT_CONTROLLERS__MIT_INTERFACE_HELPERS_HPP_

/// \file mit_interface_helpers.hpp
/// \brief Shared handling of the per-joint Damiao MIT command tuple
///        (position / velocity / kp / kd / effort) exported by
///        rebot_hardware, plus the NaN "not set" sentinel convention.

#include <functional>
#include <limits>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

#include "controller_interface/helpers.hpp"
#include "hardware_interface/loaned_command_interface.hpp"
#include "hardware_interface/loaned_state_interface.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"

namespace rebot_controllers
{

constexpr char HW_IF_KP[] = "kp";
constexpr char HW_IF_KD[] = "kd";

constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

/// Command-interface name list for the MIT tuple, in claim order. With
/// `with_position_velocity` false only kp/kd/effort are claimed (pure
/// torque-mode controllers such as gravity compensation).
inline std::vector<std::string> mit_command_interface_names(
  const std::vector<std::string> & joints, bool with_position_velocity = true)
{
  std::vector<std::string> names;
  names.reserve(joints.size() * (with_position_velocity ? 5 : 3));
  for (const auto & joint : joints) {
    if (with_position_velocity) {
      names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
      names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
    }
    names.push_back(joint + "/" + HW_IF_KP);
    names.push_back(joint + "/" + HW_IF_KD);
    names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return names;
}

/// Per-type ordered references into a controller's command_interfaces_.
struct MitCommandHandles
{
  using CmdRef = std::reference_wrapper<hardware_interface::LoanedCommandInterface>;

  std::vector<CmdRef> position;
  std::vector<CmdRef> velocity;
  std::vector<CmdRef> kp;
  std::vector<CmdRef> kd;
  std::vector<CmdRef> effort;

  /// Call in on_configure(): get_ordered_interfaces() needs the reserved memory.
  void reserve(size_t joint_count)
  {
    position.reserve(joint_count);
    velocity.reserve(joint_count);
    kp.reserve(joint_count);
    kd.reserve(joint_count);
    effort.reserve(joint_count);
  }

  bool assign(
    std::vector<hardware_interface::LoanedCommandInterface> & command_interfaces,
    const std::vector<std::string> & joints, bool with_position_velocity = true)
  {
    release();
    bool ok = true;
    if (with_position_velocity) {
      ok = controller_interface::get_ordered_interfaces(
        command_interfaces, joints, hardware_interface::HW_IF_POSITION, position) &&
        controller_interface::get_ordered_interfaces(
        command_interfaces, joints, hardware_interface::HW_IF_VELOCITY, velocity);
    }
    return ok &&
           controller_interface::get_ordered_interfaces(
      command_interfaces, joints, HW_IF_KP, kp) &&
           controller_interface::get_ordered_interfaces(
      command_interfaces, joints, HW_IF_KD, kd) &&
           controller_interface::get_ordered_interfaces(
      command_interfaces, joints, hardware_interface::HW_IF_EFFORT, effort);
  }

  void release()
  {
    position.clear();
    velocity.clear();
    kp.clear();
    kd.clear();
    effort.clear();
  }

  /// Write the 5 command values of one joint.
  void write(
    size_t joint, double position_ref, double velocity_ref, double kp_ref, double kd_ref,
    double effort_ref)
  {
    write_value(position[joint], position_ref);
    write_value(velocity[joint], velocity_ref);
    write_value(kp[joint], kp_ref);
    write_value(kd[joint], kd_ref);
    write_value(effort[joint], effort_ref);
  }

  /// Write the NaN sentinel everywhere: the hardware falls back to
  /// "hold position with URDF-default gains, zero feed-forward". Called on
  /// deactivation so controller switching is torque-jump free.
  void write_safe_defaults()
  {
    for (size_t i = 0; i < position.size(); ++i) {write(i, kNaN, kNaN, kNaN, kNaN, kNaN);}
  }

private:
  /// If the write fails, the interface keeps its last value. The loaned interface counts the
  /// failures and prints them when it is released.
  static void write_value(CmdRef & handle, double value)
  {
    std::ignore = handle.get().set_value(value);
  }
};

/// Ordered position/velocity/effort state handles.
struct JointStateHandles
{
  using StateRef = std::reference_wrapper<hardware_interface::LoanedStateInterface>;

  std::vector<StateRef> position;
  std::vector<StateRef> velocity;
  std::vector<StateRef> effort;

  /// Call in on_configure(): get_ordered_interfaces() needs the reserved memory.
  void reserve(size_t joint_count)
  {
    position.reserve(joint_count);
    velocity.reserve(joint_count);
    effort.reserve(joint_count);
  }

  bool assign(
    std::vector<hardware_interface::LoanedStateInterface> & state_interfaces,
    const std::vector<std::string> & joints)
  {
    position.clear();
    velocity.clear();
    effort.clear();
    return controller_interface::get_ordered_interfaces(
      state_interfaces, joints, hardware_interface::HW_IF_POSITION, position) &&
           controller_interface::get_ordered_interfaces(
      state_interfaces, joints, hardware_interface::HW_IF_VELOCITY, velocity) &&
           controller_interface::get_ordered_interfaces(
      state_interfaces, joints, hardware_interface::HW_IF_EFFORT, effort);
  }

  void release()
  {
    position.clear();
    velocity.clear();
    effort.clear();
  }
};

/// Read one state value per joint. A value that cannot be read keeps its last value.
/// Returns true when all values were read.
inline bool read_values(
  const std::vector<JointStateHandles::StateRef> & handles, std::vector<double> & values)
{
  bool all_read = true;
  for (size_t i = 0; i < handles.size(); ++i) {
    const std::optional<double> value = handles[i].get().get_optional();
    if (value.has_value()) {
      values[i] = value.value();
    } else {
      all_read = false;
    }
  }
  return all_read;
}

/// State-interface name list (position + velocity + effort).
inline std::vector<std::string> pos_vel_state_interface_names(
  const std::vector<std::string> & joints)
{
  std::vector<std::string> names;
  names.reserve(joints.size() * 3);
  for (const auto & joint : joints) {
    names.push_back(joint + "/" + hardware_interface::HW_IF_POSITION);
    names.push_back(joint + "/" + hardware_interface::HW_IF_VELOCITY);
    names.push_back(joint + "/" + hardware_interface::HW_IF_EFFORT);
  }
  return names;
}

}  // namespace rebot_controllers

#endif  // REBOT_CONTROLLERS__MIT_INTERFACE_HELPERS_HPP_
