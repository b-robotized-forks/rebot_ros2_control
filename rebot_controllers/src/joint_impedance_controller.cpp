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

#include "rebot_controllers/joint_impedance_controller.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

namespace rebot_controllers
{

controller_interface::CallbackReturn JointImpedanceController::on_init()
{
  try {
    param_listener_ = std::make_shared<joint_impedance_controller::ParamListener>(get_node());
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Exception during init: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::InterfaceConfiguration
JointImpedanceController::command_interface_configuration() const
{
  // Full tuple: onboard mode writes q_ref into the position interface.
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
    mit_command_interface_names(params_.joints)};
}

controller_interface::InterfaceConfiguration
JointImpedanceController::state_interface_configuration() const
{
  return {controller_interface::interface_configuration_type::INDIVIDUAL,
    pos_vel_state_interface_names(params_.joints)};
}

controller_interface::CallbackReturn JointImpedanceController::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  params_ = param_listener_->get_params();
  const size_t n = params_.joints.size();
  if (n == 0) {
    RCLCPP_ERROR(get_node()->get_logger(), "'joints' parameter is empty");
    return controller_interface::CallbackReturn::ERROR;
  }
  command_handles_.reserve(n);
  state_handles_.reserve(n);
  if (params_.stiffness.size() != n || params_.damping.size() != n) {
    RCLCPP_ERROR(
      get_node()->get_logger(), "'stiffness' and 'damping' must have one entry per joint");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (params_.mode != "onboard" && params_.mode != "software") {
    RCLCPP_ERROR(get_node()->get_logger(), "'mode' must be 'onboard' or 'software'");
    return controller_interface::CallbackReturn::ERROR;
  }
  software_mode_ = params_.mode == "software";
  if (!software_mode_) {
    for (size_t i = 0; i < n; ++i) {
      if (params_.stiffness[i] > 500.0 || params_.damping[i] > 5.0) {
        RCLCPP_ERROR(
          get_node()->get_logger(),
          "onboard mode: stiffness <= 500 and damping <= 5 required (MIT encoding range); "
          "use mode 'software' for higher gains");
        return controller_interface::CallbackReturn::ERROR;
      }
    }
  }
  if (params_.rated_torques.size() != n) {
    RCLCPP_ERROR(get_node()->get_logger(), "'rated_torques' must have one entry per joint");
    return controller_interface::CallbackReturn::ERROR;
  }

  use_gravity_ff_ = params_.use_gravity_ff;
  if (use_gravity_ff_) {
    std::string urdf = params_.robot_description;
    if (urdf.empty()) {urdf = get_robot_description();}
    std::array<double, 3> payload_com{0.0, 0.0, 0.0};
    if (params_.payload_com.size() == 3) {
      payload_com = {params_.payload_com[0], params_.payload_com[1], params_.payload_com[2]};
    }
    std::string error;
    if (urdf.empty() ||
      !gravity_.init(
        urdf, params_.base_link, params_.tip_link, params_.joints, error,
        params_.payload_mass, payload_com))
    {
      RCLCPP_ERROR(
        get_node()->get_logger(), "Gravity feed-forward unavailable (%s); disabling it.",
        urdf.empty() ? "no URDF" : error.c_str());
      use_gravity_ff_ = false;
    }
  }

  q_ref_.assign(n, kNaN);
  q_.assign(n, 0.0);
  qd_.assign(n, 0.0);
  g_tau_.assign(n, 0.0);

  reference_sub_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
    "~/reference", rclcpp::SystemDefaultsQoS(),
    [this](const std_msgs::msg::Float64MultiArray & msg) {
      if (msg.data.size() != params_.joints.size()) {return;}
      reference_box_.set(msg.data);
    });

  return controller_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::CommandInterface::SharedPtr>
JointImpedanceController::on_export_reference_interfaces_list()
{
  std::vector<hardware_interface::CommandInterface::SharedPtr> interfaces;
  interfaces.reserve(params_.joints.size());
  for (const auto & joint : params_.joints) {
    interfaces.push_back(
      std::make_shared<hardware_interface::CommandInterface>(
        get_node()->get_name(), joint + "/" + hardware_interface::HW_IF_POSITION));
  }
  return interfaces;
}

controller_interface::CallbackReturn JointImpedanceController::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!command_handles_.assign(command_interfaces_, params_.joints) ||
    !state_handles_.assign(state_interfaces_, params_.joints))
  {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to order command/state interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  if (!read_values(state_handles_.position, q_) || !read_values(state_handles_.velocity, qd_)) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to read the joint states");
    return controller_interface::CallbackReturn::ERROR;
  }
  // Reference = current position at activation (no jump).
  for (size_t i = 0; i < params_.joints.size(); ++i) {
    q_ref_[i] = q_[i];
    if (!ordered_exported_reference_interfaces_[i]->set_value(q_[i])) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to set the initial references");
      return controller_interface::CallbackReturn::ERROR;
    }
  }
  reference_box_.set(std::vector<double>{});
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn JointImpedanceController::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  command_handles_.write_safe_defaults();
  command_handles_.release();
  state_handles_.release();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type JointImpedanceController::update_reference_from_subscribers(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Not chained: take the latest topic reference (if any).
  // If a lock is taken, the last reference stays in use.
  reference_box_.try_get(
    [this](const std::vector<double> & reference) {
      for (size_t i = 0; i < reference.size(); ++i) {
        std::ignore = ordered_exported_reference_interfaces_[i]->set_value(reference[i]);
      }
    });
  return controller_interface::return_type::OK;
}

controller_interface::return_type JointImpedanceController::update_and_write_commands(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (param_listener_->is_old(params_)) {
    params_ = param_listener_->get_params();
  }
  const size_t n = params_.joints.size();

  read_values(state_handles_.position, q_);
  read_values(state_handles_.velocity, qd_);
  if (use_gravity_ff_) {gravity_.compute(q_, g_tau_);}

  for (size_t i = 0; i < n; ++i) {
    q_ref_[i] = ordered_exported_reference_interfaces_[i]->get_optional().value_or(q_ref_[i]);
    const double q_ref = std::isnan(q_ref_[i]) ? q_[i] : q_ref_[i];
    const double limit = params_.torque_limit_ratio * params_.rated_torques[i];
    const double g = use_gravity_ff_ ? g_tau_[i] : 0.0;

    if (software_mode_) {
      // tau = K (q_ref - q) + D (0 - qd) + g(q), closed at the update rate.
      const double tau = std::clamp(
        params_.stiffness[i] * (q_ref - q_[i]) - params_.damping[i] * qd_[i] + g,
        -limit, limit);
      command_handles_.write(i, q_[i], 0.0, 0.0, 0.0, tau);
    } else {
      // Onboard: the motor's MIT loop closes the impedance at current-loop
      // rate; software only supplies the gravity feed-forward.
      command_handles_.write(
        i, q_ref, 0.0, params_.stiffness[i], params_.damping[i], std::clamp(g, -limit, limit));
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace rebot_controllers

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
  rebot_controllers::JointImpedanceController, controller_interface::ChainableControllerInterface)
