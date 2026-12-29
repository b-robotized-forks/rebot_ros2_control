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

#include "rebot_hardware/rebot_system.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rebot_hardware
{

namespace
{

constexpr size_t kMaxRxFramesPerCycle = 64;

constexpr std::chrono::milliseconds kDisableTimeout{50};
constexpr std::chrono::milliseconds kDisableRetryPeriod{10};
constexpr std::chrono::milliseconds kWorkerPollPeriod{10};
constexpr std::chrono::seconds kWorkerTimeout{10};

/// Fetch a parameter from a map, returning `fallback` when absent.
double param_or(
  const std::unordered_map<std::string, std::string> & params, const std::string & key,
  double fallback)
{
  const auto it = params.find(key);
  return it == params.end() ? fallback : std::stod(it->second);
}

/// NaN means "not set": use the fallback.
double value_or(double value, double fallback)
{
  return std::isnan(value) ? fallback : value;
}

}  // namespace

ReBotSystemHardware::~ReBotSystemHardware()
{
  // The worker finishes an open request, then stops.
  {
    std::lock_guard<std::mutex> lock(worker_mutex_);
    worker_stop_ = true;
  }
  worker_cv_.notify_all();
  if (worker_.joinable()) {worker_.join();}

  // Safety net for unclean shutdown (e.g. Ctrl+C without lifecycle
  // transitions): make sure no motor is left holding torque.
  disable_all_motors();
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params)
{
  if (SystemInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  try {
    const auto & hw_params = info_.hardware_parameters;
    transport_type_ = hw_params.count("transport") ? hw_params.at("transport") : "auto";
    can_interface_ = hw_params.count("can_interface") ? hw_params.at("can_interface") : "";
    serial_port_ = hw_params.count("serial_port") ? hw_params.at("serial_port") : "/dev/ttyACM0";
    baud_rate_ = static_cast<int>(
      param_or(hw_params, "baud_rate", SerialCanBridge::kDefaultBaudRate));
    comm_error_threshold_ =
      static_cast<unsigned int>(param_or(hw_params, "comm_error_threshold", 10.0));
    activate_timeout_ms_ = static_cast<int>(param_or(hw_params, "activate_timeout_ms", 100.0));
    enable_retries_ = static_cast<int>(param_or(hw_params, "enable_retries", 5.0));
  } catch (const std::exception & e) {
    RCLCPP_FATAL(logger_, "Invalid hardware parameter: %s", e.what());
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (transport_type_ != "auto" && transport_type_ != "serial" && transport_type_ != "socketcan") {
    RCLCPP_FATAL(
      logger_, "Invalid transport '%s' (expected 'auto', 'serial', or 'socketcan').",
      transport_type_.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }

  const size_t n = info_.joints.size();
  joints_.resize(n);
  interface_names_.clear();
  for (const auto & joint : info_.joints) {
    const std::string prefix = joint.name + "/";
    InterfaceNames names;
    names.position = prefix + hardware_interface::HW_IF_POSITION;
    names.velocity = prefix + hardware_interface::HW_IF_VELOCITY;
    names.effort = prefix + hardware_interface::HW_IF_EFFORT;
    names.kp = prefix + HW_IF_KP;
    names.kd = prefix + HW_IF_KD;
    names.mos_temperature = prefix + HW_IF_MOS_TEMPERATURE;
    names.rotor_temperature = prefix + HW_IF_ROTOR_TEMPERATURE;
    names.fault_code = prefix + HW_IF_FAULT_CODE;
    names.missed_replies = prefix + HW_IF_MISSED_REPLIES;
    interface_names_.push_back(names);
  }
  last_position_command_.assign(n, 0.0);
  missed_replies_.assign(n, 0);

  for (size_t i = 0; i < n; ++i) {
    const auto & joint = info_.joints[i];
    JointConfig & cfg = joints_[i];

    // Interface sanity checks, following ros2_control_demos example_1 style.
    // Full Damiao MIT tuple, in this fixed order.
    const std::array<const char *, 5> expected_cmd = {
      hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY, HW_IF_KP, HW_IF_KD,
      hardware_interface::HW_IF_EFFORT};
    bool cmd_ok = joint.command_interfaces.size() == expected_cmd.size();
    for (size_t c = 0; cmd_ok && c < expected_cmd.size(); ++c) {
      cmd_ok = joint.command_interfaces[c].name == expected_cmd[c];
    }
    if (!cmd_ok) {
      RCLCPP_FATAL(
        logger_,
        "Joint '%s' must have exactly the command interfaces "
        "position/velocity/kp/kd/effort (in this order).",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }
    const auto has_state_if = [&joint](const char * name) {
        return std::any_of(
          joint.state_interfaces.begin(), joint.state_interfaces.end(),
          [name](const hardware_interface::InterfaceInfo & iface) {return iface.name == name;});
      };
    const bool state_ok = joint.state_interfaces.size() == 3 &&
      has_state_if(hardware_interface::HW_IF_POSITION) &&
      has_state_if(hardware_interface::HW_IF_VELOCITY) &&
      has_state_if(hardware_interface::HW_IF_EFFORT);
    if (!state_ok) {
      RCLCPP_FATAL(
        logger_,
        "Joint '%s' must have exactly the state interfaces position/velocity/effort. "
        "The driver adds the diagnostic interfaces.",
        joint.name.c_str());
      return hardware_interface::CallbackReturn::ERROR;
    }

    try {
      const auto & p = joint.parameters;
      cfg.motor_id = static_cast<uint32_t>(std::stoul(p.at("motor_id"), nullptr, 0));
      // Damiao convention: MasterID (feedback id) = CAN id + 0x10.
      cfg.feedback_id = p.count("feedback_id") ?
        static_cast<uint32_t>(std::stoul(p.at("feedback_id"), nullptr, 0)) :
        cfg.motor_id + 0x10;

      const std::string model = p.at("motor_model");
      const auto limits = damiao::limits_for_model(model);
      if (!limits) {
        RCLCPP_FATAL(
          logger_, "Joint '%s': unknown motor_model '%s'.", joint.name.c_str(), model.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      cfg.limits = *limits;

      cfg.kp = std::stod(p.at("kp"));
      cfg.kd = std::stod(p.at("kd"));
      if (cfg.kp < damiao::kKpMin || cfg.kp > damiao::kKpMax || cfg.kd < damiao::kKdMin ||
        cfg.kd > damiao::kKdMax)
      {
        RCLCPP_FATAL(
          logger_, "Joint '%s': kp/kd (%.1f/%.2f) outside [0,500]/[0,5].", joint.name.c_str(),
          cfg.kp, cfg.kd);
        return hardware_interface::CallbackReturn::ERROR;
      }

      cfg.reduction = param_or(p, "mechanical_reduction", 1.0);
      cfg.offset = param_or(p, "position_offset", 0.0);
      if (cfg.reduction == 0.0) {
        RCLCPP_FATAL(logger_, "Joint '%s': mechanical_reduction must not be 0.",
          joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }

      // Software position limits: explicit params win, otherwise use the
      // min/max of the position command interface from the URDF.
      double min_pos = -cfg.limits.p_max;
      double max_pos = cfg.limits.p_max;
      if (!joint.command_interfaces[0].min.empty()) {
        min_pos = std::stod(joint.command_interfaces[0].min);
      }
      if (!joint.command_interfaces[0].max.empty()) {
        max_pos = std::stod(joint.command_interfaces[0].max);
      }
      cfg.command_limits.min_position = param_or(p, "min_position", min_pos);
      cfg.command_limits.max_position = param_or(p, "max_position", max_pos);
      cfg.command_limits.max_velocity = param_or(p, "max_velocity", 0.0);
      cfg.command_limits.max_position_error = param_or(p, "max_position_error", 0.0);
      cfg.command_limits.max_position_error_below = param_or(p, "max_position_error_below", 0.0);
      if (cfg.command_limits.max_velocity < 0.0 || cfg.command_limits.max_position_error < 0.0 ||
        cfg.command_limits.max_position_error_below < 0.0)
      {
        RCLCPP_FATAL(
          logger_,
          "Joint '%s': max_velocity, max_position_error(_below) must be >= 0.",
          joint.name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      if (cfg.command_limits.min_position >= cfg.command_limits.max_position) {
        RCLCPP_FATAL(
          logger_, "Joint '%s': min_position (%.3f) >= max_position (%.3f).", joint.name.c_str(),
          cfg.command_limits.min_position, cfg.command_limits.max_position);
        return hardware_interface::CallbackReturn::ERROR;
      }

      // Joint-space effort software limit (defaults to the motor firmware bound).
      cfg.max_effort = param_or(p, "max_effort", cfg.limits.t_max * std::abs(cfg.reduction));
      if (cfg.max_effort <= 0.0) {
        RCLCPP_FATAL(
          logger_, "Joint '%s': max_effort (%.3f) must be > 0.", joint.name.c_str(),
          cfg.max_effort);
        return hardware_interface::CallbackReturn::ERROR;
      }
    } catch (const std::exception & e) {
      RCLCPP_FATAL(
        logger_,
        "Joint '%s': missing or invalid parameter (%s). Required params: motor_id, motor_model, "
        "kp, kd.",
        joint.name.c_str(), e.what());
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  const bool use_socketcan =
    transport_type_ == "socketcan" || (transport_type_ == "auto" && !can_interface_.empty());
  if (use_socketcan) {
    if (can_interface_.empty()) {can_interface_ = "can0";}
    bridge_ = std::make_unique<SocketCanTransport>();
  } else {
    bridge_ = std::make_unique<SerialCanBridge>();
  }
  worker_ = std::thread(&ReBotSystemHardware::run_worker, this);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // After an error, the worker can still use the old connection.
  if (!wait_for_worker()) {return hardware_interface::CallbackReturn::ERROR;}
  error_reason_ = ErrorReason::kNone;
  // read() already checks the counters in the inactive state.
  std::fill(missed_replies_.begin(), missed_replies_.end(), 0u);

  for (const InterfaceNames & names : interface_names_) {
    set_state(names.missed_replies, 0.0);
    // Not known before the first feedback.
    set_state(names.mos_temperature, std::numeric_limits<double>::quiet_NaN());
    set_state(names.rotor_temperature, std::numeric_limits<double>::quiet_NaN());
    set_state(names.fault_code, std::numeric_limits<double>::quiet_NaN());
  }

  const bool use_socketcan =
    transport_type_ == "socketcan" || (transport_type_ == "auto" && !can_interface_.empty());
  const std::string & endpoint = use_socketcan ? can_interface_ : serial_port_;

  std::string error;
  if (!bridge_->open(endpoint, baud_rate_, error)) {
    RCLCPP_ERROR(logger_, "Failed to open CAN transport: %s", error.c_str());
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (use_socketcan) {
    RCLCPP_INFO(logger_, "Opened SocketCAN transport on '%s'.", can_interface_.c_str());
  } else {
    RCLCPP_INFO(
      logger_, "Opened Damiao USB-CAN bridge on '%s' @ %d baud.", serial_port_.c_str(), baud_rate_);
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!wait_for_worker()) {return hardware_interface::CallbackReturn::ERROR;}
  disable_all_motors();
  bridge_->close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  damiao::CanFrame rx[kMaxRxFramesPerCycle];

  // Drop any stale bytes from previous sessions.
  bridge_->receive(rx, kMaxRxFramesPerCycle);

  // Per motor: solicit feedback with a zero-gain MIT frame (kp=kd=tau=0
  // produces no torque even on an enabled motor), initialise the command to
  // the current position, then enable. This guarantees command == state at
  // the moment torque appears, preventing power-on jumps.
  for (size_t i = 0; i < joints_.size(); ++i) {
    const JointConfig & cfg = joints_[i];
    bool got_state = false;
    bool fault = false;

    for (int attempt = 0; attempt < enable_retries_ && !got_state; ++attempt) {
      const auto probe =
        damiao::make_mit_frame(cfg.motor_id, cfg.limits, 0.0, 0.0, 0.0, 0.0, 0.0);
      if (bridge_->send(probe) != SendResult::kSent) {
        RCLCPP_ERROR(
          logger_, "Joint '%s': failed to write to serial bridge.", info_.joints[i].name.c_str());
        return hardware_interface::CallbackReturn::ERROR;
      }
      // Late replies of other motors must not end the attempt.
      const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::milliseconds(activate_timeout_ms_);
      bool replied = false;
      while (!replied && std::chrono::steady_clock::now() < deadline) {
        const size_t got = bridge_->receive_for(rx, kMaxRxFramesPerCycle, 1);
        for (size_t f = 0; f < got; ++f) {
          const int result = apply_feedback(rx[f]);
          if (find_joint(rx[f]) != static_cast<int>(i)) {continue;}
          replied = true;
          if (result == -2) {
            fault = true;
          } else {
            got_state = true;
          }
        }
      }
    }
    if (!got_state) {
      if (fault) {
        log_faults();
      } else {
        RCLCPP_ERROR(
          logger_,
          "Joint '%s' (motor 0x%02X): no feedback after %d attempts. Check power, CAN wiring and "
          "motor id.",
          info_.joints[i].name.c_str(), cfg.motor_id, enable_retries_);
      }
      disable_all_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }

    const InterfaceNames & names = interface_names_[i];
    const double measured_position = get_state(names.position);
    set_command(names.position, measured_position);
    set_command(names.velocity, std::numeric_limits<double>::quiet_NaN());
    set_command(names.kp, std::numeric_limits<double>::quiet_NaN());
    set_command(names.kd, std::numeric_limits<double>::quiet_NaN());
    set_command(names.effort, std::numeric_limits<double>::quiet_NaN());
    // Start the ramp at the measured position, never at a stale or clamped
    // value: a joint outside its range is then ramped back, not stepped.
    last_position_command_[i] = measured_position;

    // Set MIT control mode BEFORE enabling. The motor will ignore MIT frames
    // unless RID_CTRL_MODE (register 10) is explicitly set to MODE_MIT (1).
    if (bridge_->send(
        damiao::make_parameter_write_frame(cfg.motor_id, damiao::kRidCtrlMode, damiao::kModeMit)) !=
      SendResult::kSent)
    {
      RCLCPP_ERROR(
        logger_, "Joint '%s': failed to write MIT control mode.", info_.joints[i].name.c_str());
      disable_all_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
    bridge_->receive_for(rx, kMaxRxFramesPerCycle, activate_timeout_ms_);

    // Configure CAN communication timeout (RID_TIMEOUT = 9, 500 ms). If the
    // motor receives no valid CAN frame for this period (e.g. USB cable
    // unplugged, serial bridge crash), it auto-disables as a safety fallback.
    if (bridge_->send(
        damiao::make_parameter_write_frame(
          cfg.motor_id, damiao::kRidTimeout, damiao::kDefaultCanTimeout)) != SendResult::kSent)
    {
      RCLCPP_ERROR(
        logger_, "Joint '%s': failed to set CAN timeout.", info_.joints[i].name.c_str());
      disable_all_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
    bridge_->receive_for(rx, kMaxRxFramesPerCycle, activate_timeout_ms_);

    if (!enable_motor(i)) {
      disable_all_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(
      logger_, "Joint '%s' (motor 0x%02X) enabled at %.3f.", info_.joints[i].name.c_str(),
      cfg.motor_id, measured_position);
  }

  std::fill(missed_replies_.begin(), missed_replies_.end(), 0u);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (disable_all_motors()) {
    RCLCPP_INFO(logger_, "All motors disabled.");
  }
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!wait_for_worker()) {return hardware_interface::CallbackReturn::ERROR;}
  disable_all_motors();
  bridge_->close();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn ReBotSystemHardware::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // This can run in the control loop: the worker does everything that can wait,
  // also printing the errors.
  send_disable_commands();
  request_disconnect();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::InterfaceDescription>
ReBotSystemHardware::export_unlisted_state_interface_descriptions()
{
  std::vector<hardware_interface::InterfaceDescription> descriptions;
  for (const auto & joint : info_.joints) {
    for (const char * name :
      {HW_IF_MOS_TEMPERATURE, HW_IF_ROTOR_TEMPERATURE, HW_IF_FAULT_CODE, HW_IF_MISSED_REPLIES})
    {
      hardware_interface::InterfaceInfo interface_info;
      interface_info.name = name;
      descriptions.emplace_back(joint.name, interface_info);
    }
  }
  return descriptions;
}

hardware_interface::return_type ReBotSystemHardware::prepare_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  // All MIT command interfaces (position/velocity/kp/kd/effort) are always
  // active in the single hardware MIT mode, so any subset claimed by official
  // or custom controllers is valid.
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type ReBotSystemHardware::perform_command_mode_switch(
  const std::vector<std::string> & /*start_interfaces*/,
  const std::vector<std::string> & stop_interfaces)
{
  // Reset every stopped command interface back to the NaN sentinel so that
  // switching away from any controller (including official ros2_controllers
  // that do not write NaN on deactivation) is guaranteed torque-jump free.
  for (const auto & iface : stop_interfaces) {
    if (has_command(iface)) {
      set_command(iface, std::numeric_limits<double>::quiet_NaN());
    }
  }
  return hardware_interface::return_type::OK;
}

int ReBotSystemHardware::find_joint(const damiao::CanFrame & frame) const
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    // Feedback frames arrive with the motor's MasterID AND repeat the low
    // nibble of the slave CAN id in byte 0; require both to match so unrelated
    // CAN traffic (e.g., parameter replies) cannot be mis-attributed.
    if (
      frame.id == joints_[i].feedback_id &&
      (frame.data[0] & 0x0F) == (joints_[i].motor_id & 0x0F))
    {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int ReBotSystemHardware::apply_feedback(const damiao::CanFrame & frame)
{
  const int joint = find_joint(frame);
  if (joint < 0) {return -1;}
  const JointConfig & cfg = joints_[joint];
  const InterfaceNames & names = interface_names_[joint];
  const auto fb = damiao::parse_feedback(frame, cfg.limits);
  missed_replies_[joint] = 0;
  set_state(names.position, (fb.position - cfg.offset) / cfg.reduction);
  set_state(names.velocity, fb.velocity / cfg.reduction);
  set_state(names.effort, fb.torque * cfg.reduction);
  set_state(names.mos_temperature, static_cast<double>(fb.t_mos));
  set_state(names.rotor_temperature, static_cast<double>(fb.t_rotor));
  set_state(names.fault_code, static_cast<double>(fb.error));
  set_state(names.missed_replies, 0.0);
  return damiao::is_fault(fb.error) ? -2 : joint;
}

void ReBotSystemHardware::log_faults()
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    const double fault_code = get_state(interface_names_[i].fault_code);
    if (std::isnan(fault_code)) {continue;}  // no feedback yet
    const auto error = static_cast<uint8_t>(fault_code);
    if (damiao::is_fault(error)) {
      RCLCPP_ERROR(
        logger_, "Joint '%s' (motor 0x%02X) fault 0x%X.", info_.joints[i].name.c_str(),
        joints_[i].motor_id, error);
    }
  }
}

hardware_interface::return_type ReBotSystemHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  damiao::CanFrame rx[kMaxRxFramesPerCycle];
  const size_t got = bridge_->receive(rx, kMaxRxFramesPerCycle);
  // Motors are disabled on purpose in the inactive state.
  const bool active =
    get_lifecycle_id() == lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE;
  bool fault = false;
  bool not_enabled = false;
  for (size_t f = 0; f < got; ++f) {
    const int joint = apply_feedback(rx[f]);
    if (joint == -2) {
      fault = true;
    } else if (joint >= 0 && active && !damiao::is_enabled(rx[f].data[0] >> 4)) {
      not_enabled = true;
    }
  }
  if (fault) {
    error_reason_ = ErrorReason::kMotorFault;
    return hardware_interface::return_type::ERROR;
  }
  if (not_enabled) {
    error_reason_ = ErrorReason::kMotorNotEnabled;
    return hardware_interface::return_type::ERROR;
  }
  for (const unsigned int missed : missed_replies_) {
    if (missed > comm_error_threshold_) {
      error_reason_ = ErrorReason::kFeedbackLost;
      return hardware_interface::return_type::ERROR;
    }
  }
  return hardware_interface::return_type::OK;
}

ReBotSystemHardware::JointCommand ReBotSystemHardware::limited_command(
  size_t joint_index, double dt)
{
  const JointConfig & cfg = joints_[joint_index];
  const InterfaceNames & names = interface_names_[joint_index];
  const CommandLimits & limits = cfg.command_limits;
  const double measured_position = get_state(names.position);

  JointCommand command;
  command.kp = std::clamp(
    value_or(get_command(names.kp), cfg.kp), damiao::kKpMin, damiao::kKpMax);
  command.kd = std::clamp(
    value_or(get_command(names.kd), cfg.kd), damiao::kKdMin, damiao::kKdMax);
  command.effort = std::clamp(
    value_or(get_command(names.effort), 0.0), -cfg.max_effort, cfg.max_effort);
  command.velocity = value_or(get_command(names.velocity), 0.0);
  if (limits.max_velocity > 0.0) {
    command.velocity = std::clamp(command.velocity, -limits.max_velocity, limits.max_velocity);
  }

  // With kp = 0 (e.g. gravity compensation) the position term is unused:
  // follow the measured position so a later kp > 0 starts its ramp there.
  const double previous =
    command.kp > 0.0 ? last_position_command_[joint_index] : measured_position;
  // NaN: hold the last sent position. Following the measured position
  // instead gives no holding torque, and the arm sinks under gravity.
  // The limits apply to every controller: position range, ramp, lag.
  command.position = limit_position_command(
    value_or(get_command(names.position), previous), previous, measured_position, dt, limits);
  return command;
}

SendResult ReBotSystemHardware::send_command(const JointConfig & cfg, const JointCommand & command)
{
  // Virtual work: tau_joint = tau_motor * reduction.
  return bridge_->send(
    damiao::make_mit_frame(
      cfg.motor_id, cfg.limits, command.position * cfg.reduction + cfg.offset,
      command.velocity * cfg.reduction, command.kp, command.kd, command.effort / cfg.reduction));
}

hardware_interface::return_type ReBotSystemHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // All motors get a command of the same cycle, or none of them.
  bool sending = bridge_->ready_to_send();
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (sending) {
      const JointCommand command = limited_command(i, period.seconds());
      const SendResult result = send_command(joints_[i], command);
      if (result == SendResult::kError) {
        error_reason_ = ErrorReason::kSendFailed;
        send_failed_joint_ = i;
        return hardware_interface::return_type::ERROR;
      }
      if (result == SendResult::kSent) {
        last_position_command_[i] = command.position;
      } else {
        sending = false;  // Buffer full: skip the remaining motors in this cycle.
      }
    }
    // A skipped command also counts: read() reports an error after too many.
    ++missed_replies_[i];
    set_state(interface_names_[i].missed_replies, static_cast<double>(missed_replies_[i]));
  }
  return hardware_interface::return_type::OK;
}

bool ReBotSystemHardware::enable_motor(size_t joint_index)
{
  using Clock = std::chrono::steady_clock;
  const JointConfig & cfg = joints_[joint_index];
  const char * name = info_.joints[joint_index].name.c_str();
  damiao::CanFrame rx[kMaxRxFramesPerCycle];
  bool fault = false;

  for (int attempt = 0; attempt < enable_retries_; ++attempt) {
    if (bridge_->send(damiao::make_enable_frame(cfg.motor_id)) != SendResult::kSent) {
      RCLCPP_ERROR(logger_, "Joint '%s': failed to send the enable command.", name);
      return false;
    }
    const auto deadline = Clock::now() + std::chrono::milliseconds(activate_timeout_ms_);
    while (Clock::now() < deadline) {
      const size_t got = bridge_->receive_for(rx, kMaxRxFramesPerCycle, 1);
      for (size_t f = 0; f < got; ++f) {
        if (find_joint(rx[f]) != static_cast<int>(joint_index)) {continue;}
        const uint8_t status = rx[f].data[0] >> 4;
        if (damiao::is_enabled(status)) {return true;}
        // Replies to the parameter writes look like status 0: ignore them.
        if (damiao::is_fault(status)) {
          apply_feedback(rx[f]);
          fault = true;
        }
      }
    }
  }
  if (fault) {
    log_faults();
  } else {
    RCLCPP_ERROR(
      logger_, "Joint '%s' (motor 0x%02X) did not confirm the enable command after %d attempts.",
      name, cfg.motor_id, enable_retries_);
  }
  return false;
}

bool ReBotSystemHardware::disable_all_motors()
{
  if (!bridge_ || !bridge_->is_open()) {return false;}
  send_disable_commands();
  const std::vector<bool> confirmed = confirm_disabled();
  log_unconfirmed(confirmed);
  return std::all_of(confirmed.begin(), confirmed.end(), [](bool c) {return c;});
}

void ReBotSystemHardware::send_disable_commands()
{
  for (const JointConfig & cfg : joints_) {
    bridge_->send(damiao::make_disable_frame(cfg.motor_id));
  }
}

std::vector<bool> ReBotSystemHardware::confirm_disabled()
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + kDisableTimeout;
  auto next_retry = Clock::now() + kDisableRetryPeriod;
  std::vector<bool> confirmed(joints_.size(), false);
  const auto all_confirmed = [&confirmed] {
      return std::all_of(confirmed.begin(), confirmed.end(), [](bool c) {return c;});
    };

  bool connected = true;
  damiao::CanFrame rx[kMaxRxFramesPerCycle];
  while (connected && !all_confirmed() && Clock::now() < deadline) {
    if (Clock::now() >= next_retry) {
      next_retry += kDisableRetryPeriod;
      for (size_t i = 0; i < joints_.size(); ++i) {
        if (!confirmed[i]) {
          connected &= bridge_->send(damiao::make_disable_frame(joints_[i].motor_id)) !=
            SendResult::kError;
        }
      }
    }
    const size_t got = bridge_->receive_for(rx, kMaxRxFramesPerCycle, 1);
    for (size_t f = 0; f < got; ++f) {
      const int joint = find_joint(rx[f]);
      // Replies to older commands still report the motor as enabled.
      if (joint >= 0 && !damiao::is_enabled(rx[f].data[0] >> 4)) {confirmed[joint] = true;}
    }
  }
  return confirmed;
}

void ReBotSystemHardware::log_unconfirmed(const std::vector<bool> & confirmed)
{
  for (size_t i = 0; i < joints_.size(); ++i) {
    if (!confirmed[i]) {
      RCLCPP_ERROR(
        logger_, "Joint '%s' (motor 0x%02X) did not confirm the disable command.",
        info_.joints[i].name.c_str(), joints_[i].motor_id);
    }
  }
}

void ReBotSystemHardware::log_error_reason()
{
  switch (error_reason_) {
    case ErrorReason::kMotorFault:
      log_faults();
      break;
    case ErrorReason::kMotorNotEnabled:
      for (size_t i = 0; i < joints_.size(); ++i) {
        const double status = get_state(interface_names_[i].fault_code);
        if (!std::isnan(status) && !damiao::is_enabled(static_cast<uint8_t>(status))) {
          RCLCPP_ERROR(
            logger_, "Joint '%s' (motor 0x%02X) is not enabled: it has no torque.",
            info_.joints[i].name.c_str(), joints_[i].motor_id);
        }
      }
      break;
    case ErrorReason::kFeedbackLost:
      for (size_t i = 0; i < joints_.size(); ++i) {
        if (missed_replies_[i] > comm_error_threshold_) {
          RCLCPP_ERROR(
            logger_, "Joint '%s' (motor 0x%02X): %u cycles without feedback.",
            info_.joints[i].name.c_str(), joints_[i].motor_id, missed_replies_[i]);
        }
      }
      break;
    case ErrorReason::kSendFailed:
      RCLCPP_ERROR(
        logger_, "Joint '%s': sending the command failed.",
        info_.joints[send_failed_joint_].name.c_str());
      break;
    case ErrorReason::kNone:
      break;
  }
}

void ReBotSystemHardware::request_disconnect()
{
  // No lock and no allocation. A missed wake-up costs one poll period.
  disconnect_requested_ = true;
  worker_cv_.notify_one();
}

bool ReBotSystemHardware::wait_for_worker()
{
  std::unique_lock<std::mutex> lock(worker_mutex_);
  const bool idle =
    worker_cv_.wait_for(lock, kWorkerTimeout, [this] {return !disconnect_requested_;});
  if (!idle) {
    RCLCPP_ERROR(logger_, "The old connection is still not closed. Try again later.");
  }
  return idle;
}

void ReBotSystemHardware::run_worker()
{
  std::unique_lock<std::mutex> lock(worker_mutex_);
  while (true) {
    worker_cv_.wait_for(
      lock, kWorkerPollPeriod, [this] {return disconnect_requested_ || worker_stop_;});
    if (disconnect_requested_) {
      lock.unlock();
      const std::vector<bool> confirmed = confirm_disabled();
      bridge_->close();
      // Print last: a slow terminal must not delay the disable commands.
      log_error_reason();
      RCLCPP_ERROR(logger_, "Hardware error: connection closed.");
      log_unconfirmed(confirmed);
      lock.lock();
      disconnect_requested_ = false;
      worker_cv_.notify_all();
    } else if (worker_stop_) {
      return;
    }
  }
}

}  // namespace rebot_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(rebot_hardware::ReBotSystemHardware, hardware_interface::SystemInterface)
