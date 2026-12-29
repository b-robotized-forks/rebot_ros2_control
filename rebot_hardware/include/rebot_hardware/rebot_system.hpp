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

#ifndef REBOT_HARDWARE__REBOT_SYSTEM_HPP_
#define REBOT_HARDWARE__REBOT_SYSTEM_HPP_

#include <atomic>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_component_interface_params.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/logger.hpp"
#include "rclcpp/time.hpp"
#include "rclcpp/duration.hpp"

#include "rebot_hardware/can_transport.hpp"
#include "rebot_hardware/command_limiter.hpp"
#include "rebot_hardware/damiao_motor_driver.hpp"
#include "rebot_hardware/serial_can_bridge.hpp"
#include "rebot_hardware/socketcan_transport.hpp"

namespace rebot_hardware
{

/// Name of the custom MIT-gain command interfaces (next to the standard
/// position/velocity/effort ones).
constexpr char HW_IF_KP[] = "kp";
constexpr char HW_IF_KD[] = "kd";
// Read-only per-joint feedback exported through DynamicJointState. These do
// not affect the Damiao command frame or any motor register.
constexpr char HW_IF_MOS_TEMPERATURE[] = "mos_temperature";
constexpr char HW_IF_ROTOR_TEMPERATURE[] = "rotor_temperature";
constexpr char HW_IF_FAULT_CODE[] = "fault_code";
constexpr char HW_IF_MISSED_REPLIES[] = "missed_replies";

/// ros2_control SystemInterface for the Seeed reBot Arm B601-DM
/// (Damiao DM-J4310 / DM-J4340P motors behind a USB-CAN serial bridge).
///
/// Command interfaces per joint (the full Damiao MIT tuple). A NaN command
/// means "not set" and falls back to a safe default in write():
///   position -> hold the last sent position (measured position if kp = 0)
///   velocity -> 0
///   kp / kd  -> URDF <param name="kp"/"kd"> defaults
///   effort   -> 0
/// Controllers that claim these interfaces must write NaN back on
/// deactivation so that controller switching is torque-jump free.
///
/// All hardware parameters come from the URDF <ros2_control> tag:
///  hardware <param>: transport ("auto"|"serial"|"socketcan"), can_interface,
///                    serial_port, baud_rate, comm_error_threshold,
///                    activate_timeout_ms, enable_retries
///  per-joint <param>: motor_id, feedback_id, motor_model, kp, kd,
///                     mechanical_reduction, position_offset,
///                     min_position, max_position, max_velocity,
///                     max_position_error, max_position_error_below
///                     (see command_limiter.hpp)
class ReBotSystemHardware : public hardware_interface::SystemInterface
{
public:
  ~ReBotSystemHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareComponentInterfaceParams & params) override;
  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  /// Add the diagnostic state interfaces (temperatures, fault code, missed
  /// replies) of every joint. The URDF does not declare them.
  std::vector<hardware_interface::InterfaceDescription>
  export_unlisted_state_interface_descriptions() override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  /// Why read() or write() returned an error.
  enum class ErrorReason {kNone, kMotorFault, kMotorNotEnabled, kFeedbackLost, kSendFailed};

  /// Static per-joint configuration parsed from the URDF.
  struct JointConfig
  {
    uint32_t motor_id{0};
    uint32_t feedback_id{0};
    damiao::MotorLimits limits{12.5, 30.0, 10.0};
    double kp{0.0};
    double kd{0.0};
    /// motor_position = joint_position * reduction + offset
    double reduction{1.0};
    double offset{0.0};
    /// Joint-space limits for the sent command, see command_limiter.hpp.
    CommandLimits command_limits;
    /// Joint-space effort limit, clamped in write().
    double max_effort{0.0};
  };

  /// Full interface names ("<joint>/<interface>") of one joint. Built once in
  /// on_init(): read() and write() must not allocate strings.
  struct InterfaceNames
  {
    // State and command interfaces
    std::string position;
    std::string velocity;
    std::string effort;
    // Command interfaces
    std::string kp;
    std::string kd;
    // State interfaces
    std::string mos_temperature;
    std::string rotor_temperature;
    std::string fault_code;
    std::string missed_replies;
  };

  /// Command of one joint (joint space, SI units).
  struct JointCommand
  {
    double position;
    double velocity;
    double kp;
    double kd;
    double effort;
  };

  /// Read the command interfaces of a joint, replace NaN with the safe
  /// defaults (see class docs) and apply the limits.
  JointCommand limited_command(size_t joint_index, double dt);

  /// Convert a joint command to motor space and send it.
  SendResult send_command(const JointConfig & cfg, const JointCommand & command);

  /// Enable a motor and wait until it confirms. Tries enable_retries times.
  bool enable_motor(size_t joint_index);

  /// Best-effort disable of every motor (activation and shutdown paths).
  /// Waits for the confirmation: not for the control loop. Never throws.
  /// Returns true when all motors confirmed.
  bool disable_all_motors();

  /// Send the disable command once to every motor. Does not wait.
  void send_disable_commands();

  /// Wait until every motor confirms that it is disabled, and repeat the
  /// command for the missing ones. Returns which motors confirmed. Does not
  /// change the states and does not print.
  std::vector<bool> confirm_disabled();

  /// Print an error for every motor that did not confirm.
  void log_unconfirmed(const std::vector<bool> & confirmed);

  /// Print why read() or write() returned an error. Not for the control loop.
  void log_error_reason();

  /// Let the worker confirm the disabled motors, close the connection and
  /// print the errors. Does not wait: on_error() runs in the control loop.
  void request_disconnect();

  /// Wait until the worker has closed the connection. Returns false on timeout.
  bool wait_for_worker();

  /// Worker thread: does the calls of on_error() that can block.
  void run_worker();

  /// Joint index of the motor that sent the frame, or -1 when the frame does
  /// not belong to a configured motor.
  int find_joint(const damiao::CanFrame & frame) const;

  /// Update joint states from one decoded feedback frame. Returns the joint
  /// index, -1 when the frame does not belong to a configured motor, or -2
  /// when the motor reports a fault.
  int apply_feedback(const damiao::CanFrame & frame);

  /// Print an error for every motor whose last feedback reports a fault.
  void log_faults();

  std::vector<JointConfig> joints_;
  std::vector<InterfaceNames> interface_names_;

  // Last sent position command (joint space), start of the ramp.
  std::vector<double> last_position_command_;

  // Consecutive write cycles without feedback, per motor.
  std::vector<unsigned int> missed_replies_;
  unsigned int comm_error_threshold_{10};

  std::string transport_type_{"auto"};
  std::string can_interface_;
  std::string serial_port_;
  int baud_rate_{SerialCanBridge::kDefaultBaudRate};
  int activate_timeout_ms_{100};
  int enable_retries_{5};

  std::unique_ptr<CanTransport> bridge_;

  // Set by read() and write(), printed by the worker. The worker reads them only
  // after request_disconnect(), when the control loop no longer changes them.
  ErrorReason error_reason_{ErrorReason::kNone};
  size_t send_failed_joint_{0};

  std::thread worker_;
  std::mutex worker_mutex_;
  std::condition_variable worker_cv_;
  std::atomic<bool> disconnect_requested_{false};  // true until the worker has finished
  bool worker_stop_{false};  // guarded by worker_mutex_

  rclcpp::Logger logger_{rclcpp::get_logger("ReBotSystemHardware")};
};

}  // namespace rebot_hardware

#endif  // REBOT_HARDWARE__REBOT_SYSTEM_HPP_
