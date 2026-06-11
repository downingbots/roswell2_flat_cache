// Copyright 2020 Yutaka Kondo <yutaka.kondo@youtalk.jp>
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

#ifndef DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_
#define DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_

#include <dynamixel_workbench_toolbox/dynamixel_workbench.h>

#include <map>
#include <vector>

#include <hardware_interface/handle.hpp>
#include <hardware_interface/hardware_info.hpp>
#include <hardware_interface/system_interface.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "dynamixel_hardware/visibility_control.h"
#include "rclcpp/macros.hpp"
#include <chrono>
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/set_bool.hpp"

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;

namespace dynamixel_hardware
{
struct JointValue
{
  double position{0.0};
  double velocity{0.0};
  double effort{0.0};
};

struct Joint
{
  JointValue state{};
  JointValue command{};
  JointValue prev_command{};
};

enum class ControlMode
{
  Position,
  Velocity,
  Torque,
  Currrent,
  ExtendedPosition,
  MultiTurn,
  CurrentBasedPosition,
  PWM,
};

class DynamixelHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(DynamixelHardware)

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  DYNAMIXEL_HARDWARE_PUBLIC
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;

  DYNAMIXEL_HARDWARE_PUBLIC
  return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  return_type enable_torque(const bool enabled);

  return_type set_control_mode(const ControlMode & mode, const bool force_set = false);

  return_type reset_command();

  CallbackReturn set_joint_positions();
  CallbackReturn set_joint_velocities();
  CallbackReturn set_joint_params();

  // ARD: make asynchronous
  std::thread io_thread_;
  std::atomic<bool> running_{false};
  std::mutex state_mutex_;
  std::mutex command_mutex_;
  std::condition_variable cmd_cv_;
  std::vector<Joint> state_cache_;
  std::vector<Joint> command_cache_;
  std::atomic<bool> state_valid_{false};
  std::vector<uint16_t> model_numbers_;
  std::vector<int32_t> last_sent_cmd_;
  static constexpr int32_t CMD_EPS = 2;
  bool first_write_ = true;

  bool command_updated_{false};
  void io_loop();
  ~DynamixelHardware() override;
  std::chrono::nanoseconds last_read_time_{0};
  std::chrono::nanoseconds last_write_time_{0};
  std::chrono::nanoseconds avg_read_time_{0};
  std::chrono::nanoseconds avg_write_time_{0};
  uint64_t loop_count_{0};
  std::vector<uint16_t> joint_models_;

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor::SharedPtr executor_;
  std::thread service_thread_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr torque_service_;
  void handle_set_torque(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
    std::shared_ptr<std_srvs::srv::SetBool::Response> res);
  std::atomic<bool> torque_enabled_{true};
  std::atomic<bool> torque_requested_{true};
  std::atomic<bool> torque_update_pending_{false};
  // ARD: done

  DynamixelWorkbench dynamixel_workbench_;
  // std::map<const char * const, const ControlItem *> control_items_;
  std::map<std::string, const ControlItem *> control_items_;
  std::vector<Joint> joints_;
  std::vector<uint8_t> joint_ids_;
  std::vector<int16_t> home_offset_;
  std::vector<bool> invert_;
 
  // bool torque_enabled_{false};
  ControlMode control_mode_{ControlMode::Position};
  bool mode_changed_{false};
  bool use_dummy_{false};
  float protocol_version_{1.0f};
  dynamixel::GroupSyncRead group_sync_read_;
  dynamixel::GroupSyncWrite group_sync_write_;

  /* todo: add to hw class:
   * bool use_group_sync_ = false;
   * node->declare_parameter("use_group_sync", false);
   * node->get_parameter("use_group_sync", use_group_sync_);
   * std::map<std::string, ServoGroup> port_groups_;
   */
  struct ServoGroup
  {
    std::string port_name;
    std::vector<int> ids;
  
    std::unique_ptr<dynamixel::GroupSyncRead>  sync_read;
    std::unique_ptr<dynamixel::GroupSyncWrite> sync_write;
  };
};
}  // namespace dynamixel_hardware

#endif  // DYNAMIXEL_HARDWARE__DYNAMIXEL_HARDWARE_HPP_
