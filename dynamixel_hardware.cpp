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

#include "dynamixel_hardware/dynamixel_hardware.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <string>
#include <vector>
#include <cmath>

#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"


namespace dynamixel_hardware
{
constexpr const char * kDynamixelHardware = "DynamixelHardware";
constexpr uint8_t kGoalPositionIndex = 0;
constexpr uint8_t kGoalVelocityIndex = 1;
constexpr uint8_t kPresentPositionVelocityCurrentIndex = 0;
constexpr const char * kGoalPositionItem = "Goal_Position";
constexpr const char * kGoalVelocityItem = "Goal_Velocity";
constexpr const char * kMovingSpeedItem = "Moving_Speed";
constexpr const char * kPresentPositionItem = "Present_Position";
constexpr const char * kPresentVelocityItem = "Present_Velocity";
constexpr const char * kPresentSpeedItem = "Present_Speed";
constexpr const char * kPresentCurrentItem = "Present_Current";
constexpr const char * kPresentLoadItem = "Present_Load";
constexpr const char * const kExtraJointParameters[] = {
  "Moving_Speed",
  "Profile_Velocity",
  "Profile_Acceleration",
  "Position_P_Gain",
  "Position_I_Gain",
  "Position_D_Gain",
  "Velocity_P_Gain",
  "Velocity_I_Gain",
};

CallbackReturn DynamixelHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "on_init");

  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  joints_.resize(info_.joints.size(), Joint());
  joint_ids_.resize(info_.joints.size(), 0);
  joint_models_.resize(info_.joints.size(), 0);
  home_offset_.resize(info_.joints.size(), 0);
  invert_.resize(info_.joints.size(), 0);

  state_cache_ = joints_;
  command_cache_ = joints_;

  last_sent_cmd_.resize(info_.joints.size(), 0);
  first_write_ = true;
  state_valid_ = false;
  running_ = false;

  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    joint_ids_[i] = std::stoi(info_.joints[i].parameters.at("id"));
    // RCLCPP_INFO(
      // rclcpp::get_logger(kDynamixelHardware),
      // "joint_id %zu: %d", i, joint_ids_[i]);
    home_offset_[i] = std::stoi(info_.joints[i].parameters.at("home_offset"));
    invert_[i] = (info_.joints[i].parameters.at("invert") == "true");
    // RCLCPP_INFO(
      // rclcpp::get_logger(kDynamixelHardware),
      // "joint_id %zu: %d %d", i, joint_ids_[i], home_offset_[i]);

    joints_[i].state.position = 0.0;
    joints_[i].state.velocity = 0.0;
    joints_[i].state.effort   = 0.0;

    joints_[i].command.position = 0.0;
    joints_[i].command.velocity = 0.0;
    joints_[i].command.effort   = 0.0;

    RCLCPP_INFO(
      rclcpp::get_logger(kDynamixelHardware),
      "joint_id %zu: %d %d", i, joint_ids_[i], home_offset_[i]);
    RCLCPP_INFO(
      rclcpp::get_logger(kDynamixelHardware),
      "joint_id %zu: %d %s", i, joint_ids_[i], invert_[i]? "true":"false" );
  }
  protocol_version_ =
    std::stof(info.hardware_parameters.at("protocol_version"));

  RCLCPP_INFO(
    rclcpp::get_logger(kDynamixelHardware),
    "Using protocol %.1f", protocol_version_);

  if (info_.hardware_parameters.count("use_dummy") &&
      info_.hardware_parameters.at("use_dummy") == "true")
  {
    use_dummy_ = true;
    return CallbackReturn::SUCCESS;
  }

  auto usb_port = info_.hardware_parameters.at("usb_port");
  auto baud_rate = std::stoi(info_.hardware_parameters.at("baud_rate"));

  const char * log = nullptr;

  if (!dynamixel_workbench_.init(usb_port.c_str(), baud_rate, &log)) {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  // SAFE: ping only (no torque, no mode changes)
  for (uint i = 0; i < info_.joints.size(); ++i) {
    uint16_t model = 0;
    if (!dynamixel_workbench_.ping(joint_ids_[i], &model, &log)) {
      RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
      return CallbackReturn::ERROR;
    }
    joint_models_[i] = model;
  }

  // GROUP SYNC READ/WRITE
  group_sync_read_ = dynamixel::GroupSyncRead(port_handler_, packet_handler_, address, length);
  group_sync_write_ = dynamixel::GroupSyncWrite(port_handler_, packet_handler_, address, length);

  node_ = std::make_shared<rclcpp::Node>("dynamixel_hardware");

  torque_service_ = node_->create_service<std_srvs::srv::SetBool>(
    "/set_torque",
    [this](
      const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res)
    {
      if (req->data) {
        if (enable_torque(true) == return_type::OK) {
          res->success = true;
          res->message = "Torque enabled";
        } else {
          res->success = false;
          res->message = "Failed to enable torque";
        }
      } else {
        if (enable_torque(false) == return_type::OK) {
          res->success = true;
          res->message = "Torque disabled";
        } else {
          res->success = false;
          res->message = "Failed to disable torque";
        }
      }
    });
  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);

  service_thread_ = std::thread([this]() {
    executor_->spin();
  });

  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
              "on_init complete (no motion enabled)");

  return CallbackReturn::SUCCESS;
}

void DynamixelHardware::io_loop()
{
  const char * log = nullptr;

  while (running_)
  {
    auto read_start = std::chrono::steady_clock::now();
    // =========================
    // 1. READ FROM HARDWARE
    // =========================
    std::vector<Joint> local_state(joints_.size());

    std::vector<uint8_t> ids(joints_.size());
    std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());

    std::vector<int32_t> positions(joints_.size(), 0);
    std::vector<int32_t> velocities(joints_.size(), 0);
    std::vector<int32_t> currents(joints_.size(), 0);

    if (protocol_version_ >= 2.0f)
    {
      dynamixel_workbench_.syncRead(
        kPresentPositionVelocityCurrentIndex,
        ids.data(), ids.size(), &log);

      dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex,
        ids.data(), ids.size(),
        control_items_[kPresentPositionItem]->address,
        control_items_[kPresentPositionItem]->data_length,
        positions.data(), &log);

      dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex,
        ids.data(), ids.size(),
        control_items_[kPresentVelocityItem]->address,
        control_items_[kPresentVelocityItem]->data_length,
        velocities.data(), &log);

      dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex,
        ids.data(), ids.size(),
        control_items_[kPresentCurrentItem]->address,
        control_items_[kPresentCurrentItem]->data_length,
        currents.data(), &log);
    }
    else
    {
      for (size_t i = 0; i < ids.size(); i++)
      {
        int32_t pos = 0;
        dynamixel_workbench_.itemRead(ids[i], kPresentPositionItem, &pos);

	positions[i] = pos + home_offset_[i];

        double rad = dynamixel_workbench_.convertValue2Radian(
                                         ids[i], positions[i]);
        if (invert_[i])
        {
            rad = -rad;
        }
        local_state[i].state.position = rad;
	/*
        if (home_offset_[i] != 0)
	{
          RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	     "home_offset id: %d raw pose: %d offset: %d ", joint_ids_[i], pos, home_offset_[i]);
	}
	*/
      }
    }

    // convert → cache
    for (size_t i = 0; i < joints_.size(); i++)
    {
      local_state[i].state.position =
        dynamixel_workbench_.convertValue2Radian(ids[i], positions[i]);
        if (!state_valid_) {
          RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	     "id: %d rad: %f pos: %d", ids[i], local_state[i].state.position, positions[i]);
	  // initialize command position safely
          joints_[i].command.position = local_state[i].state.position;
	}

      local_state[i].state.velocity = 0.0;
      local_state[i].state.effort   = 0.0;
    }

    // commit state
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_cache_ = local_state;
    }
    auto read_end = std::chrono::steady_clock::now();
    last_read_time_ = std::chrono::duration_cast<std::chrono::nanoseconds>
	                                           (read_end - read_start);
    // Initialize first write to be current position
    if (!state_valid_)
    {
      state_valid_ = true;
      command_cache_ = state_cache_;
      for (size_t i = 0; i < joints_.size(); i++)
      {
        command_cache_[i].command.position = local_state[i].state.position;
        RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
          "first command: %d rad %f", joint_ids_[i], command_cache_[i].command.position);
      }
    }

    // =========================
    //  TORQUE COMMANDS
    // =========================
    if (torque_update_pending_) {
      const char * log = nullptr;

      if (torque_requested_) {
        for (auto id : joint_ids_) {
          if (!dynamixel_workbench_.torqueOn(id, &log)) {
            RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          }
        }
        torque_enabled_ = true;
      } else {
        for (auto id : joint_ids_) {
          if (!dynamixel_workbench_.torqueOff(id, &log)) {
            RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          }
        }
        torque_enabled_ = false;
      }
    
      torque_update_pending_ = false;
    }
    // =========================
    // 2. WRITE COMMANDS
    // =========================
    if (!torque_requested_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    std::vector<Joint> local_cmd;
    auto write_start = std::chrono::steady_clock::now();
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      local_cmd = command_cache_;
      command_updated_ = false;
    }
    
    if (protocol_version_ >= 2.0f)
    {
      std::vector<int32_t> cmd(joints_.size());
      std::vector<uint8_t> ids(joints_.size());
    
      for (size_t i = 0; i < joints_.size(); i++)
      {
        ids[i] = joint_ids_[i];
    
        double pos = local_cmd[i].command.position;
        // raw_position = reported_position - home_offset
        pos -= home_offset_[i];
    
        if (std::isnan(pos)) {
          // hold last position
          cmd[i] = last_sent_cmd_[i];
          continue;
        }
    
        cmd[i] = dynamixel_workbench_.convertRadian2Value(joint_ids_[i], pos);
      }
    
      dynamixel_workbench_.syncWrite(
        kGoalPositionIndex, ids.data(), ids.size(), cmd.data(), 1, &log);
    
      last_sent_cmd_ = cmd;
      first_write_ = false;
    }
    else
    {
      // ===== Protocol 1 (per-servo writes) =====
      for (size_t i = 0; i < joints_.size(); i++)
      {
        double pos = local_cmd[i].command.position;

        // skip invalid commands
        if (std::isnan(pos)) {
          continue;
        }
    
	double cmd_rad = pos;
        if (invert_[i])
        {
            cmd_rad = -cmd_rad;
        }
        int32_t value = dynamixel_workbench_.convertRadian2Value(
                                         joint_ids_[i], cmd_rad);

        value -= home_offset_[i];
	/*
        if (home_offset_[i] != 0)
	{
          // RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	  //    "home_offset id: %d raw pose: %d offset: %d ", joint_ids_[i], value, home_offset_[i]);
	}
	*/
	if (first_write_) {
          RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	     "first write id: %d rad: %f pos: %d ", joint_ids_[i], pos, value);
	} 
	/*
	else {
          RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	     "later write id: %d rad: %f pos: %d ", joint_ids_[i], pos, value);
	}
	*/
    
        // skip small/no-op movements
        if (!first_write_ &&
            std::abs(value - last_sent_cmd_[i]) <= CMD_EPS)
        {
          continue;
        }
	if (!torque_enabled_) {
          continue;
        }
    
        bool ok = dynamixel_workbench_.itemWrite(
          joint_ids_[i], kGoalPositionItem, value, &log);

        if (!ok) {
          RCLCPP_WARN( rclcpp::get_logger(kDynamixelHardware),
            "Write failed for ID %d: %s", joint_ids_[i], log);
          continue;
        }
    
        last_sent_cmd_[i] = value;
      }
    
      first_write_ = false;
    }

    auto write_end = std::chrono::steady_clock::now();
    last_write_time_ = std::chrono::duration_cast<std::chrono::nanoseconds>
	                                          (write_end - write_start);

    loop_count_++;

    // simple exponential moving average
    auto alpha = 0.01;
    avg_read_time_ =
      std::chrono::nanoseconds( static_cast<int64_t>(
          (1.0 - alpha) * avg_read_time_.count() +
          alpha * last_read_time_.count()));

    avg_write_time_ =
      std::chrono::nanoseconds( static_cast<int64_t>(
          (1.0 - alpha) * avg_write_time_.count() +
          alpha * last_write_time_.count()));
    if (loop_count_ % 200 == 0)
    {
      // RCLCPP_DEBUG
      RCLCPP_INFO(
        rclcpp::get_logger("DynamixelIO"),
        "[IO LOOP] read: %.3f ms | write: %.3f ms | avg read: %.3f ms | avg write: %.3f ms",
        last_read_time_.count() / 1e6,
        last_write_time_.count() / 1e6,
        avg_read_time_.count() / 1e6,
        avg_write_time_.count() / 1e6);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
}

std::vector<hardware_interface::StateInterface> DynamixelHardware::export_state_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_state_interfaces");
  std::vector<hardware_interface::StateInterface> state_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].state.position));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].state.velocity));
    state_interfaces.emplace_back(
      hardware_interface::StateInterface(
        info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &joints_[i].state.effort));
  }

  return state_interfaces;
}

std::vector<hardware_interface::CommandInterface> DynamixelHardware::export_command_interfaces()
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "export_command_interfaces");
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  for (uint i = 0; i < info_.joints.size(); i++) {
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_POSITION, &joints_[i].command.position));
    command_interfaces.emplace_back(
      hardware_interface::CommandInterface(
        info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &joints_[i].command.velocity));
  }

  return command_interfaces;
}

CallbackReturn DynamixelHardware::on_activate(
  const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Activating hardware...");

  if (use_dummy_) {
    return CallbackReturn::SUCCESS;
  }

  // 5. NOW enable motion safely
  set_control_mode(ControlMode::Position, true);
  set_joint_params();
  enable_torque(true);
  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "torque enabled");

  // 1. START IO THREAD FIRST (no dependency)
  running_ = true;
  io_thread_ = std::thread([this]() { this->io_loop(); });

  /*
  // 2. Give IO thread time to start (non-blocking logic)
  rclcpp::sleep_for(std::chrono::milliseconds(50));

  // 3. Seed command safely (no NaNs, no jumps)
  {
    std::lock_guard<std::mutex> lock(command_mutex_);
    command_cache_ = state_cache_;

    for (size_t i = 0; i < joints_.size(); i++) {
      joints_[i].command.position = 0.0;  // safe fallback until first read
    }
  }
  */

  // 4. Wait until first state arrives (short timeout, not infinite)
  auto start = std::chrono::steady_clock::now();
  while (!state_valid_) {
    rclcpp::sleep_for(std::chrono::milliseconds(2));

    if (std::chrono::steady_clock::now() - start >
        std::chrono::milliseconds(500)) {
      RCLCPP_WARN(rclcpp::get_logger(kDynamixelHardware),
                  "State not ready yet, continuing anyway");
      break;
    }
  }


  RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
              "Hardware activated");

  return CallbackReturn::SUCCESS;
}

CallbackReturn DynamixelHardware::on_deactivate(
  const rclcpp_lifecycle::State & /* previous_state */)
{
  running_ = false;

  if (io_thread_.joinable()) {
    io_thread_.join();
  }
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "stop");
  return CallbackReturn::SUCCESS;
}

return_type DynamixelHardware::read(
  const rclcpp::Time & /* time */,
  const rclcpp::Duration & /* period */)
{
  if (use_dummy_) {
    return return_type::OK;
  }
  std::lock_guard<std::mutex> lock(state_mutex_);

  std::vector<uint8_t> ids(info_.joints.size(), 0);
  std::vector<int32_t> positions(info_.joints.size(), 0);
  std::vector<int32_t> velocities(info_.joints.size(), 0);
  std::vector<int32_t> currents(info_.joints.size(), 0);

  std::copy(joint_ids_.begin(), joint_ids_.end(), ids.begin());
  const char * log = nullptr;

  if (protocol_version_ >= 2.0f) {
    // existing syncRead logic
    if (!dynamixel_workbench_.syncRead(
        kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(), &log))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    }

    if (!dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
        control_items_[kPresentCurrentItem]->address,
        control_items_[kPresentCurrentItem]->data_length, currents.data(), &log))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    }

    if (!dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
        control_items_[kPresentVelocityItem]->address,
        control_items_[kPresentVelocityItem]->data_length, velocities.data(), &log))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    }

    if (!dynamixel_workbench_.getSyncReadData(
        kPresentPositionVelocityCurrentIndex, ids.data(), ids.size(),
        control_items_[kPresentPositionItem]->address,
        control_items_[kPresentPositionItem]->data_length, positions.data(), &log))
    {
      RCLCPP_ERROR(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    }

  } else {
      for (std::size_t i = 0; i < ids.size(); ++i) {
          joints_[i].state = state_cache_[i].state;
      }
  }

  return return_type::OK;
}

return_type DynamixelHardware::write(
  const rclcpp::Time & /* time */,
  const rclcpp::Duration & /* period */)
{
  std::lock_guard<std::mutex> lock(command_mutex_);

  if (!state_valid_)
  {
    return return_type::OK;  // or skip hardware write
  }
  for (size_t i = 0; i < joints_.size(); i++)
  {
    command_cache_[i].command.position = joints_[i].command.position;
  }

  command_updated_ = true;

  return return_type::OK;
}

void DynamixelHardware::handle_set_torque(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
  std::shared_ptr<std_srvs::srv::SetBool::Response> res)
{
  torque_requested_ = req->data;
  torque_update_pending_ = true;

  res->success = true;
  res->message = req->data ? "Enable requested" : "Disable requested";
}

return_type DynamixelHardware::enable_torque(const bool enabled)
{
  torque_requested_ = enabled;
  torque_update_pending_ = true;
  return return_type::OK;
}

return_type DynamixelHardware::set_control_mode(const ControlMode & mode, const bool force_set)
{
  const char * log = nullptr;
  mode_changed_ = false;

  if (mode == ControlMode::Velocity && (force_set || control_mode_ != ControlMode::Velocity)) {
    bool torque_enabled = torque_enabled_;
    if (torque_enabled) {
      enable_torque(false);
    }

    for (uint i = 0; i < joint_ids_.size(); ++i) {
      if (!dynamixel_workbench_.setVelocityControlMode(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Velocity control");
    if (control_mode_ != ControlMode::Velocity) {
      mode_changed_ = true;
      control_mode_ = ControlMode::Velocity;
    }

    if (torque_enabled) {
      enable_torque(true);
    }
    return return_type::OK;
  }

  if (mode == ControlMode::Position && (force_set || control_mode_ != ControlMode::Position)) {
    bool torque_enabled = torque_enabled_;
    if (torque_enabled) {
      enable_torque(false);
    }

    for (uint i = 0; i < joint_ids_.size(); ++i) {
      if (!dynamixel_workbench_.setPositionControlMode(joint_ids_[i], &log)) {
        RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
        return return_type::ERROR;
      }
    }
    RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware), "Position control");
    if (control_mode_ != ControlMode::Position) {
      mode_changed_ = true;
      control_mode_ = ControlMode::Position;
    }

    if (torque_enabled) {
      enable_torque(true);
    }
    return return_type::OK;
  }

  if (control_mode_ != ControlMode::Velocity && control_mode_ != ControlMode::Position) {
    RCLCPP_FATAL(
      rclcpp::get_logger(kDynamixelHardware), "Only position/velocity control are implemented");
    return return_type::ERROR;
  }

  return return_type::OK;
}

return_type DynamixelHardware::reset_command()
{
  for (uint i = 0; i < joints_.size(); i++) {
    joints_[i].command.position = joints_[i].state.position;
    joints_[i].command.velocity = 0.0;
    joints_[i].command.effort = 0.0;
    joints_[i].prev_command.position = joints_[i].command.position;
    joints_[i].prev_command.velocity = joints_[i].command.velocity;
    joints_[i].prev_command.effort = joints_[i].command.effort;
  }

  return return_type::OK;
}

CallbackReturn DynamixelHardware::set_joint_params()
{
  const char * log = nullptr;
  for (uint i = 0; i < info_.joints.size(); ++i) {
    for (auto paramName : kExtraJointParameters) {
      if (info_.joints[i].parameters.find(paramName) != info_.joints[i].parameters.end()) {
        auto value = std::stoi(info_.joints[i].parameters.at(paramName));
	if (!dynamixel_workbench_.itemWrite(joint_ids_[i], paramName, value, &log)) 
	{
          RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
          return CallbackReturn::ERROR;
        }
      }
    }
  }
  return CallbackReturn::SUCCESS;
}

DynamixelHardware::~DynamixelHardware()
{
  running_ = false;

  if (io_thread_.joinable())
  {
    io_thread_.join();
  }

  if (executor_) {
    executor_->cancel();
  }

  if (service_thread_.joinable()) {
    service_thread_.join();
  }
}
}  // namespace dynamixel_hardware


#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(dynamixel_hardware::DynamixelHardware, hardware_interface::SystemInterface)
