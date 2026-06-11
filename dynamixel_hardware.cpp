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

CallbackReturn on_init(
  const hardware_interface::HardwareComponentInterfaceParams & params) override;
{
  RCLCPP_DEBUG(rclcpp::get_logger(kDynamixelHardware), "on_init");

  if (hardware_interface::SystemInterface::on_init(info) != CallbackReturn::SUCCESS)
  {
    return CallbackReturn::ERROR;
  }

  // ===== Core joint state =====
  joints_.resize(info_.joints.size(), Joint());
  joint_models_.resize(info_.joints.size(), 0);
  home_offset_.resize(info_.joints.size(), 0);
  invert_.resize(info_.joints.size(), 0);
  last_sent_cmd_.resize(info_.joints.size(), 0);
  first_write_ = true;
  state_valid_ = false;
  running_ = false;

  // ===== Port-group initialization =====
  port_groups_.clear();
  for (size_t i = 0; i < info_.joints.size(); i++)
  {
    const auto & joint = info_.joints[i];
    std::string port = joint.parameters.at("port");
    uint8_t id =
      static_cast<uint8_t>(std::stoi(joint.parameters.at("id")));
    auto & group = port_groups_[port];

    group.joint_ids.push_back(id);
    group.joint_indices.push_back(static_cast<int>(i));
    home_offset_[i] = std::stoi(joint.parameters.at("home_offset"));
    invert_[i] = (joint.parameters.at("invert") == "true");
    RCLCPP_INFO( rclcpp::get_logger(kDynamixelHardware),
      "joint[%zu] id=%d offset=%d invert=%s port=%s", i, id, 
      home_offset_[i], invert_[i] ? "true" : "false", port.c_str());

    // initialize canonical state (single source of truth)
    joints_[i].state.position = 0.0;
    joints_[i].state.velocity = 0.0;
    joints_[i].state.effort   = 0.0;
    joints_[i].command.position = 0.0;
    joints_[i].command.velocity = 0.0;
    joints_[i].command.effort   = 0.0;
  }

  // ===== Protocol config =====
  protocol_version_ =
    std::stof(info.hardware_parameters.at("protocol_version"));
  RCLCPP_INFO( rclcpp::get_logger(kDynamixelHardware),
    "Using protocol %.1f", protocol_version_);

  // ===== Dummy mode =====
  if (info_.hardware_parameters.count("use_dummy") &&
      info_.hardware_parameters.at("use_dummy") == "true")
  {
    use_dummy_ = true;
    return CallbackReturn::SUCCESS;
  }

  // ===== Hardware init =====
  auto usb_port = info_.hardware_parameters.at("usb_port");
  auto baud_rate = std::stoi(info_.hardware_parameters.at("baud_rate"));
  if (!dynamixel_workbench_.init(usb_port.c_str(), baud_rate, &log))
  {
    RCLCPP_FATAL(rclcpp::get_logger(kDynamixelHardware), "%s", log);
    return CallbackReturn::ERROR;
  }

  // ===== Ping devices (per port-group, correct IDs) =====
  for (auto & [port_name, group] : port_groups_)
  {
    for (size_t j = 0; j < group.joint_ids.size(); j++)
    {
      uint8_t id = group.joint_ids[j];
      uint16_t model = 0;

      if (!dynamixel_workbench_.ping(id, &model, &log))
      {
        RCLCPP_FATAL( rclcpp::get_logger(kDynamixelHardware),
          "Ping failed for ID %d: %s", id, log);
        return CallbackReturn::ERROR;
      }
      int idx = group.joint_indices[j];
      joint_models_[idx] = model;
    }
  }

  // ===== ROS service node =====
  node_ = std::make_shared<rclcpp::Node>("dynamixel_hardware");
  torque_service_ = node_->create_service<std_srvs::srv::SetBool>(
    "/set_torque",
    [this](
      const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res)
    {
      if (req->data)
      {
        if (enable_torque(true) == return_type::OK)
        {
          res->success = true;
          res->message = "Torque enabled";
        }
        else
        {
          res->success = false;
          res->message = "Failed to enable torque";
        }
      }
      else
      {
        if (enable_torque(false) == return_type::OK)
        {
          res->success = true;
          res->message = "Torque disabled";
        }
        else
        {
          res->success = false;
          res->message = "Failed to disable torque";
        }
      }
    });

  executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
  executor_->add_node(node_);
  service_thread_ = std::thread([this]()
  {
    executor_->spin();
  });
  RCLCPP_INFO(
    rclcpp::get_logger(kDynamixelHardware),
    "on_init complete (no motion enabled)");

  return CallbackReturn::SUCCESS;
}

void DynamixelHardware::io_loop()
{
  while (running_) {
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
      for (auto & [port_name, group] : port_groups_)
        {
          // MX batch
          if (group.sync_read)
          {
            group.sync_read->txRxPacket();
        
            for (size_t i = 0; i < group.joint_indices.size(); i++)
            {
              int idx = group.joint_indices[i];
              uint8_t id = group.joint_ids[i];
              int32_t pos = group.sync_read->getData(id, 
		control_items_[kPresentPositionItem]->address, 4);
	      double rad = dynamixel_workbench_.convertValue2Radian(id, pos);
              joints_[idx].state.position = invert_[idx] ? -rad : rad;
              joints_[idx].state.velocity = 0.0;
              joints_[idx].state.effort   = 0.0;
              RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
	        "MX id: %u pos: %d rad: %f pos: %d"
		id, pos, joints_[idx].state.position);
  	      /*
              if (home_offset_[i] != 0)
  	      {
                RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
  	         "home_offset id: %d raw pose: %d offset: %d ", joint_ids_[i], pos, home_offset_[i]);
  	      }
  	      */
            }
          }
        
          // AX fallback (separate loop, never mixed)
          for (size_t i = 0; i < group.joint_indices.size(); i++)
          {
            int idx = group.joint_indices[i];
            uint8_t id = group.joint_ids[i];
            int32_t pos;
            dynamixel_workbench_.itemRead(id, kPresentPositionItem, &pos);
	    double rad = dynamixel_workbench_.convertValue2Radian(id, pos);
            joints_[idx].state.position = invert_[idx] ? -rad : rad;
            joints_[idx].state.velocity = 0.0;
            joints_[idx].state.effort   = 0.0;
            RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
		"AX id: %u pos: %d rad: %f pos: %d"
		id, pos, joints_[idx].state.position);
  	    /*
            if (home_offset_[idx] != 0)
  	    {
              RCLCPP_INFO(rclcpp::get_logger(kDynamixelHardware),
  	       "home_offset id: %d raw pose: %d offset: %d ", joint_ids_[idx], pos, home_offset_[idx]);
  	    }
  	    */
          }
        }
    }

    auto read_end = std::chrono::steady_clock::now();
    last_read_time_ = std::chrono::duration_cast<std::chrono::nanoseconds> (read_end - read_start);

    // =========================
    //  TORQUE COMMANDS
    // =========================
    if (torque_update_pending_) {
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
      // ===== Protocol 1 (per-servo writes, port-group safe) =====
      for (auto & [port_name, group] : port_groups_)
      {
        if (!group.sync_write)
        {
          RCLCPP_WARN(
            rclcpp::get_logger(kDynamixelHardware),
            "No sync_write for port %s", port_name.c_str());
          continue;
        }
    
        group.sync_write->clearParam();
    
        bool has_sync_targets = false;
    
        // ---- Stage commands ----
        for (size_t j = 0; j < group.joint_indices.size(); j++)
        {
          int i = group.joint_indices[j];
          uint8_t id = group.joint_ids[j];
          double pos = joints_[i].command.position;
    
          if (std::isnan(pos) || !torque_enabled_)
            continue;
          double cmd_rad = invert_[i] ? -pos : pos;
          int32_t value = dynamixel_workbench_.convertRadian2Value(id, cmd_rad);
          value -= home_offset_[i];
          if (first_write_)
          {
            RCLCPP_INFO(
              rclcpp::get_logger(kDynamixelHardware),
              "first write id: %d rad: %f pos: %d",
              id, pos, value);
          }
          if (!first_write_ &&
              std::abs(value - last_sent_cmd_[i]) <= CMD_EPS)
          {
            continue;
          }
    
          // ===== AX path (immediate write) =====
          if (!group.sync_write)
          {
            bool ok = dynamixel_workbench_.itemWrite(
              id, kGoalPositionItem, value, &log);
            if (!ok)
            {
              RCLCPP_WARN( rclcpp::get_logger(kDynamixelHardware),
                "AX write failed ID %d: %s", id, log);
            }
            else
            {
              last_sent_cmd_[i] = value;
            }
            continue;
          }
    
          // ===== MX / XL sync-write path =====
          uint8_t data[4];
          data[0] = DXL_LOBYTE(DXL_LOWORD(value));
          data[1] = DXL_HIBYTE(DXL_LOWORD(value));
          data[2] = DXL_LOBYTE(DXL_HIWORD(value));
          data[3] = DXL_HIBYTE(DXL_HIWORD(value));
    
          bool added = group.sync_write->addParam(id, data);
    
          if (!added)
          {
            RCLCPP_WARN(
              rclcpp::get_logger(kDynamixelHardware),
              "SyncWrite addParam failed ID %d", id);
            continue;
          }
    
          last_sent_cmd_[i] = value;
          has_sync_targets = true;
        }
    
        // ---- Flush MX/XL group ----
        if (has_sync_targets)
        {
          bool ok = group.sync_write->txPacket();
    
          if (!ok)
          {
            RCLCPP_WARN(
              rclcpp::get_logger(kDynamixelHardware),
              "SyncWrite txPacket failed on port %s",
              port_name.c_str());
          }
        }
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
  const rclcpp::Time &,
  const rclcpp::Duration &)
{
  if (use_dummy_)
  {
    return return_type::OK;
  }

  std::lock_guard<std::mutex> lock(state_mutex_);
  // ===== PORT-GROUPED READ =====
  for (auto & [port_name, group] : port_groups_)
  {
    // ============================
    // MX / XL SYNC READ PATH
    // ============================
    if (group.sync_read)
    {
      group.sync_read->txRxPacket();

      for (size_t j = 0; j < group.joint_indices.size(); j++)
      {
        int idx = group.joint_indices[j];
        uint8_t id = group.joint_ids[j];

        int32_t pos = group.sync_read->getData(
          id,
          control_items_[kPresentPositionItem]->address,
          control_items_[kPresentPositionItem]->data_length);

        int32_t vel = group.sync_read->getData(
          id,
          control_items_[kPresentVelocityItem]->address,
          control_items_[kPresentVelocityItem]->data_length);

        int32_t cur = group.sync_read->getData(
          id,
          control_items_[kPresentCurrentItem]->address,
          control_items_[kPresentCurrentItem]->data_length);

        joints_[idx].state.position =
          dynamixel_workbench_.convertValue2Radian(id, pos);

        joints_[idx].state.velocity = vel;
        joints_[idx].state.effort   = cur;
      }
    }

    // ============================
    // AX FALLBACK PATH (PER JOINT)
    // ============================
    for (size_t j = 0; j < group.joint_indices.size(); j++)
    {
      int idx = group.joint_indices[j];
      uint8_t id = group.joint_ids[j];

      int32_t pos;

      if (!dynamixel_workbench_.itemRead(
            id,
            kPresentPositionItem,
            &pos))
      {
        RCLCPP_WARN(
          rclcpp::get_logger(kDynamixelHardware),
          "AX read failed for ID %d", id);
        continue;
      }

      joints_[idx].state.position =
        dynamixel_workbench_.convertValue2Radian(id, pos);

      joints_[idx].state.velocity = 0.0;
      joints_[idx].state.effort   = 0.0;
    }
  }

  return return_type::OK;
}

return_type DynamixelHardware::write(
  const rclcpp::Time & /* time */,
  const rclcpp::Duration & /* period */)
{
  // Noop, Commands are read directly from joints_[] in io_loop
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
