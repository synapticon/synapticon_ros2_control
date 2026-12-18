// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief GazeboCia402Hal: Cia402Hal over simulated drives and the joints of a Gazebo model.

#include "synapticon_gazebo/gazebo_cia402_hal.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>

#include "gz_joint_link.hpp"
#include "joint_link.hpp"
#include "synapticon_hardware/hal_config.hpp"
#include "velocity_drive.hpp"

namespace synapticon_gazebo
{

namespace
{
using synapticon_hardware::DriveCommand;
using synapticon_hardware::DriveState;
using synapticon_hardware::param_or;
using synapticon_hardware::read_flag;
using synapticon_hardware::read_non_negative;
using synapticon_hardware::read_whole_number;

constexpr const char* LOGGER_NAME = "GazeboCia402Hal";
constexpr int CSV_MODE = 9;
constexpr std::chrono::milliseconds CONNECT_POLL{ 10 };

/// Parse parameter `name`, a time in seconds above zero.
double read_timeout(const std::string& name, const std::string& text)
{
  const double value = read_non_negative(name, "s", text);
  if (!(value > 0.0))
  {
    throw std::invalid_argument(name + " must be above 0 s, got '" + text + "'");
  }
  return value;
}

/// Throw unless `text` names the velocity mode, the only one served.
void require_csv(const std::string& text)
{
  if (read_whole_number("mode_of_operation", text) != CSV_MODE)
  {
    throw std::invalid_argument("mode_of_operation must be 9 (CSV), the only mode of this HAL, got '" + text + "'");
  }
}
}  // namespace

struct GazeboCia402Hal::Config
{
  double control_frequency{ 500.0 };  ///< [Hz]
  double connect_timeout{ 30.0 };     ///< [s]
  double state_timeout{ 1.0 };        ///< [s]
  LinkTopics topics;
  std::vector<bool> energize;
  std::vector<VelocityDriveSettings> drives;
};

GazeboCia402Hal::GazeboCia402Hal() : GazeboCia402Hal(std::make_unique<GzJointLink>())
{
}

GazeboCia402Hal::GazeboCia402Hal(std::unique_ptr<JointLinkI> link) : Cia402Hal(LOGGER_NAME), link_(std::move(link))
{
}

GazeboCia402Hal::~GazeboCia402Hal()
{
  disconnect();
}

bool GazeboCia402Hal::setup(const synapticon_hardware::HalConfig& config)
{
  if (connected_)
  {
    RCLCPP_ERROR(log(), "setup() refused: the HAL is brought up, disconnect() first.");
    return false;
  }
  config_.reset();
  auto parsed = std::make_unique<Config>();
  try
  {
    const auto& hw = config.hardware_parameters;
    parsed->control_frequency = read_non_negative("control_frequency", "Hz", param_or(hw, "control_frequency", "500"));
    parsed->connect_timeout = read_timeout("connect_timeout", param_or(hw, "connect_timeout", "30"));
    parsed->state_timeout = read_timeout("state_timeout", param_or(hw, "state_timeout", "1"));
    const std::string default_mode = param_or(hw, "mode_of_operation", "9");
    const std::string world = param_or(hw, "world");
    const std::string model = param_or(hw, "model");
    parsed->topics.joint_state =
        param_or(hw, "joint_state_topic", "/world/" + world + "/model/" + model + "/joint_state");
    bool names_needed = hw.count("joint_state_topic") == 0;
    for (const auto& spec : config.joints)
    {
      const auto& p = spec.parameters;
      require_csv(param_or(p, "mode_of_operation", default_mode));
      names_needed = names_needed || p.count("command_topic") == 0;
      parsed->topics.joints.push_back(
          { spec.name, param_or(p, "command_topic", "/model/" + model + "/joint/" + spec.name + "/cmd_vel") });
      parsed->energize.push_back(read_flag(param_or(p, "energize", "true")));
      VelocityDriveSettings drive;
      drive.quick_stop_option_code =
          static_cast<int>(read_whole_number("quick_stop_option_code", param_or(p, "quick_stop_option_code", "6")));
      drive.quick_stop_deceleration =
          read_non_negative("quick_stop_deceleration", "rad/s^2", param_or(p, "quick_stop_deceleration", "20.0"));
      if (std::isnan(drive.quick_stop_deceleration))
      {
        throw std::invalid_argument("quick_stop_deceleration is empty");
      }
      if (drive.ramps_on_quick_stop() && drive.quick_stop_deceleration == 0.0)
      {
        throw std::invalid_argument("quick_stop_deceleration must be positive for quick_stop_option_code 2 or 6");
      }
      parsed->drives.push_back(drive);
    }
    if (names_needed && (world.empty() || model.empty()))
    {
      throw std::invalid_argument("world and model are needed to name the Gazebo topics that are not given");
    }
  }
  catch (const std::exception& e)
  {
    RCLCPP_ERROR(log(), "setup(): invalid parameter: %s", e.what());
    return false;
  }
  if (parsed->drives.empty() || !(parsed->control_frequency > 0.0))
  {
    RCLCPP_ERROR(log(), "setup(): needs at least one joint and a positive frequency.");
    return false;
  }
  config_ = std::move(parsed);
  return true;
}

bool GazeboCia402Hal::connect()
{
  if (connected_)
  {
    return true;
  }
  if (!config_)
  {
    RCLCPP_ERROR(log(), "connect() needs setup().");
    return false;
  }
  const std::size_t count = config_->drives.size();
  samples_.assign(count, JointSample{});
  if (!link_->open(config_->topics))
  {
    RCLCPP_ERROR(log(), "connect(): the Gazebo topics cannot be used.");
    return false;
  }
  RCLCPP_INFO(log(), "Waiting for the joint states of Gazebo on '%s' and its joint controllers.",
              config_->topics.joint_state.c_str());
  const auto give_up = std::chrono::steady_clock::now() + std::chrono::duration<double>(config_->connect_timeout);
  while (true)
  {
    // Publishing can succeed before anyone subscribes, so check both sides of the link.
    double age = 0.0;
    const bool received_states = link_->latest(samples_, age) && age <= config_->state_timeout;
    std::size_t missing_subscriber = 0;
    while (missing_subscriber < count && link_->has_command_subscriber(missing_subscriber))
    {
      ++missing_subscriber;
    }
    if (received_states && missing_subscriber == count)
    {
      break;
    }
    if (std::chrono::steady_clock::now() >= give_up)
    {
      if (!received_states)
      {
        RCLCPP_ERROR(log(), "connect(): no fresh joint states with every joint on '%s' within %.1f s.",
                     config_->topics.joint_state.c_str(), config_->connect_timeout);
      }
      if (missing_subscriber < count)
      {
        RCLCPP_ERROR(log(), "connect(): no subscriber on '%s' within %.1f s.",
                     config_->topics.joints[missing_subscriber].command_topic.c_str(), config_->connect_timeout);
      }
      link_->close();
      return false;
    }
    std::this_thread::sleep_for(CONNECT_POLL);
  }

  std::vector<JointSettings> settings;
  drives_.clear();
  for (std::size_t j = 0; j < count; ++j)
  {
    settings.push_back({ config_->topics.joints[j].name, config_->energize[j], false });
    drives_.emplace_back(config_->drives[j]);
  }
  init_joints(std::move(settings), config_->control_frequency);
  states_.assign(count, DriveState{});
  targets_.assign(count, 0.0);
  controlwords_.assign(count, 0);
  connected_ = true;
  return true;
}

bool GazeboCia402Hal::start()
{
  if (streaming_)
  {
    return true;
  }
  if (!connected_)
  {
    RCLCPP_ERROR(log(), "start() needs connect().");
    return false;
  }
  streaming_ = true;
  exchange_read();
  RCLCPP_INFO(log(), "Simulation running: %zu drive(s) exchange valid data, all unpowered.", drives_.size());
  return true;
}

bool GazeboCia402Hal::read(std::vector<DriveState>& states)
{
  if (!streaming_)
  {
    RCLCPP_ERROR(log(), "read() before start().");
    return false;
  }
  exchange_read();
  states = states_;
  return fresh_;
}

bool GazeboCia402Hal::stop()
{
  // A drive can have power without enable(), from a drive_action, so the drives always go down first.
  if (streaming_ && !disable())
  {
    RCLCPP_ERROR(log(), "stop() refused: the drives did not all lose their power.");
    return false;
  }
  streaming_ = false;
  enabled_ = false;
  return true;
}

bool GazeboCia402Hal::disconnect()
{
  stop();
  streaming_ = false;
  enabled_ = false;
  connected_ = false;
  drives_.clear();
  link_->close();
  return true;
}

std::size_t GazeboCia402Hal::joint_count() const
{
  return config_ ? config_->drives.size() : 0;
}

bool GazeboCia402Hal::is_connected() const
{
  return connected_;
}

bool GazeboCia402Hal::quick_stop_available(std::size_t joint) const
{
  return joint < joint_count() && config_->drives[joint].ramps_on_quick_stop();
}

bool GazeboCia402Hal::exchange_read()
{
  double age = 0.0;
  fresh_ = link_->latest(samples_, age) && age <= config_->state_timeout;
  const double dt = 1.0 / config_->control_frequency;
  for (std::size_t j = 0; j < drives_.size(); ++j)
  {
    // Without fresh joint states the joint counts as following its drive, so the drive can still be taken down.
    const double velocity = fresh_ ? samples_[j].velocity : drives_[j].velocity_demand();
    drives_[j].step(dt, velocity);
    auto& state = states_[j];
    state.position = samples_[j].position;
    state.velocity = velocity;
    state.effort = samples_[j].effort;
    state.status_word = drives_[j].statusword();
    state.mode_of_operation = CSV_MODE;
  }
  // The drives are part of the HAL and always answer. read() reports stale joint states.
  return true;
}

bool GazeboCia402Hal::exchange_write()
{
  bool sent = true;
  for (std::size_t j = 0; j < drives_.size(); ++j)
  {
    drives_[j].command(controlwords_[j], targets_[j]);
    sent = link_->send_velocity(j, drives_[j].velocity_demand()) && sent;
  }
  return sent;
}

uint16_t GazeboCia402Hal::statusword(std::size_t joint) const
{
  return states_[joint].status_word;
}

uint16_t GazeboCia402Hal::error_code(std::size_t /*joint*/) const
{
  return 0;
}

uint16_t GazeboCia402Hal::last_controlword(std::size_t joint) const
{
  return controlwords_[joint];
}

double GazeboCia402Hal::speed(std::size_t joint) const
{
  return std::abs(states_[joint].velocity);
}

double GazeboCia402Hal::transport_position(std::size_t joint) const
{
  return states_[joint].position;
}

void GazeboCia402Hal::write_controlword(std::size_t joint, uint16_t controlword)
{
  controlwords_[joint] = controlword;
}

void GazeboCia402Hal::write_setpoints(std::size_t joint, const DriveCommand& command)
{
  // A value that is not sendable keeps the one sent last.
  if (synapticon_hardware::is_sendable_setpoint(&DriveCommand::velocity, command.velocity))
  {
    targets_[joint] = command.velocity;
  }
}

void GazeboCia402Hal::write_hold(std::size_t joint, double /*position*/)
{
  targets_[joint] = 0.0;
}

}  // namespace synapticon_gazebo

PLUGINLIB_EXPORT_CLASS(synapticon_gazebo::GazeboCia402Hal, synapticon_hardware::SynapticonHalI)
