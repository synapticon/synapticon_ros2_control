// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Elevate Robotics Inc
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief One drive on a HAL loaded by its plugin name, for the command line tools that work without ros2_control.

#include "single_drive_bus.hpp"

#include <iostream>
#include <limits>
#include <stdexcept>

namespace synapticon_hardware::tools
{

long long read_whole_number_in(const std::string& name, const std::string& text, long long min, long long max)
{
  const long long value = synapticon_hardware::read_whole_number(name, text);
  if (value < min || value > max)
  {
    throw std::invalid_argument(name + " takes a whole number from " + std::to_string(min) + " to " +
                                std::to_string(max) + ", got '" + text + "'");
  }
  return value;
}

HalConfig single_drive_config(const DriveAddress& address, double cycle_hz, int mode_of_operation,
                              const std::map<std::string, std::string>& joint_parameters)
{
  HalConfig config;
  auto& hardware = config.hardware_parameters;
  hardware["control_frequency"] = std::to_string(cycle_hz);
  if (!address.master_id.empty())
  {
    hardware["master_id"] = address.master_id;
  }
  if (!address.network_interface.empty())
  {
    hardware["network_interface"] = address.network_interface;
  }
  JointSpec joint;
  joint.name = "drive";
  joint.parameters = { { "position", std::to_string(address.ring_position) },
                       { "mode_of_operation", std::to_string(mode_of_operation) },
                       { "slave_config", address.slave_config } };
  for (const auto& [key, value] : joint_parameters)
  {
    joint.parameters[key] = value;
  }
  config.joints.push_back(joint);
  return config;
}

DriveCommand neutral_command()
{
  constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
  DriveCommand command;
  command.position = NaN;
  command.stiffness = NaN;
  command.damping = NaN;
  command.max_joint_torque = NaN;
  return command;
}

SingleDriveBus::SingleDriveBus() : loader_("synapticon_hardware", "synapticon_hardware::SynapticonHalI")
{
}

SingleDriveBus::~SingleDriveBus()
{
  close();
}

bool SingleDriveBus::connect(const std::string& plugin, const HalConfig& config)
{
  close();
  try
  {
    hal_ = loader_.createSharedInstance(plugin);
  }
  catch (const pluginlib::PluginlibException& e)
  {
    std::cerr << "Cannot load the HAL '" << plugin << "': " << e.what() << "\n";
    return false;
  }
  if (!hal_->setup(config))
  {
    std::cerr << "setup() failed\n";
    return false;
  }
  connected_ = hal_->connect();
  if (!connected_)
  {
    std::cerr << "The bus did not come up\n";
  }
  return connected_;
}

bool SingleDriveBus::start()
{
  started_ = connected_ && hal_->start();
  if (!started_)
  {
    std::cerr << "The bus did not come up\n";
  }
  return started_;
}

void SingleDriveBus::close()
{
  if (started_)
  {
    hal_->stop();
    started_ = false;
  }
  if (connected_)
  {
    hal_->disconnect();
    connected_ = false;
  }
}

}  // namespace synapticon_hardware::tools
