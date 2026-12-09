// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Elevate Robotics Inc
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief One drive on a HAL loaded by its plugin name, for the command line tools that work without ros2_control.

#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include <pluginlib/class_loader.hpp>

#include "synapticon_hardware/hal_config.hpp"
#include "synapticon_hardware/synapticon_hal.hpp"

namespace synapticon_hardware::tools
{

/// @brief Where the drive is and how to reach it, from the command line.
struct DriveAddress
{
  std::string hal{ "ethercat_soem" };  ///< HAL plugin name
  std::string slave_config;            ///< path of the drive's slave_config
  std::string master_id;               ///< IgH master index, empty for the HAL's default
  std::string network_interface;       ///< for ethercat_soem
  uint16_t ring_position{ 0 };
};

/// Parse option `name`, a whole number from `min` to `max`. Throws std::invalid_argument for any other text.
long long read_whole_number_in(const std::string& name, const std::string& text, long long min, long long max);

/// The HAL description of the one drive at `address`: the parameters a URDF would give the HAL, at `cycle_hz`, in
/// `mode_of_operation`. `joint_parameters` are added to the joint's, for example `energize`.
HalConfig single_drive_config(const DriveAddress& address, double cycle_hz, int mode_of_operation,
                              const std::map<std::string, std::string>& joint_parameters);

/// A command that keeps the drive where it is: NaN position holds, NaN gains and torque limit change nothing.
DriveCommand neutral_command();

/// @brief A HAL with one drive. Stops and releases the bus on destruction.
class SingleDriveBus
{
public:
  SingleDriveBus();
  ~SingleDriveBus();
  SingleDriveBus(const SingleDriveBus&) = delete;
  SingleDriveBus& operator=(const SingleDriveBus&) = delete;

  /// Load the HAL `plugin`, set it up with `config` and connect the bus, after closing an earlier connection. Says on
  /// stderr what failed.
  bool connect(const std::string& plugin, const HalConfig& config);

  /// Start the connected bus. Says on stderr when it failed.
  bool start();

  /// Stop the bus if it runs, and release it.
  void close();

  SynapticonHalI& hal()
  {
    return *hal_;
  }

private:
  pluginlib::ClassLoader<SynapticonHalI> loader_;  // outlives the HAL it loaded
  std::shared_ptr<SynapticonHalI> hal_;
  bool connected_{ false };
  bool started_{ false };
};

}  // namespace synapticon_hardware::tools
