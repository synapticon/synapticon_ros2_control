// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief A simulated CiA 402 drive in velocity mode (CSV) that leaves the joint motion to a simulator.

#include <cstdint>

#include "synapticon_hardware/cia402/state_machine.hpp"

namespace synapticon_gazebo
{

/// The configuration of one simulated drive.
struct VelocityDriveSettings
{
  /// 0x605A: 6 stops on the ramp and stays in Quick Stop Active, 2 stops and then de-energises, anything else
  /// de-energises at once.
  int quick_stop_option_code{ 6 };
  double quick_stop_deceleration{ 20.0 };  ///< [rad/s^2]

  /// True when a quick stop slows the joint on the configured ramp.
  bool ramps_on_quick_stop() const
  {
    return quick_stop_option_code == 2 || quick_stop_option_code == 6;
  }
};

/// @brief The CiA 402 state machine of a drive in CSV, and the velocity it asks of its joint.
///
/// The state machine follows the controlword like a SOMANET drive. In Operation Enabled the joint gets the target
/// velocity, in Quick Stop Active it is braked on the quick stop ramp, and in every other state it is held at
/// rest, like a joint with a holding brake.
class VelocityDrive
{
public:
  explicit VelocityDrive(const VelocityDriveSettings& settings);

  /// Latch the controlword and the target velocity [rad/s] for the next steps.
  void command(uint16_t controlword, double target_velocity);

  /// Advance the drive by `dt` seconds, with the joint moving at `measured_velocity` [rad/s].
  void step(double dt, double measured_velocity);

  /// The velocity the joint should have now [rad/s].
  double velocity_demand() const
  {
    return demand_;
  }

  uint16_t statusword() const;
  cia402::DeviceState device_state() const
  {
    return state_;
  }

private:
  void apply_controlword();

  VelocityDriveSettings settings_;
  cia402::DeviceState state_{ cia402::DeviceState::SWITCH_ON_DISABLED };
  uint16_t controlword_{ 0 };
  double target_{ 0.0 };
  double demand_{ 0.0 };
  double stopped_time_{ 0.0 };  ///< how long the joint has been at rest [s]
};

}  // namespace synapticon_gazebo
