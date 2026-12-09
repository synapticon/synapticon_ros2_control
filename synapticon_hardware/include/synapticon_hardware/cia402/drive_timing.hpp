// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief Standstill detection and time limits of the CiA 402 drive logic, read from a HAL's parameters.

#include "synapticon_hardware/hal_config.hpp"

namespace synapticon_hardware
{

/// @brief Settings that hold for every joint, from the hardware parameters of the same names.
struct DriveTiming
{
  /// A joint counts as still once its speed stayed below its rest speed this long [s]. A single slow sample is not
  /// enough, because the speed passes zero when a drive overshoots.
  double rest_time_s{ 0.05 };
  /// Time [s] that enable(), disable() and each drive action get to bring a drive to its target state.
  double drive_action_timeout_s{ 5.0 };
};

/// @brief Settings of one joint, from the joint parameters of the same names.
struct JointTiming
{
  /// Speed [rad/s, on the shaft of the position encoder] below which the joint counts as still.
  double rest_speed_rad_s{ 0.1 };
  /// Longest wait [s] in Quick Stop Active on a ramped stop while the joint still turns. Then the power goes off.
  double quick_stop_ramp_wait_s{ 3.0 };
};

/// @brief Read `rest_time_s` and `drive_action_timeout_s` from `hardware`. Absent ones keep the defaults.
/// @throws std::invalid_argument naming the parameter, for a rest time below 0 or a timeout not above 0.
DriveTiming drive_timing_from(const ParameterMap& hardware);

/// @brief Read `rest_speed_rad_s` and `quick_stop_ramp_wait_s` from a joint's `params`. Absent ones keep the defaults.
/// @throws std::invalid_argument naming the parameter, for a value not above 0.
JointTiming joint_timing_from(const ParameterMap& params);

}  // namespace synapticon_hardware
