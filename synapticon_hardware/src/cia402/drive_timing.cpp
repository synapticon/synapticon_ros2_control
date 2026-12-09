// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief Reading the standstill and time limit settings of the CiA 402 drive logic.

#include "synapticon_hardware/cia402/drive_timing.hpp"

#include <string>

namespace synapticon_hardware
{

DriveTiming drive_timing_from(const ParameterMap& hardware)
{
  DriveTiming timing;
  if (const std::string text = param_or(hardware, "rest_time_s"); !text.empty())
  {
    timing.rest_time_s = read_non_negative("rest_time_s", "s", text);
  }
  timing.drive_action_timeout_s = read_positive_or(
      "drive_action_timeout_s", "s", param_or(hardware, "drive_action_timeout_s"), timing.drive_action_timeout_s);
  return timing;
}

JointTiming joint_timing_from(const ParameterMap& params)
{
  JointTiming timing;
  timing.rest_speed_rad_s =
      read_positive_or("rest_speed_rad_s", "rad/s", param_or(params, "rest_speed_rad_s"), timing.rest_speed_rad_s);
  timing.quick_stop_ramp_wait_s = read_positive_or(
      "quick_stop_ramp_wait_s", "s", param_or(params, "quick_stop_ramp_wait_s"), timing.quick_stop_ramp_wait_s);
  return timing;
}

}  // namespace synapticon_hardware
