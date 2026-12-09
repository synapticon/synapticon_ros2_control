// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief Reading the standstill and time limit settings of the CiA 402 drive logic.

#include <stdexcept>
#include <string>

#include <gtest/gtest.h>

#include "synapticon_hardware/cia402/drive_timing.hpp"

namespace
{
using synapticon_hardware::drive_timing_from;
using synapticon_hardware::joint_timing_from;
using synapticon_hardware::ParameterMap;

TEST(DriveTiming, EverySettingHasADefault)
{
  const auto robot = drive_timing_from({});
  EXPECT_DOUBLE_EQ(robot.rest_time_s, 0.05);
  EXPECT_DOUBLE_EQ(robot.drive_action_timeout_s, 5.0);
  const auto joint = joint_timing_from({});
  EXPECT_DOUBLE_EQ(joint.rest_speed_rad_s, 0.1);
  EXPECT_DOUBLE_EQ(joint.quick_stop_ramp_wait_s, 3.0);
}

TEST(DriveTiming, ReadsEverySetting)
{
  const auto robot = drive_timing_from({ { "rest_time_s", "0" }, { "drive_action_timeout_s", "7.5" } });
  EXPECT_DOUBLE_EQ(robot.rest_time_s, 0.0);
  EXPECT_DOUBLE_EQ(robot.drive_action_timeout_s, 7.5);
  const auto joint = joint_timing_from({ { "rest_speed_rad_s", "0.02" }, { "quick_stop_ramp_wait_s", "10" } });
  EXPECT_DOUBLE_EQ(joint.rest_speed_rad_s, 0.02);
  EXPECT_DOUBLE_EQ(joint.quick_stop_ramp_wait_s, 10.0);
}

TEST(DriveTiming, AnEmptyValueKeepsTheDefault)
{
  EXPECT_DOUBLE_EQ(drive_timing_from({ { "rest_time_s", "" } }).rest_time_s, 0.05);
  EXPECT_DOUBLE_EQ(joint_timing_from({ { "rest_speed_rad_s", "" } }).rest_speed_rad_s, 0.1);
}

/// The error of `read` names `name`.
template <typename ReadFn>
void expect_refused(ReadFn read, const ParameterMap& params, const std::string& name)
{
  try
  {
    read(params);
    ADD_FAILURE() << "no exception for " << name << " = '" << params.at(name) << "'";
  }
  catch (const std::invalid_argument& e)
  {
    EXPECT_NE(std::string(e.what()).find(name), std::string::npos) << e.what();
  }
}

TEST(DriveTiming, RefusesInvalidRobotSettings)
{
  for (const char* text : { "-0.01", "nan", "later" })
  {
    expect_refused(drive_timing_from, { { "rest_time_s", text } }, "rest_time_s");
  }
  for (const char* text : { "0", "-1", "inf", "5s" })
  {
    expect_refused(drive_timing_from, { { "drive_action_timeout_s", text } }, "drive_action_timeout_s");
  }
}

TEST(DriveTiming, RefusesInvalidJointSettings)
{
  for (const char* text : { "0", "-0.1", "nan", "slow" })
  {
    expect_refused(joint_timing_from, { { "rest_speed_rad_s", text } }, "rest_speed_rad_s");
    expect_refused(joint_timing_from, { { "quick_stop_ramp_wait_s", text } }, "quick_stop_ramp_wait_s");
  }
}

}  // namespace
