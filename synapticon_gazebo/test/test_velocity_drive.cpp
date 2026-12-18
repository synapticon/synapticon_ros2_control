// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief The state machine of VelocityDrive and the velocity it asks of its joint.

#include <cstdint>

#include <gtest/gtest.h>

#include "synapticon_hardware/cia402/state_machine.hpp"
#include "velocity_drive.hpp"

namespace
{
using cia402::DeviceState;
using synapticon_gazebo::VelocityDrive;
using synapticon_gazebo::VelocityDriveSettings;

constexpr double DT = 0.002;  // [s]
constexpr uint16_t SHUTDOWN = 0x0006;
constexpr uint16_t SWITCH_ON = 0x0007;
constexpr uint16_t ENABLE_OPERATION = 0x000F;
constexpr uint16_t QUICK_STOP = 0x0002;
constexpr uint16_t DISABLE_VOLTAGE = 0x0000;

/// Send `controlword` with `target` and step once, with a joint that already follows the demand.
void step(VelocityDrive& drive, uint16_t controlword, double target = 0.0)
{
  drive.command(controlword, target);
  drive.step(DT, drive.velocity_demand());
}

/// Walk `drive` to Operation Enabled, turning at `target` [rad/s].
void enable(VelocityDrive& drive, double target)
{
  step(drive, SHUTDOWN);
  step(drive, SWITCH_ON);
  step(drive, ENABLE_OPERATION, target);
}

TEST(VelocityDrive, ClimbsOneStatePerControlword)
{
  VelocityDrive drive{ {} };
  EXPECT_EQ(cia402::device_state(drive.statusword()), DeviceState::SWITCH_ON_DISABLED);
  step(drive, SHUTDOWN);
  EXPECT_EQ(cia402::device_state(drive.statusword()), DeviceState::READY_TO_SWITCH_ON);
  step(drive, SWITCH_ON);
  EXPECT_EQ(cia402::device_state(drive.statusword()), DeviceState::SWITCHED_ON);
  step(drive, ENABLE_OPERATION);
  EXPECT_EQ(cia402::device_state(drive.statusword()), DeviceState::OPERATION_ENABLED);
}

TEST(VelocityDrive, EnableOperationFromSwitchOnDisabledChangesNothing)
{
  VelocityDrive drive{ {} };
  step(drive, ENABLE_OPERATION, 1.0);
  EXPECT_EQ(drive.device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(drive.velocity_demand(), 0.0);
}

TEST(VelocityDrive, FollowsTheTargetOnlyInOperationEnabled)
{
  VelocityDrive drive{ {} };
  step(drive, SHUTDOWN, 1.5);
  step(drive, SWITCH_ON, 1.5);
  EXPECT_EQ(drive.velocity_demand(), 0.0);
  step(drive, ENABLE_OPERATION, 1.5);
  EXPECT_EQ(drive.velocity_demand(), 1.5);
  step(drive, DISABLE_VOLTAGE, 1.5);
  EXPECT_EQ(drive.device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(drive.velocity_demand(), 0.0);
}

TEST(VelocityDrive, QuickStopBrakesOnTheRampAndStaysEnergised)
{
  VelocityDriveSettings settings;
  settings.quick_stop_deceleration = 10.0;
  VelocityDrive drive{ settings };
  enable(drive, 1.0);
  step(drive, QUICK_STOP, 1.0);
  EXPECT_EQ(drive.device_state(), DeviceState::QUICK_STOP_ACTIVE);
  EXPECT_NEAR(drive.velocity_demand(), 1.0 - 10.0 * DT, 1e-12);
  // 1 rad/s at 10 rad/s^2 takes 0.1 s, so 50 steps.
  for (int i = 0; i < 48; ++i)
  {
    step(drive, QUICK_STOP, 1.0);
  }
  EXPECT_GT(drive.velocity_demand(), 0.0);
  for (int i = 0; i < 50; ++i)
  {
    step(drive, QUICK_STOP, 1.0);
  }
  EXPECT_EQ(drive.velocity_demand(), 0.0);
  EXPECT_EQ(drive.device_state(), DeviceState::QUICK_STOP_ACTIVE);
  step(drive, ENABLE_OPERATION, 1.0);
  EXPECT_EQ(drive.velocity_demand(), 1.0);
}

TEST(VelocityDrive, QuickStopRampStartsAtTheMeasuredSpeed)
{
  VelocityDriveSettings settings;
  settings.quick_stop_deceleration = 10.0;
  VelocityDrive drive{ settings };
  enable(drive, 1.0);
  drive.command(QUICK_STOP, 1.0);
  drive.step(DT, -0.5);
  EXPECT_NEAR(drive.velocity_demand(), -0.5 + 10.0 * DT, 1e-12);
}

TEST(VelocityDrive, OptionCodeTwoDeEnergisesOnceAtRest)
{
  VelocityDriveSettings settings;
  settings.quick_stop_option_code = 2;
  VelocityDrive drive{ settings };
  enable(drive, 1.0);
  step(drive, QUICK_STOP);
  EXPECT_EQ(drive.device_state(), DeviceState::QUICK_STOP_ACTIVE);
  for (int i = 0; i < 100; ++i)
  {
    step(drive, QUICK_STOP);
  }
  EXPECT_EQ(drive.device_state(), DeviceState::SWITCH_ON_DISABLED);
}

TEST(VelocityDrive, OtherOptionCodesDeEnergiseAtOnce)
{
  VelocityDriveSettings settings;
  settings.quick_stop_option_code = 0;
  VelocityDrive drive{ settings };
  enable(drive, 1.0);
  step(drive, QUICK_STOP, 1.0);
  EXPECT_EQ(drive.device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(drive.velocity_demand(), 0.0);
}

}  // namespace
