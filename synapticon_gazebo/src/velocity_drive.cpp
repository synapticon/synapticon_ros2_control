// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief VelocityDrive: the CiA 402 state machine and the velocity demand of a simulated drive in CSV.

#include "velocity_drive.hpp"

#include <cmath>
#include <cstdint>

namespace synapticon_gazebo
{

namespace
{
using cia402::DeviceState;

constexpr double REST_SPEED = 1e-3;            // [rad/s] below this the joint counts as at rest
constexpr double OPTION_TWO_REST_TIME = 0.05;  // [s] at rest before option code 2 de-energises

/// The controlword commands of CiA 402, over the bits each one owns.
bool is_disable_voltage(uint16_t cw)
{
  return (cw & 0x0002u) == 0u;
}
bool is_quick_stop(uint16_t cw)
{
  return (cw & 0x0006u) == 0x0002u;
}
bool is_shutdown(uint16_t cw)
{
  return (cw & 0x0007u) == 0x0006u;
}
bool is_switch_on(uint16_t cw)
{
  return (cw & 0x000Fu) == 0x0007u;
}
bool is_enable_operation(uint16_t cw)
{
  return (cw & 0x000Fu) == 0x000Fu;
}
}  // namespace

VelocityDrive::VelocityDrive(const VelocityDriveSettings& settings) : settings_(settings)
{
}

void VelocityDrive::command(uint16_t controlword, double target_velocity)
{
  controlword_ = controlword;
  target_ = target_velocity;
}

void VelocityDrive::step(double dt, double measured_velocity)
{
  const DeviceState before = state_;
  apply_controlword();
  stopped_time_ = std::abs(measured_velocity) < REST_SPEED ? stopped_time_ + dt : 0.0;

  switch (state_)
  {
    case DeviceState::OPERATION_ENABLED:
      demand_ = target_;
      break;
    case DeviceState::QUICK_STOP_ACTIVE:
    {
      // The ramp starts at the speed the joint has when the stop begins.
      const double from = before == DeviceState::QUICK_STOP_ACTIVE ? demand_ : measured_velocity;
      const double change = settings_.quick_stop_deceleration * dt;
      demand_ = std::abs(from) <= change ? 0.0 : from - std::copysign(change, from);
      if (settings_.quick_stop_option_code == 2 && demand_ == 0.0 && stopped_time_ >= OPTION_TWO_REST_TIME)
      {
        state_ = DeviceState::SWITCH_ON_DISABLED;
      }
      break;
    }
    default:
      demand_ = 0.0;
      break;
  }
}

void VelocityDrive::apply_controlword()
{
  const uint16_t cw = controlword_;
  switch (state_)
  {
    case DeviceState::SWITCH_ON_DISABLED:
      if (is_shutdown(cw))
      {
        state_ = DeviceState::READY_TO_SWITCH_ON;
      }
      return;
    case DeviceState::READY_TO_SWITCH_ON:
    case DeviceState::SWITCHED_ON:
      if (is_disable_voltage(cw) || is_quick_stop(cw))
      {
        state_ = DeviceState::SWITCH_ON_DISABLED;
      }
      else if (state_ == DeviceState::READY_TO_SWITCH_ON && is_switch_on(cw))
      {
        state_ = DeviceState::SWITCHED_ON;
      }
      else if (state_ == DeviceState::SWITCHED_ON && is_enable_operation(cw))
      {
        state_ = DeviceState::OPERATION_ENABLED;
      }
      else if (state_ == DeviceState::SWITCHED_ON && is_shutdown(cw))
      {
        state_ = DeviceState::READY_TO_SWITCH_ON;
      }
      return;
    case DeviceState::OPERATION_ENABLED:
      if (is_disable_voltage(cw))
      {
        state_ = DeviceState::SWITCH_ON_DISABLED;
      }
      else if (is_quick_stop(cw))
      {
        const int code = settings_.quick_stop_option_code;
        state_ = (code == 6 || code == 2) ? DeviceState::QUICK_STOP_ACTIVE : DeviceState::SWITCH_ON_DISABLED;
      }
      else if (is_switch_on(cw))
      {
        state_ = DeviceState::SWITCHED_ON;
      }
      else if (is_shutdown(cw))
      {
        state_ = DeviceState::READY_TO_SWITCH_ON;
      }
      return;
    case DeviceState::QUICK_STOP_ACTIVE:
      if (is_disable_voltage(cw))
      {
        state_ = DeviceState::SWITCH_ON_DISABLED;
      }
      else if (is_enable_operation(cw))
      {
        state_ = DeviceState::OPERATION_ENABLED;
      }
      return;
    default:
      return;
  }
}

uint16_t VelocityDrive::statusword() const
{
  switch (state_)
  {
    case DeviceState::READY_TO_SWITCH_ON:
      return 0x0021;
    case DeviceState::SWITCHED_ON:
      return 0x0023;
    case DeviceState::OPERATION_ENABLED:
      return 0x0037;  // with voltage enabled, bit 4
    case DeviceState::QUICK_STOP_ACTIVE:
      return 0x0017;
    default:
      return 0x0040;  // Switch On Disabled
  }
}

}  // namespace synapticon_gazebo
