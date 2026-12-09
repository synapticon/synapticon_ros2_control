// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Elevate Robotics Inc
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief Settings of an EtherCAT HAL that hold for the whole bus, whichever master runs it.

#include <string>

#include "synapticon_hardware/cia402/drive_timing.hpp"
#include "synapticon_hardware/hal_config.hpp"

namespace synapticon_hardware::ethercat
{

/// @brief Bus-wide settings, read from the hardware parameters of the same names.
struct BusConfig
{
  /// Frames per second [Hz]. Also the rate of the distributed clock.
  double control_frequency{ 500.0 };
  /// How long [s] start() gives the drives, once the bus is in OP, to send a statusword other than 0 and to run the
  /// mode of operation of their joint.
  double readiness_timeout_s{ 20.0 };
  /// Keep an impedance joint's target where its quick stop started, for as long as the drive is in Quick Stop
  /// Active. The drive does not brake by itself in that mode. False leaves the drive alone, which helps diagnose it.
  bool quick_stop_hold{ true };
  /// How often bring-up tries an SDO read in all when the master gets no valid answer, and the wait [s] between the
  /// tries. The IgH master answers no read of a drive while it reads that drive's object dictionary after a rescan.
  int sdo_read_attempts{ 5 };
  double sdo_retry_wait_s{ 1.0 };
  /// Bring-up reads the units of the drives twice, this long [s] apart, and refuses a joint whose drive reported
  /// other values the second time. Right after power-on, a drive can report other units for a moment. 0 reads once.
  double units_recheck_wait_s{ 0.5 };
  /// Cycles in a row without a complete exchange (no frame back, or a short working counter) after which read()
  /// fails, until a complete exchange comes back. Fewer are bridged with the last data received. Only a cycle whose
  /// frame was sent counts.
  int max_bad_cycles{ 10 };
  /// Rest time and drive action timeout of the drive logic, see drive_timing_from().
  DriveTiming drive_timing{};
};

/// @brief Read `control_frequency`, `readiness_timeout_s`, `quick_stop_hold`, `sdo_read_attempts`, `sdo_retry_wait_s`,
/// `units_recheck_wait_s`, `max_bad_cycles` and the settings of drive_timing_from() from `hardware`. Absent ones keep
/// the defaults of BusConfig.
/// @throws std::invalid_argument for a number that is not above 0 (`units_recheck_wait_s`, `rest_time_s`: below 0), a
/// count below 1, or a flag that is not one.
BusConfig bus_from(const ParameterMap& hardware);

/// @brief The number in `text`, when it is finite and greater than 0.
/// @throws std::invalid_argument otherwise.
double positive(const std::string& text);

}  // namespace synapticon_hardware::ethercat
