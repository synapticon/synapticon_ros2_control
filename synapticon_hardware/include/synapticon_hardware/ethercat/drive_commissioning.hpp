// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief Changes to a drive's commissioning over SDO, for the drive_commission tool. Bring-up never uses them.
///
/// Each change is planned first: the drive's values now and after the change, with a note on every value that stays
/// or blocks the change. Only a plan without blocking values may be applied. Applying writes to the drive's working
/// memory, so a power cycle undoes it until store_settings() saves it.

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "synapticon_hardware/ethercat/coe_objects.hpp"
#include "synapticon_hardware/ethercat/drive_checks.hpp"

namespace synapticon_hardware::ethercat
{

/// UDINT, written with STORE_SIGNATURE: the drive saves every setting it holds.
inline constexpr CoeAddress STORE_ALL_SETTINGS{ 0x1010, 1 };
/// "save" backwards in ASCII, the value that makes 0x1010:1 store.
inline constexpr uint32_t STORE_SIGNATURE = 0x65766173;
/// UINT, the position controller: 1 a simple PID, 2 cascaded with a velocity loop.
inline constexpr CoeAddress POSITION_CONTROL_STRATEGY{ 0x2002, 0 };
/// The value of POSITION_CONTROL_STRATEGY for the cascaded position controller.
inline constexpr uint32_t CASCADED_POSITION_CONTROL = 2;

/// The velocity unit (0x60A9) for `text`: "rpm" or "rps", optionally after a power of ten ("0.01rpm", "0.001rps"), or
/// a raw value ("0xFEB44700"). Nothing when it is malformed or velocity_step() does not understand it.
std::optional<uint32_t> parse_velocity_unit(const std::string& text);

/// `velocity_unit` in words, for example "0.01 rpm". The raw value in hex when it is not one parse_velocity_unit()
/// would give.
std::string velocity_unit_name(uint32_t velocity_unit);

/// @brief One object of a planned change, with its value now and after the change.
///
/// Integer objects hold their value in `now` and `planned`, a `float32` object the bits of its value.
struct PlannedValue
{
  CoeAddress object{ 0, 0 };
  std::string name;
  std::string type;  ///< `uint8` to `uint32`, `int8` to `int32` or `float32`
  int64_t now{ 0 };
  int64_t planned{ 0 };
  std::string note;      ///< why the value stays or cannot change, empty otherwise
  bool blocks{ false };  ///< the change must not go ahead because of this value

  bool changes() const
  {
    return planned != now;
  }
};

/// `value` of `type` as text, a `float32` as its number.
std::string value_text(int64_t value, const std::string& type);

/// True when no value of `plan` blocks it.
bool possible(const std::vector<PlannedValue>& plan);

/// True when `first` and `second` hold the same objects with the same values now. Two plans of the same change made a
/// moment apart differ when the drive's values changed in between, for example while it boots.
bool same_values(const std::vector<PlannedValue>& first, const std::vector<PlannedValue>& second);

/// @brief Plan a change of the velocity unit of the drive at ring `position` to `new_unit`.
///
/// The first entry is the unit (0x60A9) itself, then every stored value whose unit follows it, converted to the new
/// unit and rounded. Objects the drive does not have are left out. A value at the largest number of its type means
/// "no limit" and stays. The position loop integral limits follow the velocity unit only with the cascaded position
/// controller, and stay otherwise. A value blocks the change when it no longer fits its type, rounds to 0 or moves by
/// more than one percent. Empty, with the reason in `error`, when a read fails or the drive's unit is not understood.
std::optional<std::vector<PlannedValue>> plan_velocity_unit(const SdoReader& sdo, uint16_t position, uint32_t new_unit,
                                                            std::string& error);

/// @brief Plan the torque sensor setup for a drive without a physical torque sensor: type Analog Input, polarity
/// normal, channel 1 and gain 0, so that the drive works with the motor torque. Impedance mode needs this.
///
/// A sensor gain other than 0 blocks the plan: the drive then has a real sensor, which needs its own data. Empty,
/// with the reason in `error`, when a read fails.
std::optional<std::vector<PlannedValue>> plan_torque_sensor(const SdoReader& sdo, uint16_t position, std::string& error);

/// Write every value of `plan` that changes, in its order, and read each one back. False, with the object and the
/// reason in `error`, at the first write the drive refuses or the first value that reads back different.
bool apply_plan(const SdoReader& sdo, const SdoWriter& writer, uint16_t position, const std::vector<PlannedValue>& plan,
                std::string& error);

/// Clear a fault of the drive at ring `position` through its controlword (0x6040) over SDO, for a bus that is not
/// started. False with the reason in `error`.
bool reset_fault(const SdoWriter& writer, uint16_t position, std::string& error);

/// Make the drive at ring `position` store every setting it holds (0x1010:1). False with the reason in `error`.
bool store_settings(const SdoWriter& writer, uint16_t position, std::string& error);

/// @brief The commissioning the stack relies on, as name and value pairs for a table: firmware, units, encoders,
/// gear ratio, rated torque, how the drive stops, the torque sensor and the brake. Values that cannot be read say so.
std::vector<std::pair<std::string, std::string>> read_commissioning(const SdoReader& sdo, uint16_t position);

}  // namespace synapticon_hardware::ethercat
