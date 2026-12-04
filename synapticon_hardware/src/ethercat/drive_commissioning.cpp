// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief Changes to a drive's commissioning over SDO, for the drive_commission tool.

#include "synapticon_hardware/ethercat/drive_commissioning.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <sstream>

#include "synapticon_hardware/ethercat/drive_units.hpp"

namespace synapticon_hardware::ethercat
{

namespace
{
/// The abort codes with which a drive says it does not have an object: no object, no subindex, and the general
/// error that SOMANET firmware gives for some objects it lacks.
constexpr uint32_t ABORTS_FOR_MISSING[] = { 0x06020000, 0x06090011, 0x08000000 };
constexpr uint8_t REVOLUTIONS = 0xB4;
constexpr uint8_t PER_MINUTE = 0x47;
constexpr uint8_t PER_SECOND = 0x03;
/// The largest change rounding may make to a converted value.
constexpr double MAX_ROUNDING = 0.01;

/// @brief A stored object whose unit follows the velocity unit (0x60A9), as the drive's ESI describes it.
struct VelocityDependent
{
  CoeAddress object;
  const char* name;
  const char* type;
  /// The value is in velocity units only with the cascaded position controller, and in mNm otherwise.
  bool cascaded_only{ false };
  /// Bring-up relies on it, so a drive without it cannot change its unit.
  bool required{ false };
};

/// The stored objects that follow the velocity unit: velocities, and accelerations in velocity units per second.
/// Live values (actual, demand, target) are left out, as they are not stored. The list matches the ESI of firmware
/// 5.6.11, which gives the control loop gains in fixed units (rpm and mNm), not in the velocity unit.
constexpr VelocityDependent VELOCITY_DEPENDENTS[] = {
  { { 0x606D, 0 }, "velocity window", "uint16" },
  { { 0x606F, 0 }, "velocity threshold", "uint16" },
  { { 0x607F, 0 }, "max profile velocity", "uint32" },
  { { 0x6080, 0 }, "max motor speed", "uint32", false, true },
  { { 0x6081, 0 }, "profile velocity", "uint32" },
  { { 0x6082, 0 }, "end velocity", "uint32" },
  { { 0x6099, 1 }, "homing speed, search for switch", "uint32" },
  { { 0x6099, 2 }, "homing speed, search for zero", "uint32" },
  { { 0x2013, 2 }, "gain scheduling, threshold velocity 0", "uint32" },
  { { 0x2013, 11 }, "gain scheduling, threshold velocity 1", "uint32" },
  { { 0x2018, 1 }, "velocity following error window", "uint16" },
  { { 0x6083, 0 }, "profile acceleration", "uint32" },
  { { 0x6084, 0 }, "profile deceleration", "uint32" },
  { { 0x6085, 0 }, "quick stop deceleration", "uint32", false, true },
  { { 0x609A, 0 }, "homing acceleration", "uint32" },
  { { 0x60C5, 0 }, "max acceleration", "uint32" },
  { { 0x60C6, 0 }, "max deceleration", "uint32" },
  { { 0x2012, 4 }, "position loop integral limit", "uint32", true },
  { { 0x2013, 6 }, "gain scheduling, position loop integral limit 0", "uint32", true },
  { { 0x2013, 15 }, "gain scheduling, position loop integral limit 1", "uint32", true },
};

/// The integral limit value that switches the limit off.
constexpr int64_t INTEGRAL_LIMIT_OFF = std::numeric_limits<int32_t>::max();

/// @brief The torque sensor setup without a physical sensor.
struct SensorSetting
{
  CoeAddress object;
  const char* name;
  const char* type;
  int64_t value;  ///< the bits of the value for `float32`
};

constexpr SensorSetting NO_SENSOR_SETUP[] = {
  { { 0x2150, 1 }, "torque sensor type (1: Analog Input)", "uint8", 1 },
  { { 0x2150, 2 }, "torque sensor polarity (0: normal)", "uint8", 0 },
  { { 0x2150, 3 }, "torque sensor channel", "uint8", 1 },
  { { 0x2150, 4 }, "torque sensor gain", "float32", 0 },  // the bits of 0.0f
};
constexpr CoeAddress SENSOR_GAIN{ 0x2150, 4 };

std::string object_text(CoeAddress object)
{
  char text[16];
  std::snprintf(text, sizeof(text), "0x%04X:%u", object.index, object.subindex);
  return text;
}

/// The bytes of `object` from the drive, at most `capacity`. Empty on failure, with the drive's abort code in
/// `abort_code` and the reason in `error`.
std::optional<std::vector<uint8_t>> read_bytes(const SdoReader& sdo, uint16_t position, CoeAddress object,
                                               std::size_t capacity, uint32_t& abort_code, std::string& error)
{
  std::vector<uint8_t> bytes(capacity, 0);
  std::size_t received = 0;
  abort_code = 0;
  if (const int code = sdo.upload(position, object.index, object.subindex, bytes, received, abort_code); code != 0)
  {
    char text[96];
    std::snprintf(text, sizeof(text), "cannot read %s: master error %d, abort code 0x%08X", object_text(object).c_str(),
                  code, abort_code);
    error = text;
    return std::nullopt;
  }
  bytes.resize(std::min(received, capacity));
  return bytes;
}

/// The size in bytes of `type`.
std::size_t type_size(const std::string& type)
{
  if (type == "uint8" || type == "int8")
  {
    return 1;
  }
  return type == "uint16" || type == "int16" ? 2 : 4;
}

/// The value of `bytes` of `type`, a `float32` as its bits.
int64_t value_of(const std::vector<uint8_t>& bytes, const std::string& type)
{
  return raw_value(bytes, type == "float32" ? "uint32" : type);
}

/// The bytes of `value` of `type`, a `float32` from its bits.
std::vector<uint8_t> bytes_of(int64_t value, const std::string& type)
{
  return raw_bytes(value, type == "float32" ? "uint32" : type);
}

/// The value of `object` of `type`. Empty when the drive does not have it (`missing` set) or the read fails (with
/// `error`).
std::optional<int64_t> read_value(const SdoReader& sdo, uint16_t position, CoeAddress object, const std::string& type,
                                  bool& missing, std::string& error)
{
  uint32_t abort_code = 0;
  const auto bytes = read_bytes(sdo, position, object, type_size(type), abort_code, error);
  missing = !bytes && std::find(std::begin(ABORTS_FOR_MISSING), std::end(ABORTS_FOR_MISSING), abort_code) !=
                          std::end(ABORTS_FOR_MISSING);
  return bytes ? std::optional(value_of(*bytes, type)) : std::nullopt;
}

/// The largest value of the unsigned `type`.
int64_t type_max(const std::string& type)
{
  return (int64_t{ 1 } << (8 * type_size(type))) - 1;
}

/// The plan for one stored velocity-dependent value: `now` times `factor`, unless it stays or blocks.
PlannedValue convert(const VelocityDependent& entry, int64_t now, double factor, bool cascaded)
{
  PlannedValue value{ entry.object, entry.name, entry.type, now, now, "", false, true };
  if (entry.cascaded_only && !cascaded)
  {
    value.note = "stays: in mNm with the simple PID position controller (0x2002)";
    return value;
  }
  if (now == type_max(entry.type) || (entry.cascaded_only && now == INTEGRAL_LIMIT_OFF))
  {
    value.note = "stays: the largest value means no limit";
    return value;
  }
  const double exact = static_cast<double>(now) * factor;
  value.planned = std::llround(exact);
  if (value.planned > type_max(entry.type))
  {
    value.note = std::string("does not fit ") + entry.type + " (" + std::to_string(type_max(entry.type)) + " at most)";
    value.blocks = true;
  }
  else if (now != 0 && value.planned == 0)
  {
    value.note = "would round to 0";
    value.blocks = true;
  }
  else if (exact != 0.0 && std::abs(static_cast<double>(value.planned) - exact) > MAX_ROUNDING * std::abs(exact))
  {
    value.note = "rounding changes it by more than 1 %";
    value.blocks = true;
  }
  return value;
}

/// The value of `object` of `type` as text for read_commissioning(), or "not readable".
std::string shown(const SdoReader& sdo, uint16_t position, CoeAddress object, const std::string& type)
{
  bool missing = false;
  std::string error;
  const auto value = read_value(sdo, position, object, type, missing, error);
  return value ? value_text(*value, type) : (missing ? "not on this drive" : "not readable");
}

std::string hex_code(uint16_t code)
{
  char text[8];
  std::snprintf(text, sizeof(text), "0x%04X", code);
  return text;
}

/// The OP check of `steps`, with one fault reset. True when the drive runs.
bool runs_in_op(const ChangeSteps& steps, std::ostream& out, std::ostream& err)
{
  uint16_t error_code = 0;
  OpCheck result = steps.run_in_op(error_code);
  if (result == OpCheck::FAULT)
  {
    out << "The drive faulted in OP (error code " << hex_code(error_code) << "). Resetting the fault and checking "
        << "again.\n";
    std::string error;
    if (!steps.reset_fault(error))
    {
      err << error << "\n";
      return false;
    }
    result = steps.run_in_op(error_code);
  }
  if (result == OpCheck::FAULT)
  {
    err << "The drive faults in OP again with error code " << hex_code(error_code)
        << ": it does not accept its settings.\n";
  }
  else if (result == OpCheck::NO_RUN)
  {
    err << "The drive did not run in OP, so its settings are not confirmed.\n";
  }
  return result == OpCheck::RUNS;
}

/// The firmware version string (0x100A), or "not readable".
std::string firmware_version(const SdoReader& sdo, uint16_t position)
{
  uint32_t abort_code = 0;
  std::string error;
  const auto bytes = read_bytes(sdo, position, coe::SOFTWARE_VERSION, 64, abort_code, error);
  if (!bytes)
  {
    return "not readable";
  }
  std::string text(bytes->begin(), bytes->end());
  return text.substr(0, text.find('\0'));
}
}  // namespace

std::optional<uint32_t> parse_velocity_unit(const std::string& text)
{
  if (text.rfind("0x", 0) == 0 || text.rfind("0X", 0) == 0)
  {
    std::size_t used = 0;
    unsigned long raw = 0;
    try
    {
      raw = std::stoul(text, &used, 16);
    }
    catch (const std::exception&)
    {
      return std::nullopt;
    }
    if (used != text.size() || raw > UINT32_MAX || !velocity_step(static_cast<uint32_t>(raw)))
    {
      return std::nullopt;
    }
    return static_cast<uint32_t>(raw);
  }
  const std::pair<const char*, int8_t> prefixes[] = { { "", 0 }, { "0.1", -1 }, { "0.01", -2 }, { "0.001", -3 } };
  const std::pair<const char*, uint8_t> times[] = { { "rpm", PER_MINUTE }, { "rps", PER_SECOND } };
  for (const auto& [prefix, exponent] : prefixes)
  {
    for (const auto& [time_name, time] : times)
    {
      if (text == std::string(prefix) + time_name)
      {
        return (static_cast<uint32_t>(static_cast<uint8_t>(exponent)) << 24) | (uint32_t{ REVOLUTIONS } << 16) |
               (uint32_t{ time } << 8);
      }
    }
  }
  return std::nullopt;
}

std::string velocity_unit_name(uint32_t velocity_unit)
{
  for (const char* candidate : { "rpm", "0.1rpm", "0.01rpm", "0.001rpm", "rps", "0.1rps", "0.01rps", "0.001rps" })
  {
    if (parse_velocity_unit(candidate) == velocity_unit)
    {
      std::string name = candidate;
      const auto split = name.find('r');
      return split == 0 ? name : name.substr(0, split) + " " + name.substr(split);
    }
  }
  char text[16];
  std::snprintf(text, sizeof(text), "0x%08X", velocity_unit);
  return text;
}

std::string value_text(int64_t value, const std::string& type)
{
  if (type != "float32")
  {
    return std::to_string(value);
  }
  const auto bits = static_cast<uint32_t>(value);
  float number = 0.0f;
  std::memcpy(&number, &bits, sizeof(number));
  std::ostringstream text;
  text << number;
  return text.str();
}

bool possible(const std::vector<PlannedValue>& plan)
{
  for (const auto& value : plan)
  {
    if (value.blocks)
    {
      return false;
    }
  }
  return true;
}

bool same_values(const std::vector<PlannedValue>& first, const std::vector<PlannedValue>& second)
{
  return std::equal(first.begin(), first.end(), second.begin(), second.end(), [](const auto& a, const auto& b) {
    return a.object.index == b.object.index && a.object.subindex == b.object.subindex && a.now == b.now &&
           a.on_drive == b.on_drive;
  });
}

std::optional<std::vector<PlannedValue>> plan_velocity_unit(const SdoReader& sdo, uint16_t position, uint32_t new_unit,
                                                            std::string& error)
{
  bool missing = false;
  const auto unit = read_value(sdo, position, coe::VELOCITY_UNIT, "uint32", missing, error);
  if (!unit)
  {
    return std::nullopt;
  }
  const auto step_now = velocity_step(static_cast<uint32_t>(*unit));
  const auto step_new = velocity_step(new_unit);
  for (const auto& [step, raw] :
       { std::pair{ step_now, static_cast<uint32_t>(*unit) }, std::pair{ step_new, new_unit } })
  {
    if (!step)
    {
      error = "the velocity unit " + velocity_unit_name(raw) + " is not one the stack understands";
      return std::nullopt;
    }
  }
  const auto strategy = read_value(sdo, position, POSITION_CONTROL_STRATEGY, "uint16", missing, error);
  const bool cascaded = strategy == CASCADED_POSITION_CONTROL;

  std::vector<PlannedValue> plan{ { coe::VELOCITY_UNIT, "velocity unit", "uint32", *unit, new_unit, "", false, true } };
  for (const auto& entry : VELOCITY_DEPENDENTS)
  {
    const auto now = read_value(sdo, position, entry.object, entry.type, missing, error);
    if (!now && missing)
    {
      plan.push_back({ entry.object, entry.name, entry.type, 0, 0, "", entry.required, false });
      plan.back().note =
          entry.required ? "the drive does not answer it, but bring-up needs it" : "not on this drive, not converted";
      continue;
    }
    if (!now)
    {
      return std::nullopt;
    }
    PlannedValue value = convert(entry, *now, *step_now / *step_new, cascaded);
    if (entry.cascaded_only && !strategy)
    {
      value.planned = value.now;
      value.note = "its unit depends on the position control strategy (0x2002), which is not readable";
      value.blocks = true;
    }
    plan.push_back(value);
  }
  error.clear();
  return plan;
}

std::optional<std::vector<PlannedValue>> plan_torque_sensor(const SdoReader& sdo, uint16_t position, std::string& error)
{
  std::vector<PlannedValue> plan;
  for (const auto& setting : NO_SENSOR_SETUP)
  {
    bool missing = false;
    const auto now = read_value(sdo, position, setting.object, setting.type, missing, error);
    if (!now)
    {
      return std::nullopt;
    }
    PlannedValue value{ setting.object, setting.name, setting.type, *now, setting.value, "", false, true };
    if (setting.object.index == SENSOR_GAIN.index && setting.object.subindex == SENSOR_GAIN.subindex && value.changes())
    {
      value.planned = value.now;
      value.note = "a gain is set, so the drive has a physical torque sensor: set it up from its data sheet";
      value.blocks = true;
    }
    plan.push_back(value);
  }
  return plan;
}

bool apply_plan(const SdoReader& sdo, const SdoWriter& writer, uint16_t position, const std::vector<PlannedValue>& plan,
                std::string& error)
{
  for (const auto& value : plan)
  {
    if (!value.changes())
    {
      continue;
    }
    const std::string object = object_text(value.object) + " (" + value.name + ")";
    uint32_t abort_code = 0;
    if (const int code = writer.download(position, value.object.index, value.object.subindex,
                                         bytes_of(value.planned, value.type), abort_code);
        code != 0)
    {
      char text[64];
      std::snprintf(text, sizeof(text), ": master error %d, abort code 0x%08X", code, abort_code);
      error = "the drive refused " + object + text;
      return false;
    }
    bool missing = false;
    const auto back = read_value(sdo, position, value.object, value.type, missing, error);
    if (!back)
    {
      error = object + " was written but " + error;
      return false;
    }
    if (*back != value.planned)
    {
      error = object + " reads back " + value_text(*back, value.type) + " instead of " +
              value_text(value.planned, value.type);
      return false;
    }
  }
  return true;
}

bool reset_fault(const SdoWriter& writer, uint16_t position, std::string& error)
{
  constexpr uint16_t CONTROLWORD = 0x6040;
  constexpr uint16_t FAULT_RESET = 0x0080;
  for (const uint16_t controlword : { FAULT_RESET, uint16_t{ 0 } })  // the reset acts on the rising edge
  {
    uint32_t abort_code = 0;
    if (const int code = writer.download(position, CONTROLWORD, 0, raw_bytes(controlword, "uint16"), abort_code);
        code != 0)
    {
      char text[96];
      std::snprintf(text, sizeof(text), "the drive did not take the fault reset: master error %d, abort code 0x%08X",
                    code, abort_code);
      error = text;
      return false;
    }
  }
  return true;
}

bool store_settings(const SdoWriter& writer, uint16_t position, std::string& error)
{
  uint32_t abort_code = 0;
  const int code = writer.download(position, STORE_ALL_SETTINGS.index, STORE_ALL_SETTINGS.subindex,
                                   raw_bytes(STORE_SIGNATURE, "uint32"), abort_code);
  if (code != 0)
  {
    char text[96];
    std::snprintf(text, sizeof(text), "the drive did not store its settings: master error %d, abort code 0x%08X", code,
                  abort_code);
    error = text;
    return false;
  }
  return true;
}

bool commit_change(const std::vector<PlannedValue>& plan, bool store, const ChangeSteps& steps, std::ostream& out,
                   std::ostream& err)
{
  const bool changes = std::any_of(plan.begin(), plan.end(), [](const auto& value) { return value.changes(); });
  if (!changes && !store)
  {
    out << "The drive already has these settings, nothing to change.\n";
    return true;
  }
  std::string error;
  if (!changes)
  {
    out << "The drive already holds these settings. Checking and storing them.\n";
  }
  else if (!steps.apply(error))
  {
    err << "Applying failed: " << error << "\nPower-cycle the drive to undo what was written.\n";
    return false;
  }
  else
  {
    out << "Written to the drive's working memory. A power cycle undoes it.\n";
  }
  if (steps.run_in_op)
  {
    if (!runs_in_op(steps, out, err))
    {
      err << "Nothing was stored. Power-cycle the drive to undo the change.\n";
      return false;
    }
    out << "The drive runs in OP with these settings.\n";
  }
  if (!store)
  {
    return true;
  }
  if (!steps.store(error))
  {
    err << error << "\n";
    return false;
  }
  out << "Stored: the drive keeps these settings after a power cycle.\n";
  return true;
}

std::vector<std::pair<std::string, std::string>> read_commissioning(const SdoReader& sdo, uint16_t position)
{
  std::vector<std::pair<std::string, std::string>> rows;
  rows.emplace_back("firmware (0x100A)", firmware_version(sdo, position));

  bool missing = false;
  std::string error;
  const auto unit = read_value(sdo, position, coe::VELOCITY_UNIT, "uint32", missing, error);
  std::string unit_text = "not readable";
  if (unit)
  {
    const auto step = velocity_step(static_cast<uint32_t>(*unit));
    std::ostringstream text;
    text << velocity_unit_name(static_cast<uint32_t>(*unit));
    if (step)
    {
      text << ", one step is " << *step << " rad/s";
    }
    else
    {
      text << ", not understood by the stack";
    }
    unit_text = text.str();
  }
  rows.emplace_back("velocity unit (0x60A9)", unit_text);

  const auto feed = read_value(sdo, position, coe::FEED_CONSTANT_FEED, "uint32", missing, error);
  rows.emplace_back("feed constant (0x6092:1)",
                    !feed ? (missing ? "not on this drive" : "not readable") :
                            (*feed == FEED_CONSTANT_DISABLED ? "disabled" : std::to_string(*feed)));

  const std::pair<const char*, std::pair<CoeAddress, const char*>> plain[] = {
    { "position encoder (0x2012:9)", { coe::POSITION_ENCODER, "uint8" } },
    { "commutation encoder (0x2010:12)", { coe::COMMUTATION_ENCODER, "uint8" } },
    { "encoder 1 counts per turn (0x2110:3)", { coe::ENCODER_1_RESOLUTION, "uint32" } },
    { "encoder 2 counts per turn (0x2112:3)", { coe::ENCODER_2_RESOLUTION, "uint32" } },
    { "gear ratio, motor turns (0x6091:1)", { coe::GEAR_MOTOR_REVOLUTIONS, "uint32" } },
    { "gear ratio, shaft turns (0x6091:2)", { coe::GEAR_SHAFT_REVOLUTIONS, "uint32" } },
    { "rated torque, mNm (0x6076)", { coe::RATED_TORQUE, "uint32" } },
    { "max motor speed, velocity units (0x6080)", { { 0x6080, 0 }, "uint32" } },
    { "quick stop option code (0x605A)", { coe::QUICK_STOP_OPTION, "int16" } },
    { "quick stop deceleration, velocity units/s (0x6085)", { coe::QUICK_STOP_DECELERATION, "uint32" } },
    { "position control strategy (0x2002)", { POSITION_CONTROL_STRATEGY, "uint16" } },
    { "torque sensor type (0x2150:1)", { coe::TORQUE_SENSOR_TYPE, "uint8" } },
    { "brake release strategy (0x2004:4)", { { 0x2004, 4 }, "uint8" } },
    { "controller disable delay, ms (0x2004:5)", { { 0x2004, 5 }, "uint16" } },
  };
  for (const auto& [name, read] : plain)
  {
    rows.emplace_back(name, shown(sdo, position, read.first, read.second));
  }
  return rows;
}

}  // namespace synapticon_hardware::ethercat
