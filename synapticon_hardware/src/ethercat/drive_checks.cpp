// SPDX-License-Identifier: MIT
// Copyright (c) 2025 Elevate Robotics Inc
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief The SDO reads of an EtherCAT bring-up: unit factors, first streamed values, and the checks on the drives.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <numbers>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <rclcpp/rclcpp.hpp>

#include "synapticon_hardware/ethercat/coe_objects.hpp"
#include "synapticon_hardware/ethercat/drive_checks.hpp"
#include "synapticon_hardware/ethercat/firmware_version.hpp"
#include "synapticon_hardware/ethercat/pdo_channels.hpp"
#include "framed_report.hpp"

namespace synapticon_hardware::ethercat
{

namespace
{
/// The drive's abort code for an object it does not have.
constexpr uint32_t ABORT_NO_OBJECT = 0x06020000;

/// The bytes of `object`, at most `capacity` of them. On failure the result is empty, and a warning is logged unless
/// the caller takes the drive's abort code in `abort_out` to decide itself.
std::optional<std::vector<uint8_t>> upload(const SdoReader& sdo, const rclcpp::Logger& logger, uint16_t position,
                                           CoeAddress object, std::size_t capacity, uint32_t* abort_out = nullptr)
{
  std::vector<uint8_t> bytes(capacity, 0);
  std::size_t received = 0;
  uint32_t abort_code = 0;
  if (const int error = sdo.upload(position, object.index, object.subindex, bytes, received, abort_code); error != 0)
  {
    if (abort_out != nullptr)
    {
      *abort_out = abort_code;
      return std::nullopt;
    }
    RCLCPP_WARN(logger, "Could not read 0x%04X:%02X over SDO (ring position %u): master error %d, abort code 0x%08X.",
                object.index, object.subindex, position, error, abort_code);
    return std::nullopt;
  }
  bytes.resize(std::min(received, capacity));
  return bytes;
}

/// `bytes` as an unsigned value, least significant byte first. Bytes the drive did not send count as 0.
uint32_t unsigned_value(const std::vector<uint8_t>& bytes)
{
  uint32_t value = 0;
  for (std::size_t shift = 0; shift < bytes.size(); ++shift)
  {
    value |= static_cast<uint32_t>(bytes[shift]) << (8 * shift);
  }
  return value;
}

/// A text object as a string. Spaces and zero bytes at its end are dropped.
std::optional<std::string> read_text(const SdoReader& sdo, const rclcpp::Logger& logger, uint16_t position,
                                     CoeAddress object)
{
  const auto bytes = upload(sdo, logger, position, object, 64);
  if (!bytes)
  {
    return std::nullopt;
  }
  std::string text(bytes->begin(), bytes->end());
  while (!text.empty() && (text.back() == ' ' || text.back() == '\0'))
  {
    text.pop_back();
  }
  return text;
}

/// The names joined by commas, for a log line.
std::string comma_list(const std::vector<std::string>& items)
{
  std::string text;
  for (std::size_t i = 0; i < items.size(); ++i)
  {
    text += (i > 0 ? ", " : "") + items[i];
  }
  return text;
}

/// @brief Decide one unit between the drive and the `units:` section of its slave_config.
///
/// `found` is what the drive reported, as text, and `understood` whether the stack understands it. The drive wins:
/// an override that contradicts a drive the stack understands refuses the unit. An override only stands in for a
/// drive that could not be read or understood. Without one, the warning names the key that would. Returns which of
/// the two to take, or nothing when the unit stays unknown.
enum class UnitSource
{
  DRIVE,
  OVERRIDE,
};
std::optional<UnitSource> decide_unit(const rclcpp::Logger& logger, const JointConfig& joint, const char* what,
                                      const std::optional<std::string>& found, bool understood,
                                      const std::optional<std::string>& override_value, bool agree, const char* key)
{
  if (understood)
  {
    if (override_value && !agree)
    {
      RCLCPP_WARN(logger,
                  "Joint '%s': its slave_config gives %s %s (units: %s), but the drive reports %s. The drive's "
                  "commissioning and the slave_config must agree.",
                  joint.name.c_str(), what, override_value->c_str(), key, found->c_str());
      return std::nullopt;
    }
    return UnitSource::DRIVE;
  }
  const std::string drive = found ? "reports " + *found + ", which the stack does not understand" : "cannot be read";
  if (override_value)
  {
    RCLCPP_WARN(logger, "Joint '%s': takes %s %s from its slave_config (units: %s), as the drive %s.",
                joint.name.c_str(), what, override_value->c_str(), key, drive.c_str());
    return UnitSource::OVERRIDE;
  }
  RCLCPP_WARN(logger,
              "Joint '%s': its %s is unknown, as the drive %s. If you know it, give it in the slave_config as "
              "units: %s.",
              joint.name.c_str(), what, drive.c_str(), key);
  return std::nullopt;
}

/// "0x00B44700", for messages.
std::string hex8(uint32_t value)
{
  char text[16];
  std::snprintf(text, sizeof(text), "0x%08X", value);
  return text;
}

/// The velocity in rad/s of one raw step, from the velocity unit 0x60A9.
std::optional<double> velocity_factor(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                                      const UnitOverrides& overrides)
{
  const auto unit = read_u32(sdo, logger, joint.position, coe::VELOCITY_UNIT);
  const auto step = unit ? velocity_step(*unit) : std::nullopt;
  const auto given = overrides.velocity_unit;
  const auto source =
      decide_unit(logger, joint, "the velocity unit (0x60A9)", unit ? std::optional(hex8(*unit)) : std::nullopt,
                  step.has_value(), given ? std::optional(hex8(*given)) : std::nullopt, given == unit, "velocity_unit");
  if (!source)
  {
    return std::nullopt;
  }
  return *source == UnitSource::DRIVE ? step : velocity_step(*given);
}

/// The counts per turn of the encoder that counts the position: 0x2012:9 names it, its resolution follows.
std::optional<uint32_t> position_counts(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint)
{
  const auto slot = read_u32(sdo, logger, joint.position, coe::POSITION_ENCODER);
  if (!slot || (*slot != 1 && *slot != 2))
  {
    return std::nullopt;
  }
  const auto counts =
      read_u32(sdo, logger, joint.position, *slot == 2 ? coe::ENCODER_2_RESOLUTION : coe::ENCODER_1_RESOLUTION);
  return counts && *counts > 0 ? counts : std::nullopt;
}

/// The angle in rad of one position count.
std::optional<double> position_factor(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                                      const UnitOverrides& overrides)
{
  const auto counts = position_counts(sdo, logger, joint);
  const auto given = overrides.counts_per_revolution;
  const auto text = [](std::optional<uint32_t> value) {
    return value ? std::optional(std::to_string(*value) + " counts per turn") : std::nullopt;
  };
  const auto source = decide_unit(logger, joint, "the position resolution (0x2012:9 and its encoder)", text(counts),
                                  counts.has_value(), text(given), given == counts, "counts_per_revolution");
  if (!source)
  {
    return std::nullopt;
  }
  const double one_turn = 2.0 * std::numbers::pi;
  return one_turn / (*source == UnitSource::DRIVE ? *counts : *given);
}

/// The torque in Nm of one raw step, a thousandth of the rated torque. The drive gives the rated torque in mNm.
std::optional<double> torque_factor(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                                    const UnitOverrides& overrides)
{
  const auto rated_mnm = read_u32(sdo, logger, joint.position, coe::RATED_TORQUE);
  const bool readable = rated_mnm && *rated_mnm > 0;
  const auto given = overrides.rated_torque;
  const auto text = [](std::optional<double> nm) {
    return nm ? std::optional(std::to_string(*nm) + " Nm") : std::nullopt;
  };
  const bool agree = given && rated_mnm && std::llround(*given * 1000.0) == static_cast<long long>(*rated_mnm);
  const auto source =
      decide_unit(logger, joint, "rated torque (0x6076)", rated_mnm ? text(*rated_mnm / 1000.0) : std::nullopt,
                  readable, text(given), agree, "rated_torque");
  if (!source)
  {
    return std::nullopt;
  }
  return *source == UnitSource::DRIVE ? *rated_mnm / 1.0e6 : *given / 1000.0;
}

/// @brief The motor turns per turn of the position shaft, by which the drive's torque at the motor becomes torque on
/// the position shaft.
///
/// The drive scales velocities to the shaft of its position encoder with the gear ratio 0x6091, unless the position
/// encoder is the commutation encoder on the motor shaft: then it ignores the ratio, and a ratio other than 1:1 is
/// warned about, as the torque commands stay on the output side. A drive without 0x6091 has no ratio. Nothing, with a
/// warning, when the ratio is 0, cannot be read, or the two encoders cannot be read or name no
/// encoder 1 or 2, so they cannot tell whether the drive applies it.
std::optional<double> position_shaft_ratio(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint)
{
  uint32_t abort_code = 0;
  const auto motor_bytes =
      upload(sdo, logger, joint.position, coe::GEAR_MOTOR_REVOLUTIONS, sizeof(uint32_t), &abort_code);
  if (!motor_bytes && abort_code == ABORT_NO_OBJECT)
  {
    return 1.0;
  }
  const auto shaft_read = read_u32(sdo, logger, joint.position, coe::GEAR_SHAFT_REVOLUTIONS);
  const uint32_t motor_turns = motor_bytes ? unsigned_value(*motor_bytes) : 0;
  const uint32_t shaft_turns = shaft_read.value_or(0);
  if (motor_turns == 0 || shaft_turns == 0)
  {
    const std::string ratio = motor_bytes && shaft_read ?
                                  std::to_string(motor_turns) + ":" + std::to_string(shaft_turns) :
                                  std::string("not readable");
    RCLCPP_WARN(logger, "Joint '%s': its gear ratio (0x6091) is %s, so its torque on the position shaft is unknown.",
                joint.name.c_str(), ratio.c_str());
    return std::nullopt;
  }
  if (motor_turns == shaft_turns)
  {
    return 1.0;
  }
  const auto position_encoder = read_u32(sdo, logger, joint.position, coe::POSITION_ENCODER);
  const auto commutation_encoder = read_u32(sdo, logger, joint.position, coe::COMMUTATION_ENCODER);
  const auto names_an_encoder = [](std::optional<uint32_t> encoder) { return encoder == 1u || encoder == 2u; };
  if (!names_an_encoder(position_encoder) || !names_an_encoder(commutation_encoder))
  {
    RCLCPP_WARN(logger,
                "Joint '%s': whether the drive applies its gear ratio %u:%u (0x6091) depends on its encoders (0x2012:9 "
                "and 0x2010:12), which cannot be read or name no encoder 1 or 2. Its torque on the position shaft is "
                "unknown.",
                joint.name.c_str(), motor_turns, shaft_turns);
    return std::nullopt;
  }
  if (*position_encoder == *commutation_encoder)
  {
    RCLCPP_WARN(logger,
                "Joint '%s': its position encoder is the commutation encoder (0x2012:9 = 0x2010:12 = %u), so the "
                "drive ignores its gear ratio %u:%u (0x6091). The position, velocity and effort states are at the "
                "motor, while the torque commands (effort, max_joint_torque, stiffness, damping) are on the output "
                "side: they differ by the gear ratio.",
                joint.name.c_str(), *position_encoder, motor_turns, shaft_turns);
    return 1.0;  // the position is counted on the motor shaft
  }
  return static_cast<double>(motor_turns) / shaft_turns;
}

/// True when the feed constant (0x6092:1) is disabled, so that positions are counts and velocities revolutions. A
/// drive without the object has no feed constant.
bool feed_constant_disabled(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                            const UnitOverrides& overrides)
{
  uint32_t abort_code = 0;
  const auto bytes = upload(sdo, logger, joint.position, coe::FEED_CONSTANT_FEED, sizeof(uint32_t), &abort_code);
  if (!bytes && abort_code == ABORT_NO_OBJECT)
  {
    return true;
  }
  const auto feed = bytes ? std::optional(unsigned_value(*bytes)) : std::nullopt;
  if (feed && *feed != FEED_CONSTANT_DISABLED)
  {
    RCLCPP_WARN(logger,
                "Joint '%s': the feed constant is enabled (0x6092:1 = %u), so positions and velocities are in "
                "user-defined linear units. The stack does not support them: disable it (0x6092:1 = 0xFFFFFFFF) in "
                "the drive's commissioning.",
                joint.name.c_str(), *feed);
    return false;
  }
  return decide_unit(logger, joint, "feed constant (0x6092:1)", feed ? std::optional(hex8(*feed)) : std::nullopt,
                     feed.has_value(),
                     overrides.feed_constant_disabled ? std::optional<std::string>("disabled") : std::nullopt, true,
                     "feed_constant: disabled")
      .has_value();
}

/// The first raw value to send for one setting: the configured value in raw steps when there is one, else what the
/// drive holds.
std::optional<double> first_raw_value(double configured, double factor, std::optional<uint32_t> held)
{
  if (std::isfinite(configured))
  {
    return configured / factor;
  }
  return held ? std::optional<double>(*held) : std::nullopt;
}

/// `raw` in SI units with three decimals, for a log line, or "unreadable".
std::string si_text(std::optional<double> raw, double factor)
{
  if (!raw)
  {
    return "unreadable";
  }
  char text[32];
  std::snprintf(text, sizeof(text), "%.3f", *raw * factor);
  return text;
}

/// Put the first raw torque ceiling, stiffness and damping into `readback`, and log them next to what the drive
/// held. A configured value replaces the drive's.
void seed_command_values(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                         DriveReadback& readback)
{
  const SiFactors& f = readback.si_factors;
  const double torque_step = si_factor(f, Unit::TORQUE_LIMIT);
  const double stiffness_step = si_factor(f, Unit::STIFFNESS);
  const double damping_step = si_factor(f, Unit::DAMPING);
  const auto held_ceiling = read_u32(sdo, logger, joint.position, coe::MAX_JOINT_TORQUE);
  const auto held_stiffness = read_u32(sdo, logger, joint.position, coe::IMPEDANCE_STIFFNESS);
  const auto held_damping = read_u32(sdo, logger, joint.position, coe::IMPEDANCE_DAMPING);
  readback.max_torque = first_raw_value(joint.max_joint_torque, torque_step, held_ceiling);
  readback.stiffness = first_raw_value(joint.stiffness, stiffness_step, held_stiffness);
  readback.damping = first_raw_value(joint.damping, damping_step, held_damping);
  const auto held = [](std::optional<uint32_t> value) { return value ? std::optional<double>(*value) : std::nullopt; };
  RCLCPP_INFO(logger,
              "Joint '%s' starts with stiffness %s Nm/rad, damping %s Nm s/rad and torque ceiling %s Nm. The drive "
              "held %s, %s and %s.",
              joint.name.c_str(), si_text(readback.stiffness, stiffness_step).c_str(),
              si_text(readback.damping, damping_step).c_str(), si_text(readback.max_torque, torque_step).c_str(),
              si_text(held(held_stiffness), stiffness_step).c_str(), si_text(held(held_damping), damping_step).c_str(),
              si_text(held(held_ceiling), torque_step).c_str());
  if (!std::isfinite(joint.max_joint_torque) && held_ceiling && *held_ceiling == 0)
  {
    RCLCPP_WARN(logger,
                "Joint '%s' cannot produce torque. Its ceiling is 0, as neither the drive (0x2054) nor the robot "
                "definition (max_joint_torque) sets one.",
                joint.name.c_str());
  }
}

/// Log the factors of `joint` in one line.
void log_scaling(const rclcpp::Logger& logger, const JointConfig& joint, const SiFactors& f)
{
  RCLCPP_INFO(logger,
              "Joint '%s': one raw step is %.6e rad and %.6e rad/s on the position shaft, and %.6e Nm at the motor, "
              "%.6e Nm on the position shaft%s.",
              joint.name.c_str(), si_factor(f, Unit::ANGLE), si_factor(f, Unit::ANGULAR_VELOCITY),
              si_factor(f, Unit::MOTOR_TORQUE), si_factor(f, Unit::SHAFT_TORQUE),
              joint.invert ? ", mounted in reverse" : "");
}

/// Fill the unit factors and the first streamed values of `joint` into `readback`. True when the drive gave the
/// factors of torque, at the motor and on the position shaft, velocity and position. A factor it did not give keeps
/// its start value.
bool read_scaling(const SdoReader& sdo, const rclcpp::Logger& logger, const JointConfig& joint,
                  const UnitOverrides& overrides, DriveReadback& readback)
{
  const bool counts_and_revolutions = feed_constant_disabled(sdo, logger, joint, overrides);
  const auto torque = torque_factor(sdo, logger, joint, overrides);
  const auto ratio = position_shaft_ratio(sdo, logger, joint);
  const auto shaft_torque = torque && ratio ? std::optional(*torque * *ratio) : std::nullopt;
  const auto velocity = counts_and_revolutions ? velocity_factor(sdo, logger, joint, overrides) : std::nullopt;
  const auto angle = counts_and_revolutions ? position_factor(sdo, logger, joint, overrides) : std::nullopt;

  SiFactors& f = readback.si_factors;
  const std::pair<Unit, std::optional<double>> found[] = {
    { Unit::MOTOR_TORQUE, torque },
    { Unit::SHAFT_TORQUE, shaft_torque },
    { Unit::ANGULAR_VELOCITY, velocity },
    { Unit::ANGLE, angle },
  };
  for (const auto& [unit, value] : found)
  {
    if (value)
    {
      si_factor(f, unit) = *value;
    }
  }
  // Reverse mounting negates the factors of the five signed quantities below.
  if (joint.invert)
  {
    for (const Unit directed :
         { Unit::OUTPUT_TORQUE, Unit::MOTOR_TORQUE, Unit::SHAFT_TORQUE, Unit::ANGULAR_VELOCITY, Unit::ANGLE })
    {
      si_factor(f, directed) = -si_factor(f, directed);
    }
  }
  seed_command_values(sdo, logger, joint, readback);
  log_scaling(logger, joint, f);
  return torque && shaft_torque && velocity && angle;
}

/// Decide what a missing unit factor means. A joint that may be powered stops the bring-up (false). A joint that is
/// only read gets a warning.
bool scaling_usable(const rclcpp::Logger& logger, const std::vector<JointConfig>& joints,
                    const std::vector<bool>& scaled)
{
  std::vector<std::string> refused;
  std::vector<std::string> warned;
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    if (!scaled[j])
    {
      (joints[j].energize ? refused : warned).push_back(joints[j].name);
    }
  }
  if (refused.empty() && warned.empty())
  {
    return true;
  }
  const std::string report = FramedReport("UNITS OF A DRIVE UNKNOWN")
                                 .say("The units of a drive could not be read or understood, or contradict its\n"
                                      "slave_config (see the warnings above). Commands in rad, rad/s or Nm would\n"
                                      "reach the drive as wrong numbers.\n")
                                 .list("Refused, these joints may be powered", refused)
                                 .list("Allowed with raw states, these joints are never powered", warned)
                                 .close();
  if (!refused.empty())
  {
    RCLCPP_ERROR(logger, "%s", report.c_str());
    return false;
  }
  RCLCPP_WARN(logger, "%s", report.c_str());
  return true;
}

/// Coarsest velocity step that passes without a warning [rad/s on the position shaft]. 0.1 rpm units and coarser
/// warn, 0.01 rpm units and finer pass.
constexpr double COARSE_VELOCITY_STEP = 0.002;

/// Warn loudly about joints that may be powered and whose velocity unit (0x60A9) is coarse: their velocity commands
/// and readings move in big steps.
void warn_coarse_velocity_units(const rclcpp::Logger& logger, const std::vector<JointConfig>& joints,
                                const std::vector<DriveReadback>& readback)
{
  std::vector<std::string> coarse;
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    const double step = std::abs(si_factor(readback[j].si_factors, Unit::ANGULAR_VELOCITY));
    if (joints[j].energize && readback[j].units_known && step > COARSE_VELOCITY_STEP)
    {
      char entry[96];
      std::snprintf(entry, sizeof(entry), "%s (one step is %.3g rad/s)", joints[j].name.c_str(), step);
      coarse.push_back(entry);
    }
  }
  if (coarse.empty())
  {
    return;
  }
  const std::string report = FramedReport("COARSE VELOCITY UNIT: RE-COMMISSION THE DRIVE")
                                 .say("The velocity unit of these drives (0x60A9) only knows big steps. Velocity\n"
                                      "commands are rounded to whole steps, and the velocity readings move in the\n"
                                      "same steps. In CSV a joint runs up to half a step faster or slower than\n"
                                      "commanded, and the velocity target of impedance mode is just as coarse.\n")
                                 .list("Joints", coarse)
                                 .say("\nCommission these drives with a finer velocity unit, for example 0.01 rpm.\n"
                                      "Stored values in that unit, such as the quick stop ramp 0x6085, change\n"
                                      "meaning with it. drive_commission converts them in the same step:\n"
                                      "  ros2 run synapticon_hardware drive_commission units --to 0.01rpm\n"
                                      "See 'Velocity resolution' in NewDriveModel.md.\n")
                                 .close();
  RCLCPP_WARN(logger, "%s", report.c_str());
}

/// What a value of 0 does, for the warning about it.
const char* effect_of_zero(const std::string& key)
{
  if (key == "stiffness")
  {
    return "the joint is not pulled back to its target";
  }
  if (key == "damping")
  {
    return "the joint is not damped";
  }
  return "the joint has no torque";
}

/// True when every impedance joint that may be powered has its stiffness, damping and max_joint_torque. These fill
/// every command that leaves them out, so the drive never runs on what it last stored. A value of 0 is allowed, with
/// a warning.
bool command_values_complete(const rclcpp::Logger& logger, const std::vector<JointConfig>& joints)
{
  std::vector<std::string> incomplete;
  for (const JointConfig& joint : joints)
  {
    if (joint.mode_of_operation != mode::IMPEDANCE || !joint.energize)
    {
      continue;
    }
    const std::pair<std::string, double> values[] = { { "stiffness", joint.stiffness },
                                                      { "damping", joint.damping },
                                                      { "max_joint_torque", joint.max_joint_torque } };
    std::string missing;
    for (const auto& [key, value] : values)
    {
      if (std::isnan(value))
      {
        missing += (missing.empty() ? "" : ", ") + key;
      }
      else if (value == 0.0)
      {
        RCLCPP_WARN(logger, "Joint '%s' has %s 0 for commands that leave it out, so %s.", joint.name.c_str(),
                    key.c_str(), effect_of_zero(key));
      }
    }
    if (!missing.empty())
    {
      incomplete.push_back(joint.name + " (" + missing + ")");
    }
  }
  if (incomplete.empty())
  {
    return true;
  }
  const std::string report =
      FramedReport("IMPEDANCE JOINTS WITHOUT COMMAND DEFAULTS")
          .say("A command that leaves out stiffness, damping or max_joint_torque gets a configured\n"
               "value. Without one, the drive would run on whatever it last stored.\n")
          .list("Missing", incomplete)
          .say("\nSet them in the command_defaults section of the robot definition, or per joint.\n")
          .close();
  RCLCPP_ERROR(logger, "%s", report.c_str());
  return false;
}

/// True when the drive of every impedance joint has a torque sensor type. Impedance mode controls on the measured
/// torque, and without a sensor type the drive faults when it is enabled. An unreadable type counts as missing.
bool impedance_sensors_ready(const SdoReader& sdo, const rclcpp::Logger& logger, const std::vector<JointConfig>& joints)
{
  std::vector<std::string> type_none;
  std::vector<std::string> not_read;
  for (const auto& joint : joints)
  {
    if (joint.mode_of_operation == mode::IMPEDANCE)
    {
      const auto type = read_u32(sdo, logger, joint.position, coe::TORQUE_SENSOR_TYPE);
      if (!type)
      {
        not_read.push_back(joint.name);
      }
      else if (*type == coe::NO_TORQUE_SENSOR)
      {
        type_none.push_back(joint.name);
      }
    }
  }
  if (type_none.empty() && not_read.empty())
  {
    return true;
  }
  const std::string report = FramedReport("IMPEDANCE JOINTS WITHOUT A TORQUE SENSOR")
                                 .say("These joints would fault on enable. Their drives need a torque sensor type\n"
                                      "in 0x2150:1 for impedance mode.\n")
                                 .list("0x2150:1 is 0 (None)", type_none)
                                 .list("0x2150:1 not readable (firmware? bus? ring position?)", not_read)
                                 .say("\nFix, once per drive without a physical sensor (stack stopped):\n"
                                      "  ros2 run synapticon_hardware drive_commission torque-sensor\n"
                                      "It shows the change, --apply --store writes and saves it.\n")
                                 .close();
  RCLCPP_ERROR(logger, "%s", report.c_str());
  return false;
}

/// Keep each drive's quick stop option code in `readback`, and report the drives that would not stop under control.
void check_quick_stop_reactions(const SdoReader& sdo, const rclcpp::Logger& logger,
                                const std::vector<JointConfig>& joints, std::vector<DriveReadback>& readback)
{
  std::vector<std::string> unsupported;
  std::vector<std::string> unreadable;
  std::vector<std::string> de_energising;
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    const auto raw = read_u32(sdo, logger, joints[j].position, coe::QUICK_STOP_OPTION);
    if (!raw)
    {
      unreadable.push_back(joints[j].name);
      continue;
    }
    const int code = static_cast<int16_t>(*raw & 0xFFFFu);
    readback[j].quick_stop_option_code = code;
    if (code == static_cast<int>(QuickStopReaction::RAMP_THEN_DISABLE))
    {
      de_energising.push_back(joints[j].name);
    }
    else if (!is_supported_quick_stop(code))
    {
      unsupported.push_back(joints[j].name + " (=" + std::to_string(code) + ")");
    }
  }
  if (!de_energising.empty())
  {
    RCLCPP_INFO(logger, "Joints whose quick stop ends without power (0x605A = 2): %s.",
                comma_list(de_energising).c_str());
  }
  if (unsupported.empty() && unreadable.empty())
  {
    return;
  }
  const std::string report =
      FramedReport("NO CONTROLLED QUICK STOP: 0x605A IS NOT 6 OR 2")
          .say("With 6 the drive brakes on its ramp and then holds the joint with power on.\n"
               "With 2 it brakes and then switches off. Other codes switch off at once or short\n"
               "the motor, so a loaded joint without a brake may fall. On the joints below,\n"
               "the quick_stop drive_action therefore does a disable.\n")
          .list("Other option code", unsupported)
          .list("Option code unreadable (check the firmware, the bus and the ring position)", unreadable)
          .say("\nTo set it at every bring-up, add this line to the 'sdo:' list of the slave_config:\n"
               "  - { index: 0x605a, sub_index: 0, type: int16, value: 6 }\n")
          .close();
  RCLCPP_ERROR(logger, "%s", report.c_str());
}

/// Log one line per drive on how it stops: its quick stop ramp, kept in `readback`, and its following error check.
void log_stopping_setup(const SdoReader& sdo, const rclcpp::Logger& logger, const std::vector<JointConfig>& joints,
                        std::vector<DriveReadback>& readback)
{
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    const uint16_t at = joints[j].position;
    char ramp[96] = "quick stop ramp not readable";
    const auto deceleration = read_u32(sdo, logger, at, coe::QUICK_STOP_DECELERATION);
    const double step = std::abs(si_factor(readback[j].si_factors, Unit::ANGULAR_VELOCITY));
    if (deceleration && readback[j].units_known)
    {
      readback[j].quick_stop_deceleration = *deceleration * step;
      std::snprintf(ramp, sizeof(ramp), "quick stop ramp %.4g rad/s^2 on the position shaft (0x6085 = %u)",
                    readback[j].quick_stop_deceleration, *deceleration);
    }

    char following[96] = "following error check not readable";
    const auto option = read_u32(sdo, logger, at, coe::FOLLOWING_ERROR_REACTION);
    const auto window = read_u32(sdo, logger, at, coe::FOLLOWING_ERROR_WINDOW);
    if (option && window && *window == coe::FOLLOWING_ERROR_CHECK_OFF)
    {
      std::snprintf(following, sizeof(following), "no following error check (0x6065 off)");
    }
    else if (option && window && *option == 0)
    {
      std::snprintf(following, sizeof(following), "a following error is only reported (0x2017:1 = 0)");
    }
    else if (option && window)
    {
      std::snprintf(following, sizeof(following),
                    "a following error faults the drive (0x2017:1 = %u, window %u counts)", *option, *window);
    }
    RCLCPP_INFO(logger, "Joint '%s' stops with: %s, %s.", joints[j].name.c_str(), ramp, following);
  }
}

/// Compare each drive's firmware with MINIMUM_FIRMWARE. Too old is an error for an impedance joint (false) and a
/// warning for the others.
bool firmware_recent_enough(const SdoReader& sdo, const rclcpp::Logger& logger, const std::vector<JointConfig>& joints)
{
  std::vector<std::string> refused;  // impedance mode
  std::vector<std::string> warned;   // position and velocity modes
  for (const auto& joint : joints)
  {
    const auto text = read_text(sdo, logger, joint.position, coe::SOFTWARE_VERSION);
    const auto version = text ? parse_firmware_version(*text) : std::nullopt;
    if (version && !(*version < MINIMUM_FIRMWARE))
    {
      continue;
    }
    const std::string detail = !text ? " (not readable)" : !version ? " (\"" + *text + "\")" : " (" + *text + ")";
    (joint.mode_of_operation == mode::IMPEDANCE ? refused : warned).push_back(joint.name + detail);
  }
  if (refused.empty() && warned.empty())
  {
    return true;
  }
  const std::string minimum = std::to_string(MINIMUM_FIRMWARE.major) + "." + std::to_string(MINIMUM_FIRMWARE.minor) +
                              "." + std::to_string(MINIMUM_FIRMWARE.patch);
  const std::string report = FramedReport("FIRMWARE UPDATE NEEDED: SOMANET " + minimum + " OR NEWER")
                                 .say("Impedance gains, joint torque offset and quick stop handling rely on\n"
                                      "firmware " +
                                      minimum + " or newer. A version that cannot be read counts as older.\n")
                                 .list("Refused, impedance joints", refused)
                                 .list("Allowed at your own risk, position and velocity joints", warned)
                                 .close();
  if (!refused.empty())
  {
    RCLCPP_ERROR(logger, "%s", report.c_str());
    return false;
  }
  RCLCPP_WARN(logger, "%s", report.c_str());
  return true;
}

/// Write one `sdo_si:` entry of `joint` as `raw` and read it back, unless it has verify false. A drive may acknowledge
/// a write without applying it, so a value that reads back different is written once more. False, logged, when the
/// drive refuses the write, the value cannot be read back, or the drive still keeps another value.
bool write_si_entry(const SdoReader& reader, const SdoWriter& writer, const rclcpp::Logger& logger,
                    const JointConfig& joint, const SiSdo& entry, int64_t raw)
{
  const char* name = joint.name.c_str();
  const CoeAddress object = entry.object;
  const std::vector<uint8_t> bytes = raw_bytes(raw, entry.type);
  const auto value = static_cast<long long>(raw);
  for (int attempt = 1; attempt <= 2; ++attempt)
  {
    uint32_t abort_code = 0;
    if (writer.download(joint.position, object.index, object.subindex, bytes, abort_code) != 0)
    {
      RCLCPP_ERROR(logger, "Joint '%s': the drive refused 0x%04X:%u = %lld (sdo_si), abort code 0x%08X.", name,
                   object.index, object.subindex, value, abort_code);
      return false;
    }
    if (!entry.verify)
    {
      return true;
    }
    const auto read = upload(reader, logger, joint.position, object, bytes.size(), &abort_code);
    if (!read)
    {
      RCLCPP_ERROR(logger, "Joint '%s': 0x%04X:%u = %lld (sdo_si) cannot be read back, abort code 0x%08X.", name,
                   object.index, object.subindex, value, abort_code);
      return false;
    }
    if (*read == bytes)
    {
      return true;
    }
    const auto kept = static_cast<long long>(raw_value(*read, entry.type));
    if (attempt == 1)
    {
      RCLCPP_WARN(logger,
                  "Joint '%s': the drive keeps 0x%04X:%u at %lld after writing %lld (sdo_si). Writing it once more.",
                  name, object.index, object.subindex, kept, value);
    }
    else
    {
      RCLCPP_ERROR(logger, "Joint '%s': the drive keeps 0x%04X:%u at %lld after writing %lld (sdo_si) twice.", name,
                   object.index, object.subindex, kept, value);
    }
  }
  return false;
}

/// Write the `sdo_si:` entries of every joint, converted with its unit factors, read each back (unless it has verify
/// false) and log it with both values. A joint with unknown units is never powered, so its entries are left out with
/// a warning. False when an entry cannot be converted, or write_si_entry() fails.
bool write_si_entries(const SdoReader& reader, const SdoWriter& writer, const rclcpp::Logger& logger,
                      const std::vector<JointConfig>& joints, const std::vector<SlaveConfigUnits>& units,
                      const std::vector<DriveReadback>& readback)
{
  bool written = true;
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    const auto& entries = units[j].si_sdo;
    if (!entries.empty() && !readback[j].units_known)
    {
      RCLCPP_WARN(logger, "Joint '%s': its %zu sdo_si entries are not written, as its units are unknown.",
                  joints[j].name.c_str(), entries.size());
      continue;
    }
    for (const SiSdo& entry : entries)
    {
      std::string error;
      const auto raw = si_to_raw(entry, readback[j].si_factors, error);
      if (!raw)
      {
        RCLCPP_ERROR(logger, "Joint '%s': sdo_si entry %s.", joints[j].name.c_str(), error.c_str());
        written = false;
      }
      else if (!write_si_entry(reader, writer, logger, joints[j], entry, *raw))
      {
        written = false;
      }
      else
      {
        const bool torque = entry.quantity == SiQuantity::TORQUE;
        RCLCPP_INFO(logger, "Joint '%s': 0x%04X:%u = %lld for %.6g %s %s (sdo_si).", joints[j].name.c_str(),
                    entry.object.index, entry.object.subindex, static_cast<long long>(*raw), entry.value,
                    si_unit_name(entry.quantity), torque ? "at the motor" : "on the position shaft");
      }
    }
  }
  return written;
}

/// The objects that set a drive's units, and the quick stop ramp, which is stored in one of them.
constexpr CoeAddress UNIT_OBJECTS[] = { coe::VELOCITY_UNIT,          coe::FEED_CONSTANT_FEED,
                                        coe::POSITION_ENCODER,       coe::COMMUTATION_ENCODER,
                                        coe::ENCODER_1_RESOLUTION,   coe::ENCODER_2_RESOLUTION,
                                        coe::RATED_TORQUE,           coe::GEAR_MOTOR_REVOLUTIONS,
                                        coe::GEAR_SHAFT_REVOLUTIONS, coe::QUICK_STOP_DECELERATION };

/// The raw UNIT_OBJECTS of one drive, each empty when its read failed.
using UnitObjects = std::vector<std::optional<std::vector<uint8_t>>>;

/// UNIT_OBJECTS of the drive of each joint, read without logging.
std::vector<UnitObjects> read_unit_objects(const SdoReader& sdo, const rclcpp::Logger& logger,
                                           const std::vector<JointConfig>& joints)
{
  std::vector<UnitObjects> objects(joints.size());
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    for (const CoeAddress object : UNIT_OBJECTS)
    {
      uint32_t abort_code = 0;
      objects[j].push_back(upload(sdo, logger, joints[j].position, object, sizeof(uint32_t), &abort_code));
    }
  }
  return objects;
}

/// Mark as not scaled every joint whose UNIT_OBJECTS differ from `before`, with a warning, and drop the SI factors
/// read from them.
void refuse_changed_units(const SdoReader& sdo, const rclcpp::Logger& logger, const std::vector<JointConfig>& joints,
                          const std::vector<UnitObjects>& before, double wait_s, std::vector<bool>& scaled,
                          std::vector<DriveReadback>& readback)
{
  const auto after = read_unit_objects(sdo, logger, joints);
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    if (after[j] != before[j])
    {
      RCLCPP_WARN(logger,
                  "Joint '%s': the units of its drive changed between two reads %.1f s apart. The drive may have "
                  "just been powered on: start again.",
                  joints[j].name.c_str(), wait_s);
      scaled[j] = false;
      readback[j].si_factors = UNREAD_SI_FACTORS;
    }
  }
}

}  // namespace

RetryingSdo::RetryingSdo(const SdoReader& reader, const SdoWriter& writer, const SdoRetry& retry,
                         const rclcpp::Logger& logger)
  : reader_(reader), writer_(writer), retry_(retry), logger_(logger)
{
}

template <typename Transfer>
int RetryingSdo::with_retries(const char* what, uint16_t position, uint16_t index, uint8_t sub_index,
                              uint32_t& abort_code, const Transfer& transfer) const
{
  const int attempts = given_up_.count(position) != 0 ? 1 : std::max(retry_.attempts, 1);
  int error = 0;
  for (int attempt = 1; attempt <= attempts; ++attempt)
  {
    abort_code = 0;
    error = transfer();
    if (error == 0 || abort_code != 0)
    {
      return error;
    }
    if (attempt < attempts)
    {
      RCLCPP_WARN(logger_,
                  "No valid answer to the SDO %s of 0x%04X:%02X (ring position %u, master error %d). "
                  "Try %d of %d in %.1f s.",
                  what, index, sub_index, position, error, attempt + 1, attempts, retry_.wait_s);
      std::this_thread::sleep_for(std::chrono::duration<double>(retry_.wait_s));
    }
  }
  given_up_.insert(position);
  return error;
}

int RetryingSdo::upload(uint16_t position, uint16_t index, uint8_t sub_index, std::vector<uint8_t>& bytes,
                        std::size_t& size, uint32_t& abort_code) const
{
  return with_retries("read", position, index, sub_index, abort_code,
                      [&] { return reader_.upload(position, index, sub_index, bytes, size, abort_code); });
}

int RetryingSdo::download(uint16_t position, uint16_t index, uint8_t sub_index, const std::vector<uint8_t>& bytes,
                          uint32_t& abort_code) const
{
  return with_retries("write", position, index, sub_index, abort_code,
                      [&] { return writer_.download(position, index, sub_index, bytes, abort_code); });
}

std::optional<uint32_t> read_u32(const SdoReader& sdo, const rclcpp::Logger& logger, uint16_t position,
                                 CoeAddress object)
{
  const auto bytes = upload(sdo, logger, position, object, sizeof(uint32_t));
  return bytes ? std::optional(unsigned_value(*bytes)) : std::nullopt;
}

bool check_drives(const SdoReader& sdo, const SdoWriter& writer, const std::vector<JointConfig>& joints,
                  const std::vector<SlaveConfigUnits>& units, const rclcpp::Logger& logger, double units_recheck_wait_s,
                  std::vector<DriveReadback>& readback)
{
  readback.assign(joints.size(), DriveReadback{});
  if (!command_values_complete(logger, joints))
  {
    return false;
  }
  const bool recheck = units_recheck_wait_s > 0.0;
  const auto before = recheck ? read_unit_objects(sdo, logger, joints) : std::vector<UnitObjects>{};
  if (recheck)
  {
    RCLCPP_WARN(logger,
                "Reading the units of the drives again in %.1f s: right after power-on, a drive can report other "
                "units for a moment. This works around a firmware issue (issue 98 of synapticon_ros2_control).",
                units_recheck_wait_s);
    std::this_thread::sleep_for(std::chrono::duration<double>(units_recheck_wait_s));
  }
  std::vector<bool> scaled(joints.size());
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    scaled[j] = read_scaling(sdo, logger, joints[j], units.at(j).overrides, readback[j]);
  }
  if (recheck)
  {
    refuse_changed_units(sdo, logger, joints, before, units_recheck_wait_s, scaled, readback);
  }
  for (std::size_t j = 0; j < joints.size(); ++j)
  {
    readback[j].units_known = scaled[j];
  }
  if (!scaling_usable(logger, joints, scaled) || !write_si_entries(sdo, writer, logger, joints, units, readback) ||
      !impedance_sensors_ready(sdo, logger, joints))
  {
    return false;
  }
  warn_coarse_velocity_units(logger, joints, readback);
  // A drive holds what its last commissioning stored, so the stop settings are read, never assumed.
  check_quick_stop_reactions(sdo, logger, joints, readback);
  log_stopping_setup(sdo, logger, joints, readback);
  return firmware_recent_enough(sdo, logger, joints);
}

}  // namespace synapticon_hardware::ethercat
