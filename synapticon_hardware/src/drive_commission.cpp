// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief Commission one SOMANET drive through an EtherCAT HAL, without ros2_control and without OBLAC Drives.
///
/// Never powers the drive: the joint is set up with energize false. Bring-up writes nothing from the slave_config,
/// since the HAL gets a copy without its `sdo:` and `sdo_si:` lists, so storing saves only the drive's own settings.
/// - show: print the commissioning the stack relies on.
/// - units: change the velocity unit (0x60A9) together with every stored value that depends on it.
/// - torque-sensor: set up the torque sensor objects for a drive without a physical sensor, as impedance mode needs.
///
/// units and torque-sensor only plan by default. --apply writes the plan to the drive's working memory, which a power
/// cycle undoes, and --store also saves it on the drive.

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <yaml-cpp/yaml.h>

#include "single_drive_bus.hpp"
#include "synapticon_hardware/ethercat/coe_objects.hpp"
#include "synapticon_hardware/ethercat/drive_commissioning.hpp"
#include "synapticon_hardware/ethercat/ethercat_pdo_hal.hpp"

namespace
{
namespace ec = synapticon_hardware::ethercat;
namespace tools = synapticon_hardware::tools;
using Clock = std::chrono::steady_clock;

constexpr double CYCLE_HZ = 500.0;                       // bus rate of the check after a unit change
constexpr auto OP_CHECK_TIME = std::chrono::seconds(1);  // the drive must run this long in OP without a fault
constexpr auto DATA_WAIT = std::chrono::seconds(5);      // for the drive's first statusword after start
constexpr uint16_t FAULT_BIT = 0x08;
// Between the two plans of a change. Right after booting, a drive can answer with old values for a moment.
constexpr auto SETTLE_WAIT = std::chrono::milliseconds(500);
const ec::SdoRetry RETRY{ 5, 1.0 };  // as bring-up: a few tries while the master gets no valid answer

constexpr const char* USAGE = R"(
Usage: drive_commission <show|units|torque-sensor> [--config <slave_config.yaml>] [options]

Changes what a drive stores, without powering it. Stop everything else that uses the bus first.

  show           print the commissioning the stack relies on
  units          change the velocity unit (--to) and convert every stored value that depends on it
  torque-sensor  set the torque sensor objects for a drive without a physical sensor (impedance mode needs it)

  --to UNIT      new velocity unit for units: rpm, 0.1rpm, 0.01rpm, 0.001rpm, rps to 0.001rps, or a raw value
  --apply        write the plan to the drive. Without it, units and torque-sensor only show the plan.
                 A power cycle undoes what --apply wrote, unless --store saved it.
  --store        with --apply: also save the drive's settings. Power-cycle the drive before the run, so that
                 nothing else that changed its working memory gets saved too.

  --hal NAME         HAL plugin: ethercat_soem (default) or ethercat_icube
  --config PATH      the drive's slave_config (default: the bundled example, which fits one drive model only)
  --master-id N      IgH master index, for ethercat_icube (default 0)
  --network-interface IF   network interface of the drive, required by ethercat_soem
  --ring-position N  place of the drive on the ring, counted from 0 (default 0)
)";

/// Command line settings.
struct Options
{
  std::string command;
  tools::DriveAddress address;
  std::optional<uint32_t> new_unit;
  bool apply{ false };
  bool store{ false };
};

/// Check the combination of options. Prints why and returns false when it does not work.
bool consistent(const Options& o)
{
  const std::vector<std::string> commands = { "show", "units", "torque-sensor" };
  if (std::find(commands.begin(), commands.end(), o.command) == commands.end())
  {
    std::cerr << USAGE;
    return false;
  }
  if (o.command == "units" && !o.new_unit)
  {
    std::cerr << "units needs the new velocity unit: --to <unit>, for example --to 0.01rpm\n";
    return false;
  }
  if (o.store && !o.apply)
  {
    std::cerr << "--store saves what --apply writes, so it needs --apply too\n";
    return false;
  }
  if (o.command == "show" && (o.apply || o.new_unit))
  {
    std::cerr << "show only reads, it takes no --to or --apply\n";
    return false;
  }
  if (o.address.hal == "ethercat_soem" && o.address.network_interface.empty())
  {
    std::cerr << "The HAL ethercat_soem needs the network interface of the drive: --network-interface <interface>\n";
    return false;
  }
  return true;
}

/// Parse the command line. Prints the usage and returns nothing on --help or when it is incomplete or wrong.
std::optional<Options> parse_options(int argc, char** argv)
{
  Options o;
  const std::map<std::string, std::function<void(const std::string&)>> valued = {
    { "--hal", [&](const std::string& v) { o.address.hal = v; } },
    { "--config", [&](const std::string& v) { o.address.slave_config = v; } },
    { "--master-id",
      [&](const std::string& v) {
        o.address.master_id = std::to_string(tools::read_whole_number_in("--master-id", v, 0, UINT32_MAX));
      } },
    { "--network-interface", [&](const std::string& v) { o.address.network_interface = v; } },
    { "--ring-position",
      [&](const std::string& v) {
        o.address.ring_position =
            static_cast<uint16_t>(tools::read_whole_number_in("--ring-position", v, 0, UINT16_MAX));
      } },
    { "--to",
      [&](const std::string& v) {
        o.new_unit = ec::parse_velocity_unit(v);
        if (!o.new_unit)
        {
          throw std::invalid_argument("--to takes a velocity unit such as rpm, 0.01rpm or 0xFEB44700, got '" + v + "'");
        }
      } },
  };
  const std::map<std::string, std::function<void()>> flags = { { "--apply", [&] { o.apply = true; } },
                                                               { "--store", [&] { o.store = true; } } };
  for (int i = 1; i < argc; ++i)
  {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help")
    {
      std::cout << USAGE;
      return std::nullopt;
    }
    if (const auto it = valued.find(arg); it != valued.end() && i + 1 < argc)
    {
      try
      {
        it->second(argv[++i]);
      }
      catch (const std::invalid_argument& e)
      {
        std::cerr << e.what() << "\n";
        return std::nullopt;
      }
    }
    else if (const auto flag = flags.find(arg); flag != flags.end())
    {
      flag->second();
    }
    else if (o.command.empty() && arg.rfind("--", 0) != 0)
    {
      o.command = arg;
    }
    else
    {
      std::cerr << USAGE;
      return std::nullopt;
    }
  }
  if (!consistent(o))
  {
    return std::nullopt;
  }
  if (o.address.slave_config.empty())
  {
    o.address.slave_config = ament_index_cpp::get_package_share_directory("synapticon_hardware") +
                             "/config/example_somanet_circulo_safe_motion.yaml";
    std::cout << "No --config: using the bundled example slave_config " << o.address.slave_config << "\n";
  }
  return o;
}

/// @brief A copy of a slave_config without its `sdo:` and `sdo_si:` lists, removed on destruction.
class SlaveConfigWithoutSdo
{
public:
  /// Throws YAML::Exception when `path` cannot be read or is not YAML.
  explicit SlaveConfigWithoutSdo(const std::string& path)
    : path_(std::filesystem::temp_directory_path() / ("drive_commission_" + std::to_string(::getpid()) + ".yaml"))
  {
    YAML::Node config = YAML::LoadFile(path);
    config.remove("sdo");
    config.remove("sdo_si");
    std::ofstream(path_) << config << "\n";
  }
  ~SlaveConfigWithoutSdo()
  {
    std::error_code ignored;
    std::filesystem::remove(path_, ignored);
  }
  std::string path() const
  {
    return path_.string();
  }

private:
  std::filesystem::path path_;
};

/// Connect `bus` to the drive, without power, on `slave_config`. Returns its SDO access, or nothing when the bus did
/// not come up or the HAL has none.
const ec::EthercatPdoHal* connect(tools::SingleDriveBus& bus, const Options& o, const std::string& slave_config)
{
  tools::DriveAddress address = o.address;
  address.slave_config = slave_config;
  const auto config = tools::single_drive_config(address, CYCLE_HZ, ec::mode::CSP, { { "energize", "false" } });
  if (!bus.connect(o.address.hal, config))
  {
    return nullptr;
  }
  const auto* ethercat = dynamic_cast<const ec::EthercatPdoHal*>(&bus.hal());
  if (ethercat == nullptr)
  {
    std::cerr << "The HAL '" << o.address.hal << "' has no SDO access. Use ethercat_soem or ethercat_icube.\n";
  }
  return ethercat;
}

void print_rows(const std::vector<std::pair<std::string, std::string>>& rows)
{
  for (const auto& [name, value] : rows)
  {
    std::cout << "  " << std::left << std::setw(52) << name << value << "\n";
  }
}

/// `value` of the planned object, the velocity unit in words.
std::string shown_value(const ec::PlannedValue& planned, int64_t value)
{
  const bool unit = planned.object.index == ec::coe::VELOCITY_UNIT.index;
  return unit ? ec::velocity_unit_name(static_cast<uint32_t>(value)) : ec::value_text(value, planned.type);
}

void print_plan(const std::vector<ec::PlannedValue>& plan)
{
  for (const auto& value : plan)
  {
    char object[16];
    std::snprintf(object, sizeof(object), "0x%04X:%u", value.object.index, value.object.subindex);
    const std::string change = value.changes() ?
                                   shown_value(value, value.now) + " -> " + shown_value(value, value.planned) :
                                   shown_value(value, value.now) + " (stays)";
    std::cout << "  " << (value.blocks ? "!! " : "   ") << std::left << std::setw(10) << object << std::setw(50)
              << value.name << change << (value.note.empty() ? "" : "  " + value.note) << "\n";
  }
}

/// How a run in OP went.
enum class OpCheck
{
  RUNS,    ///< the drive streamed without a fault
  FAULT,   ///< the drive faulted, with its error code in `error_code`
  NO_RUN,  ///< the bus did not start or the drive sent no data
};

/// Run the bus in OP for OP_CHECK_TIME without power, then close it.
OpCheck run_in_op(tools::SingleDriveBus& bus, uint16_t& error_code)
{
  if (!bus.start())
  {
    return OpCheck::NO_RUN;
  }
  std::vector<synapticon_hardware::DriveState> states;
  const std::vector<synapticon_hardware::DriveCommand> neutral(1, tools::neutral_command());
  const auto give_up = Clock::now() + DATA_WAIT;
  std::optional<Clock::time_point> streaming_since;
  const auto period = std::chrono::duration<double>(1.0 / CYCLE_HZ);
  OpCheck result = OpCheck::NO_RUN;
  while (result == OpCheck::NO_RUN && Clock::now() < give_up)
  {
    if (!bus.hal().read(states) || !bus.hal().write(neutral))
    {
      std::cerr << "Exchange with the drive failed\n";
      break;
    }
    if (states[0].status_word & FAULT_BIT)
    {
      error_code = states[0].error_code;
      result = OpCheck::FAULT;
    }
    else if (states[0].status_word != 0 && !streaming_since)
    {
      streaming_since = Clock::now();
    }
    else if (streaming_since && Clock::now() - *streaming_since >= OP_CHECK_TIME)
    {
      result = OpCheck::RUNS;
    }
    std::this_thread::sleep_for(period);
  }
  bus.close();
  return result;
}

/// Check that the drive runs in OP with its new unit, without power. Some drives fault once on the first OP
/// after a finer velocity unit, so a fault is reset over SDO and the drive gets a second run. True when it runs.
bool accepts_new_unit(tools::SingleDriveBus& bus, const Options& o, const std::string& slave_config,
                      const rclcpp::Logger& logger)
{
  uint16_t error_code = 0;
  OpCheck result = run_in_op(bus, error_code);
  if (result == OpCheck::FAULT)
  {
    std::cout << "The drive faulted on its first OP with the new unit (error code 0x" << std::hex << error_code
              << std::dec << "). Some drives do this once after a unit change. Resetting and checking again.\n";
    const auto* ethercat = connect(bus, o, slave_config);
    std::string error;
    if (ethercat == nullptr)
    {
      return false;
    }
    const ec::RetryingSdo sdo(ethercat->sdo_reader(), ethercat->sdo_writer(), RETRY, logger);
    if (!ec::reset_fault(sdo, o.address.ring_position, error))
    {
      std::cerr << error << "\n";
      return false;
    }
    result = run_in_op(bus, error_code);
  }
  if (result == OpCheck::FAULT)
  {
    std::cerr << "The drive faults in OP with error code 0x" << std::hex << error_code << std::dec
              << ": it does not accept the new settings.\n";
  }
  else if (result == OpCheck::NO_RUN)
  {
    std::cerr << "The drive did not run in OP, so the new unit is not confirmed.\n";
  }
  return result == OpCheck::RUNS;
}

/// Connect again and store the drive's settings.
bool store(const Options& o, const std::string& slave_config, const rclcpp::Logger& logger)
{
  tools::SingleDriveBus bus;
  const auto* ethercat = connect(bus, o, slave_config);
  if (ethercat == nullptr)
  {
    return false;
  }
  const ec::RetryingSdo sdo(ethercat->sdo_reader(), ethercat->sdo_writer(), RETRY, logger);
  std::string error;
  if (!ec::store_settings(sdo, o.address.ring_position, error))
  {
    std::cerr << error << "\n";
    return false;
  }
  std::cout << "Stored: the drive keeps these settings after a power cycle.\n";
  return true;
}

/// The plan of the change `o` asks for, made twice and SETTLE_WAIT apart. Empty, with the reason in `error`, when a
/// read fails or the drive's values changed between the two.
std::optional<std::vector<ec::PlannedValue>> settled_plan(const ec::RetryingSdo& sdo, const Options& o,
                                                          std::string& error)
{
  const uint16_t position = o.address.ring_position;
  const auto plan_once = [&]() {
    return o.command == "units" ? ec::plan_velocity_unit(sdo, position, *o.new_unit, error) :
                                  ec::plan_torque_sensor(sdo, position, error);
  };
  const auto first = plan_once();
  if (!first)
  {
    return std::nullopt;
  }
  std::this_thread::sleep_for(SETTLE_WAIT);
  const auto second = plan_once();
  if (!second)
  {
    return std::nullopt;
  }
  if (!ec::same_values(*first, *second))
  {
    error = "the drive's values changed between two reads. It may have just booted, run the command again.";
    return std::nullopt;
  }
  return second;
}

/// units and torque-sensor: plan, and with --apply write, check and store.
int change(const Options& o, const std::string& slave_config, const rclcpp::Logger& logger)
{
  tools::SingleDriveBus bus;
  const auto* ethercat = connect(bus, o, slave_config);
  if (ethercat == nullptr)
  {
    return 1;
  }
  const ec::RetryingSdo sdo(ethercat->sdo_reader(), ethercat->sdo_writer(), RETRY, logger);
  const uint16_t position = o.address.ring_position;
  std::string error;
  const auto plan = settled_plan(sdo, o, error);
  if (!plan)
  {
    std::cerr << "Cannot plan the change: " << error << "\n";
    return 1;
  }
  std::cout << "Plan for the drive at ring position " << position << ":\n";
  print_plan(*plan);
  if (!ec::possible(*plan))
  {
    std::cerr << "The values marked !! block the change. Nothing was written.\n";
    return 1;
  }
  if (std::none_of(plan->begin(), plan->end(), [](const auto& value) { return value.changes(); }))
  {
    std::cout << "The drive already has these settings, nothing to change.\n";
    return 0;
  }
  if (!o.apply)
  {
    std::cout << "Dry run, nothing was written. Add --apply to write the plan, and --store to save it.\n";
    return 0;
  }
  if (!ec::apply_plan(sdo, sdo, position, *plan, error))
  {
    std::cerr << "Applying failed: " << error << "\nPower-cycle the drive to undo what was written.\n";
    return 1;
  }
  std::cout << "Written to the drive's working memory. A power cycle undoes it.\n";
  if (o.command == "units")
  {
    if (!accepts_new_unit(bus, o, slave_config, logger))
    {
      std::cerr << "Nothing was stored. Power-cycle the drive to undo the change.\n";
      return 1;
    }
    std::cout << "The drive runs in OP with the new unit.\n";
    return !o.store || store(o, slave_config, logger) ? 0 : 1;
  }
  if (!o.store)
  {
    return 0;
  }
  if (!ec::store_settings(sdo, position, error))
  {
    std::cerr << error << "\n";
    return 1;
  }
  std::cout << "Stored: the drive keeps these settings after a power cycle.\n";
  return 0;
}

int show(const Options& o, const std::string& slave_config, const rclcpp::Logger& logger)
{
  tools::SingleDriveBus bus;
  const auto* ethercat = connect(bus, o, slave_config);
  if (ethercat == nullptr)
  {
    return 1;
  }
  const ec::RetryingSdo sdo(ethercat->sdo_reader(), ethercat->sdo_writer(), RETRY, logger);
  std::cout << "Commissioning of the drive at ring position " << o.address.ring_position << ":\n";
  print_rows(ec::read_commissioning(sdo, o.address.ring_position));
  return 0;
}
}  // namespace

int main(int argc, char** argv)
{
  const auto options = parse_options(argc, argv);
  if (!options)
  {
    return 2;
  }
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  const rclcpp::Logger logger = rclcpp::get_logger("drive_commission");
  int result = 1;
  try
  {
    const SlaveConfigWithoutSdo slave_config(options->address.slave_config);
    result = options->command == "show" ? show(*options, slave_config.path(), logger) :
                                          change(*options, slave_config.path(), logger);
  }
  catch (const YAML::Exception& e)
  {
    std::cerr << "Cannot read the slave_config " << options->address.slave_config << ": " << e.what() << "\n";
  }
  rclcpp::shutdown();
  return result;
}
