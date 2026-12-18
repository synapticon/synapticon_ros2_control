// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief A HAL with simulated CiA 402 drives whose joints move in Gazebo.

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "synapticon_hardware/cia402/cia402_hal.hpp"
#include "synapticon_hardware/drive_data.hpp"
#include "synapticon_hardware/hal_config.hpp"

namespace synapticon_gazebo
{

class JointLinkI;
struct JointSample;
class VelocityDrive;

/// @brief A HAL with one simulated CiA 402 drive per joint of a Gazebo model, loaded as `hal` value `gazebo_cia402`.
///
/// The drive has the state machine of a real one, so it must be enabled before the joint moves. The joint itself
/// is simulated by Gazebo: the HAL reads the model's JointStatePublisher and commands one JointController per
/// joint. Only the velocity mode (CSV) is served.
///
/// Parameters:
///   hardware: world and model (names in Gazebo, required unless every topic is given), joint_state_topic,
///             control_frequency [Hz, 500], mode_of_operation [9], connect_timeout [s, 30], state_timeout [s, 1]
///   joint:    command_topic, mode_of_operation (9), energize [true], quick_stop_option_code [6],
///             quick_stop_deceleration [rad/s^2, 20]
class GazeboCia402Hal : public synapticon_hardware::Cia402Hal
{
public:
  GazeboCia402Hal();
  /// A HAL on `link` instead of Gazebo, for tests.
  explicit GazeboCia402Hal(std::unique_ptr<JointLinkI> link);
  ~GazeboCia402Hal() override;

  bool setup(const synapticon_hardware::HalConfig& config) override;
  /// Waits up to connect_timeout for fresh joint states and a command subscriber for every joint.
  bool connect() override;
  bool start() override;
  /// False when the last joint states are older than state_timeout.
  bool read(std::vector<synapticon_hardware::DriveState>& states) override;
  bool stop() override;
  bool disconnect() override;
  /// The joints as setup() found them, also before connect().
  std::size_t joint_count() const override;
  bool is_connected() const override;
  bool quick_stop_available(std::size_t joint) const override;

protected:
  bool exchange_read() override;
  bool exchange_write() override;
  uint16_t statusword(std::size_t joint) const override;
  uint16_t error_code(std::size_t joint) const override;
  uint16_t last_controlword(std::size_t joint) const override;
  double speed(std::size_t joint) const override;
  double transport_position(std::size_t joint) const override;
  void write_controlword(std::size_t joint, uint16_t controlword) override;
  void write_setpoints(std::size_t joint, const synapticon_hardware::DriveCommand& command) override;
  void write_hold(std::size_t joint, double position) override;

private:
  /// The configuration from setup().
  struct Config;

  std::unique_ptr<JointLinkI> link_;
  std::unique_ptr<Config> config_;
  bool connected_{ false };
  bool fresh_{ false };  ///< the joint states of the last read are younger than state_timeout

  std::vector<VelocityDrive> drives_;
  std::vector<JointSample> samples_;                     ///< what Gazebo reported last
  std::vector<synapticon_hardware::DriveState> states_;  ///< what the last read saw
  std::vector<double> targets_;                          ///< velocity targets of the next write [rad/s]
  std::vector<uint16_t> controlwords_;
};

}  // namespace synapticon_gazebo
