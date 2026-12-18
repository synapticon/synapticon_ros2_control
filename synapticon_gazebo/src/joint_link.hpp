// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief JointLinkI: how the Gazebo HAL reaches the simulated joints.

#include <cstddef>
#include <string>
#include <vector>

namespace synapticon_gazebo
{

/// What the simulator reports of one joint.
struct JointSample
{
  double position{ 0.0 };  ///< [rad]
  double velocity{ 0.0 };  ///< [rad/s]
  double effort{ 0.0 };    ///< [Nm]
};

/// One joint of the link.
struct LinkJoint
{
  std::string name;           ///< joint name in the simulated model
  std::string command_topic;  ///< takes the joint's velocity [rad/s]
};

/// The topics of a link, with the joints in joint order.
struct LinkTopics
{
  std::string joint_state;  ///< reports all joints of the model
  std::vector<LinkJoint> joints;
};

/// @brief The joints of a simulated model: their states in, their velocities out.
class JointLinkI
{
public:
  virtual ~JointLinkI() = default;

  /// Subscribe and advertise on `topics`. False when a topic cannot be used.
  virtual bool open(const LinkTopics& topics) = 0;

  /// Leave all topics. open() may follow.
  virtual void close() = 0;

  /// @brief Copy the states received last into `samples`, one per joint.
  /// @param[out] samples  The joint states, untouched before the first complete report
  /// @param[out] age      Time since that report came in [s]
  /// @return false before the first report that holds every joint
  virtual bool latest(std::vector<JointSample>& samples, double& age) = 0;

  /// True once a Gazebo controller subscribes to this joint's velocity commands.
  virtual bool has_command_subscriber(std::size_t joint) const = 0;

  /// Ask `joint` to move at `velocity` [rad/s]. False when it could not be sent.
  virtual bool send_velocity(std::size_t joint, double velocity) = 0;
};

}  // namespace synapticon_gazebo
