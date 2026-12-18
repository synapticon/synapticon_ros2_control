// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

#pragma once

/// @file
/// @brief GzJointLink: the joints of a Gazebo model, through gz-transport.

#include <cstddef>
#include <memory>
#include <vector>

#include <gz/transport/Node.hh>

#include "joint_link.hpp"

namespace synapticon_gazebo
{

/// @brief Reads a model's JointStatePublisher and commands one JointController per joint.
///
/// Made for a simulation: send_velocity() publishes through gz-transport, which may allocate and lock.
class GzJointLink : public JointLinkI
{
public:
  GzJointLink();
  ~GzJointLink() override;

  bool open(const LinkTopics& topics) override;
  void close() override;
  bool latest(std::vector<JointSample>& samples, double& age) override;
  bool has_command_subscriber(std::size_t joint) const override;
  bool send_velocity(std::size_t joint, double velocity) override;

private:
  /// What the gz-transport thread and the control loop share.
  struct Reports;

  std::unique_ptr<gz::transport::Node> node_;
  std::vector<gz::transport::Node::Publisher> publishers_;
  /// Held by the subscription too, since gz-transport may still run a callback after the node is gone.
  std::shared_ptr<Reports> reports_;
};

}  // namespace synapticon_gazebo
