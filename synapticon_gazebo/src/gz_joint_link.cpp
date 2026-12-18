// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief GzJointLink: joint states from and velocity commands to a Gazebo model.

#include "gz_joint_link.hpp"

#include <chrono>
#include <cstddef>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>

namespace synapticon_gazebo
{

struct GzJointLink::Reports
{
  /// Keep the joints of `model` when it holds all of them and the link is open. Runs in a gz-transport thread.
  void take(const gz::msgs::Model& model)
  {
    const std::lock_guard<std::mutex> lock(mutex);
    if (!open)
    {
      return;
    }
    for (std::size_t j = 0; j < names.size(); ++j)
    {
      bool found = false;
      for (const auto& joint : model.joint())
      {
        if (joint.name() == names[j])
        {
          incoming[j] = { joint.axis1().position(), joint.axis1().velocity(), joint.axis1().force() };
          found = true;
          break;
        }
      }
      if (!found)
      {
        return;
      }
    }
    received = incoming;
    received_at = std::chrono::steady_clock::now();
    complete = true;
  }

  std::mutex mutex;  ///< guards every member
  bool open{ false };
  std::vector<std::string> names;     ///< joint names, in joint order
  std::vector<JointSample> incoming;  ///< the report being read
  std::vector<JointSample> received;  ///< the last complete report
  std::chrono::steady_clock::time_point received_at{};
  bool complete{ false };
};

GzJointLink::GzJointLink() : reports_(std::make_shared<Reports>())
{
}

GzJointLink::~GzJointLink()
{
  close();
}

bool GzJointLink::open(const LinkTopics& topics)
{
  close();
  // New reports for each subscription, so a late callback of the one before cannot reach them.
  reports_ = std::make_shared<Reports>();
  {
    const std::lock_guard<std::mutex> lock(reports_->mutex);
    for (const auto& joint : topics.joints)
    {
      reports_->names.push_back(joint.name);
    }
    reports_->incoming.assign(topics.joints.size(), JointSample{});
    reports_->received.assign(topics.joints.size(), JointSample{});
    reports_->open = true;
  }
  node_ = std::make_unique<gz::transport::Node>();
  for (const auto& joint : topics.joints)
  {
    publishers_.push_back(node_->Advertise<gz::msgs::Double>(joint.command_topic));
    if (!publishers_.back())
    {
      close();
      return false;
    }
  }
  const std::function<void(const gz::msgs::Model&)> on_joint_state = [reports = reports_](const auto& model) {
    reports->take(model);
  };
  if (!node_->Subscribe(topics.joint_state, on_joint_state))
  {
    close();
    return false;
  }
  return true;
}

void GzJointLink::close()
{
  {
    const std::lock_guard<std::mutex> lock(reports_->mutex);
    reports_->open = false;
    reports_->complete = false;
  }
  publishers_.clear();
  node_.reset();
}

bool GzJointLink::latest(std::vector<JointSample>& samples, double& age)
{
  const std::lock_guard<std::mutex> lock(reports_->mutex);
  if (!reports_->complete)
  {
    return false;
  }
  samples = reports_->received;
  age = std::chrono::duration<double>(std::chrono::steady_clock::now() - reports_->received_at).count();
  return true;
}

bool GzJointLink::has_command_subscriber(std::size_t joint) const
{
  return joint < publishers_.size() && publishers_[joint].HasConnections();
}

bool GzJointLink::send_velocity(std::size_t joint, double velocity)
{
  if (joint >= publishers_.size())
  {
    return false;
  }
  gz::msgs::Double message;
  message.set_data(velocity);
  return publishers_[joint].Publish(message);
}

}  // namespace synapticon_gazebo
