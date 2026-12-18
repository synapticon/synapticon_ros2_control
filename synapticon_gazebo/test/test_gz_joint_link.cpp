// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief GzJointLink against a gz-transport node of the test, without a Gazebo server.

#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>

#include <gz/msgs/double.pb.h>
#include <gz/msgs/model.pb.h>
#include <gz/transport/Node.hh>

#include "gz_joint_link.hpp"

namespace
{
using synapticon_gazebo::GzJointLink;
using synapticon_gazebo::JointSample;
using synapticon_gazebo::LinkTopics;

constexpr std::chrono::seconds WAIT_LIMIT{ 5 };
constexpr std::chrono::milliseconds POLL{ 10 };
const char* const STATE_TOPIC = "/test/joint_state";
const char* const COMMAND_TOPIC = "/test/cmd_vel";

/// Call `done` every POLL until it returns true or WAIT_LIMIT is over. `between` runs before each call.
bool wait_until(const std::function<bool()>& done, const std::function<void()>& between = [] {})
{
  const auto give_up = std::chrono::steady_clock::now() + WAIT_LIMIT;
  while (std::chrono::steady_clock::now() < give_up)
  {
    between();
    if (done())
    {
      return true;
    }
    std::this_thread::sleep_for(POLL);
  }
  return false;
}

/// A model report with one joint per name, each at `position` rad.
gz::msgs::Model model_with(const std::vector<std::string>& names, double position)
{
  gz::msgs::Model model;
  for (const auto& name : names)
  {
    auto* joint = model.add_joint();
    joint->set_name(name);
    joint->mutable_axis1()->set_position(position);
    joint->mutable_axis1()->set_velocity(2.0 * position);
    joint->mutable_axis1()->set_force(3.0 * position);
  }
  return model;
}

/// The model side of the link: it reports joints and takes the velocity of joint_2.
class GzJointLinkTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    states_ = model_.Advertise<gz::msgs::Model>(STATE_TOPIC);
    const std::function<void(const gz::msgs::Double&)> on_command = [this](const auto& message) {
      const std::lock_guard<std::mutex> lock(mutex_);
      commanded_ = message.data();
    };
    ASSERT_TRUE(model_.Subscribe(COMMAND_TOPIC, on_command));
  }

  /// Report `model` until the link has a sample. False when it never has one.
  bool report_until_received(const gz::msgs::Model& model)
  {
    double age = 0.0;
    return wait_until([&] { return link_.latest(samples_, age); }, [&] { states_.Publish(model); });
  }

  std::optional<double> commanded()
  {
    const std::lock_guard<std::mutex> lock(mutex_);
    return commanded_;
  }

  const LinkTopics topics_{ STATE_TOPIC, { { "joint_1", "/test/unused" }, { "joint_2", COMMAND_TOPIC } } };
  gz::transport::Node model_;
  gz::transport::Node::Publisher states_;
  std::mutex mutex_;
  std::optional<double> commanded_;
  GzJointLink link_;
  std::vector<JointSample> samples_;
};

TEST_F(GzJointLinkTest, HasNoSampleBeforeTheFirstReport)
{
  ASSERT_TRUE(link_.open(topics_));
  double age = 0.0;
  EXPECT_FALSE(link_.latest(samples_, age));
}

TEST_F(GzJointLinkTest, DeliversTheJointsInJointOrder)
{
  ASSERT_TRUE(link_.open(topics_));
  auto model = model_with({ "joint_2", "other", "joint_1" }, 0.0);
  model.mutable_joint(0)->mutable_axis1()->set_position(2.0);
  model.mutable_joint(2)->mutable_axis1()->set_position(1.0);
  model.mutable_joint(2)->mutable_axis1()->set_velocity(0.5);
  model.mutable_joint(2)->mutable_axis1()->set_force(0.25);
  ASSERT_TRUE(report_until_received(model));
  ASSERT_EQ(samples_.size(), 2u);
  EXPECT_EQ(samples_[0].position, 1.0);
  EXPECT_EQ(samples_[0].velocity, 0.5);
  EXPECT_EQ(samples_[0].effort, 0.25);
  EXPECT_EQ(samples_[1].position, 2.0);
}

TEST_F(GzJointLinkTest, IgnoresAReportThatLacksAJoint)
{
  ASSERT_TRUE(link_.open(topics_));
  ASSERT_TRUE(report_until_received(model_with({ "joint_1", "joint_2" }, 1.0)));
  // The partial report comes first, so once the full one with 3.0 is in, the partial one was read and dropped.
  states_.Publish(model_with({ "joint_1" }, 2.0));
  const auto full = model_with({ "joint_1", "joint_2" }, 3.0);
  double age = 0.0;
  ASSERT_TRUE(wait_until([&] { return link_.latest(samples_, age) && samples_[1].position == 3.0; },
                         [&] { states_.Publish(full); }));
  EXPECT_EQ(samples_[0].position, 3.0);
}

TEST_F(GzJointLinkTest, ReportsTheAgeOfTheLastSample)
{
  ASSERT_TRUE(link_.open(topics_));
  ASSERT_TRUE(report_until_received(model_with({ "joint_1", "joint_2" }, 1.0)));
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  double age = 0.0;
  ASSERT_TRUE(link_.latest(samples_, age));
  EXPECT_GE(age, 0.1);
  EXPECT_LT(age, 2.0);
}

TEST_F(GzJointLinkTest, ReportsCommandSubscribersPerJoint)
{
  ASSERT_TRUE(link_.open(topics_));
  EXPECT_FALSE(link_.has_command_subscriber(0));
  ASSERT_TRUE(wait_until([&] { return link_.has_command_subscriber(1); }));
  EXPECT_FALSE(link_.has_command_subscriber(2));
}

TEST_F(GzJointLinkTest, SendsTheVelocityOfAJointOnItsTopic)
{
  ASSERT_TRUE(link_.open(topics_));
  ASSERT_TRUE(wait_until([&] { return commanded() == 1.5; }, [&] { link_.send_velocity(1, 1.5); }));
  EXPECT_FALSE(link_.send_velocity(2, 1.0));
}

TEST_F(GzJointLinkTest, ForgetsItsSampleWhenClosedAndTakesNewOnesWhenOpenedAgain)
{
  ASSERT_TRUE(link_.open(topics_));
  ASSERT_TRUE(report_until_received(model_with({ "joint_1", "joint_2" }, 1.0)));
  link_.close();
  double age = 0.0;
  EXPECT_FALSE(link_.latest(samples_, age));
  EXPECT_FALSE(link_.send_velocity(1, 1.0));

  ASSERT_TRUE(link_.open(topics_));
  EXPECT_FALSE(link_.latest(samples_, age));
  ASSERT_TRUE(report_until_received(model_with({ "joint_1", "joint_2" }, 4.0)));
  EXPECT_EQ(samples_[0].position, 4.0);
}

}  // namespace
