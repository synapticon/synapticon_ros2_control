// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief GazeboCia402Hal on a joint link without Gazebo: its setup, its call order and what reaches the joint.

#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include <gtest/gtest.h>

#include "joint_link.hpp"
#include "synapticon_gazebo/gazebo_cia402_hal.hpp"
#include "synapticon_hardware/cia402/state_machine.hpp"
#include "synapticon_hardware/drive_action.hpp"
#include "synapticon_hardware/drive_data.hpp"
#include "synapticon_hardware/hal_config.hpp"

namespace
{
using cia402::DeviceState;
using synapticon_gazebo::GazeboCia402Hal;
using synapticon_gazebo::JointSample;
using synapticon_gazebo::LinkTopics;
using synapticon_hardware::DriveAction;
using synapticon_hardware::DriveCommand;
using synapticon_hardware::DriveState;
using synapticon_hardware::HalConfig;

constexpr double DT = 0.002;  // [s], the period of the default control_frequency

/// What a test sees and sets of a FakeJointLink, which the HAL owns.
struct FakeJoint
{
  LinkTopics topics;
  bool open{ false };
  bool reporting{ true };   ///< false: no joint states come in
  bool subscribed{ true };  ///< false: no Gazebo controller listens for commands
  double age{ 0.0 };        ///< [s] reported age of the joint states
  double position{ 0.0 };   ///< [rad]
  double velocity{ 0.0 };   ///< [rad/s] the velocity sent last
};

/// One joint that takes every velocity at once and moves by one period per report.
class FakeJointLink : public synapticon_gazebo::JointLinkI
{
public:
  explicit FakeJointLink(std::shared_ptr<FakeJoint> joint) : joint_(std::move(joint))
  {
  }
  /// Keep the topics for the test to check.
  bool open(const LinkTopics& topics) override
  {
    joint_->topics = topics;
    joint_->open = true;
    return true;
  }
  void close() override
  {
    joint_->open = false;
  }
  /// Move the joint by one period and report it.
  bool latest(std::vector<JointSample>& samples, double& age) override
  {
    if (!joint_->reporting)
    {
      return false;
    }
    joint_->position += joint_->velocity * DT;
    samples.assign(1, { joint_->position, joint_->velocity, 0.0 });
    age = joint_->age;
    return true;
  }
  bool has_command_subscriber(std::size_t /*joint*/) const override
  {
    return joint_->subscribed;
  }

  bool send_velocity(std::size_t /*joint*/, double velocity) override
  {
    joint_->velocity = velocity;
    return true;
  }

private:
  std::shared_ptr<FakeJoint> joint_;
};

using Parameters = std::unordered_map<std::string, std::string>;

/// One joint with `joint_params`, under `hardware_params` plus the names of a world and a model.
HalConfig one_joint(const Parameters& joint_params = {}, Parameters hardware_params = {})
{
  hardware_params.insert({ { "world", "empty" }, { "model", "robot" } });
  HalConfig config;
  config.hardware_parameters = hardware_params;
  config.joints.push_back({ "joint_1", joint_params });
  return config;
}

/// A HAL on a fake joint, cycled like the control loop does.
class GazeboCia402 : public ::testing::Test
{
protected:
  /// Bring the HAL up to streaming with `joint_params`.
  void start(const Parameters& joint_params = {})
  {
    ASSERT_TRUE(hal_.setup(one_joint(joint_params)));
    ASSERT_TRUE(hal_.connect());
    ASSERT_TRUE(hal_.start());
  }

  /// Run `count` cycles with the present command. False when a read or a write failed.
  bool cycle(int count = 1)
  {
    bool ok = true;
    for (int i = 0; i < count; ++i)
    {
      ok = hal_.read(states_) && ok;
      ok = hal_.write({ command_ }) && ok;
    }
    return ok;
  }

  DeviceState device_state() const
  {
    return cia402::device_state(states_.at(0).status_word);
  }

  std::shared_ptr<FakeJoint> joint_{ std::make_shared<FakeJoint>() };
  GazeboCia402Hal hal_{ std::make_unique<FakeJointLink>(joint_) };
  std::vector<DriveState> states_;
  DriveCommand command_;
};

// --- Setup ------------------------------------------------------------------------

TEST_F(GazeboCia402, NamesTheTopicsAfterWorldModelAndJoint)
{
  start();
  EXPECT_EQ(joint_->topics.joint_state, "/world/empty/model/robot/joint_state");
  ASSERT_EQ(joint_->topics.joints.size(), 1u);
  EXPECT_EQ(joint_->topics.joints[0].name, "joint_1");
  EXPECT_EQ(joint_->topics.joints[0].command_topic, "/model/robot/joint/joint_1/cmd_vel");
}

TEST_F(GazeboCia402, TakesGivenTopicsWithoutWorldAndModel)
{
  HalConfig config;
  config.hardware_parameters = { { "joint_state_topic", "/states" } };
  config.joints.push_back({ "joint_1", { { "command_topic", "/velocity" } } });
  ASSERT_TRUE(hal_.setup(config));
  ASSERT_TRUE(hal_.connect());
  EXPECT_EQ(joint_->topics.joint_state, "/states");
  EXPECT_EQ(joint_->topics.joints[0].command_topic, "/velocity");
}

TEST_F(GazeboCia402, NeedsWorldAndModelForTopicsThatAreNotGiven)
{
  HalConfig config;
  config.hardware_parameters = { { "joint_state_topic", "/states" } };
  config.joints.push_back({ "joint_1", {} });
  EXPECT_FALSE(hal_.setup(config));
  config.hardware_parameters = { { "model", "robot" } };
  EXPECT_FALSE(hal_.setup(config));
}

struct InvalidCase
{
  const char* name;
  Parameters joint_params;
  Parameters hardware_params;
};

class InvalidSetup : public ::testing::TestWithParam<InvalidCase>
{
};

TEST_P(InvalidSetup, IsRefused)
{
  GazeboCia402Hal hal{ std::make_unique<FakeJointLink>(std::make_shared<FakeJoint>()) };
  EXPECT_FALSE(hal.setup(one_joint(GetParam().joint_params, GetParam().hardware_params)));
  EXPECT_EQ(hal.joint_count(), 0u);
  EXPECT_FALSE(hal.connect());
}

INSTANTIATE_TEST_SUITE_P(
    Cases, InvalidSetup,
    ::testing::Values(InvalidCase{ "PositionMode", { { "mode_of_operation", "8" } }, {} },
                      InvalidCase{ "ImpedanceModeForAllJoints", {}, { { "mode_of_operation", "-6" } } },
                      InvalidCase{ "NonNumericMode", { { "mode_of_operation", "csv" } }, {} },
                      InvalidCase{ "FractionalOptionCode", { { "quick_stop_option_code", "6.5" } }, {} },
                      InvalidCase{ "DecelerationWithUnit", { { "quick_stop_deceleration", "20rad" } }, {} },
                      InvalidCase{ "ZeroDecelerationWithDefaultRamp", { { "quick_stop_deceleration", "0" } }, {} },
                      InvalidCase{ "ZeroDecelerationWithOptionTwo",
                                   { { "quick_stop_option_code", "2" }, { "quick_stop_deceleration", "0" } },
                                   {} },
                      InvalidCase{ "NonBooleanEnergize", { { "energize", "maybe" } }, {} },
                      InvalidCase{ "ZeroFrequency", {}, { { "control_frequency", "0" } } },
                      InvalidCase{ "ZeroConnectTimeout", {}, { { "connect_timeout", "0" } } },
                      InvalidCase{ "NegativeStateTimeout", {}, { { "state_timeout", "-1" } } }),
    [](const auto& info) { return std::string(info.param.name); });

TEST_F(GazeboCia402, NeedsAJoint)
{
  EXPECT_FALSE(hal_.setup(HalConfig{}));
}

TEST_F(GazeboCia402, AcceptsZeroDecelerationWithoutARamp)
{
  EXPECT_TRUE(hal_.setup(one_joint({ { "quick_stop_option_code", "0" }, { "quick_stop_deceleration", "0" } })));
}

// --- Call order -------------------------------------------------------------------

TEST_F(GazeboCia402, EachStepNeedsTheOneBefore)
{
  EXPECT_FALSE(hal_.connect());
  ASSERT_TRUE(hal_.setup(one_joint()));
  EXPECT_FALSE(hal_.start());
  EXPECT_FALSE(hal_.enable());
  ASSERT_TRUE(hal_.connect());
  EXPECT_FALSE(hal_.read(states_));
  EXPECT_FALSE(hal_.enable());
  EXPECT_FALSE(hal_.setup(one_joint()));
  ASSERT_TRUE(hal_.start());
  EXPECT_TRUE(hal_.read(states_));
  EXPECT_TRUE(hal_.stop());
  EXPECT_TRUE(hal_.disconnect());
  EXPECT_FALSE(joint_->open);
}

/// An up-call on the rung the HAL is on, and a down-call for a rung it is not on, succeed and change nothing.
TEST_F(GazeboCia402, CallsForTheRungItIsOnChangeNothing)
{
  ASSERT_TRUE(hal_.setup(one_joint()));
  EXPECT_TRUE(hal_.disable());
  EXPECT_TRUE(hal_.stop());
  EXPECT_TRUE(hal_.disconnect());
  ASSERT_TRUE(hal_.connect());
  EXPECT_TRUE(hal_.connect());
  EXPECT_TRUE(hal_.disable());
  EXPECT_TRUE(hal_.stop());
  ASSERT_TRUE(hal_.start());
  EXPECT_TRUE(hal_.start());
  ASSERT_TRUE(hal_.enable());
  EXPECT_TRUE(hal_.enable());
  EXPECT_TRUE(hal_.is_ready());
}

TEST_F(GazeboCia402, ConnectAgainAfterDisconnect)
{
  start();
  ASSERT_TRUE(hal_.disconnect());
  ASSERT_TRUE(hal_.connect());
  ASSERT_TRUE(hal_.start());
  EXPECT_TRUE(hal_.enable());
}

TEST_F(GazeboCia402, ConnectFailsWithoutJointStates)
{
  joint_->reporting = false;
  ASSERT_TRUE(hal_.setup(one_joint({}, { { "connect_timeout", "0.05" } })));
  EXPECT_FALSE(hal_.connect());
  EXPECT_FALSE(hal_.is_connected());
  EXPECT_FALSE(joint_->open);
}

TEST_F(GazeboCia402, ConnectFailsWithoutACommandSubscriber)
{
  joint_->subscribed = false;
  ASSERT_TRUE(hal_.setup(one_joint({}, { { "connect_timeout", "0.05" } })));
  EXPECT_FALSE(hal_.connect());
  EXPECT_FALSE(hal_.is_connected());
  EXPECT_FALSE(joint_->open);
}

// --- The joint --------------------------------------------------------------------

TEST_F(GazeboCia402, AnUnpoweredDriveKeepsTheJointAtRest)
{
  start();
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  EXPECT_EQ(device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(joint_->velocity, 0.0);
}

TEST_F(GazeboCia402, AnEnabledDriveMovesTheJointAndReportsIt)
{
  start();
  ASSERT_TRUE(hal_.enable());
  EXPECT_TRUE(hal_.is_enabled());
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  EXPECT_EQ(device_state(), DeviceState::OPERATION_ENABLED);
  EXPECT_EQ(joint_->velocity, 1.0);
  EXPECT_EQ(states_[0].velocity, 1.0);
  EXPECT_GT(states_[0].position, 0.0);
  EXPECT_EQ(states_[0].mode_of_operation, 9);
}

TEST_F(GazeboCia402, DisableStopsTheJoint)
{
  start();
  ASSERT_TRUE(hal_.enable());
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  ASSERT_TRUE(hal_.disable());
  ASSERT_TRUE(cycle());
  EXPECT_EQ(device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(joint_->velocity, 0.0);
}

TEST_F(GazeboCia402, StopAndDisconnectStopAMovingJoint)
{
  start();
  ASSERT_TRUE(hal_.enable());
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  EXPECT_TRUE(hal_.stop());
  EXPECT_EQ(joint_->velocity, 0.0);

  ASSERT_TRUE(hal_.start());
  ASSERT_TRUE(hal_.enable());
  ASSERT_TRUE(cycle(10));
  EXPECT_EQ(joint_->velocity, 1.0);
  EXPECT_TRUE(hal_.disconnect());
  EXPECT_EQ(joint_->velocity, 0.0);
}

TEST_F(GazeboCia402, AQuickStopActionBrakesOnTheRamp)
{
  start({ { "quick_stop_deceleration", "10" } });
  ASSERT_TRUE(hal_.enable());
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  command_.drive_action = DriveAction::QUICK_STOP;
  ASSERT_TRUE(cycle(5));
  EXPECT_EQ(device_state(), DeviceState::QUICK_STOP_ACTIVE);
  EXPECT_LT(joint_->velocity, 1.0);
  EXPECT_GT(joint_->velocity, 0.8);
  // 1 rad/s at 10 rad/s^2 takes 0.1 s, so 50 cycles.
  ASSERT_TRUE(cycle(60));
  EXPECT_EQ(joint_->velocity, 0.0);
  EXPECT_EQ(device_state(), DeviceState::QUICK_STOP_ACTIVE);
}

TEST_F(GazeboCia402, AJointWithoutEnergizeStaysUnpowered)
{
  start({ { "energize", "false" } });
  ASSERT_TRUE(hal_.enable());
  command_.velocity = 1.0;
  ASSERT_TRUE(cycle(10));
  EXPECT_EQ(device_state(), DeviceState::SWITCH_ON_DISABLED);
  EXPECT_EQ(joint_->velocity, 0.0);
}

// --- Stale joint states -----------------------------------------------------------

TEST_F(GazeboCia402, ReadFailsOnJointStatesOlderThanTheTimeout)
{
  start();
  joint_->age = 0.9;
  EXPECT_TRUE(hal_.read(states_));
  joint_->age = 1.1;
  EXPECT_FALSE(hal_.read(states_));
  joint_->age = 0.0;
  EXPECT_TRUE(hal_.read(states_));
}

/// Gazebo ended while the joint turned: the last joint states still show it moving.
TEST_F(GazeboCia402, AMovingDriveGoesDownWithoutFreshJointStates)
{
  start();
  ASSERT_TRUE(hal_.enable());
  command_.velocity = 2.0;
  ASSERT_TRUE(cycle(10));
  joint_->reporting = false;
  const auto begin = std::chrono::steady_clock::now();
  EXPECT_TRUE(hal_.disable());
  // 2 rad/s at 20 rad/s^2 takes 0.1 s. The wait for a joint that never comes to rest would take 3 s.
  EXPECT_LT(std::chrono::steady_clock::now() - begin, std::chrono::seconds(1));
  EXPECT_EQ(joint_->velocity, 0.0);
  EXPECT_TRUE(hal_.stop());
}

}  // namespace
