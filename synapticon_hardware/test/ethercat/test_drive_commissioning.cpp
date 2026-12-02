// SPDX-License-Identifier: MIT
// Copyright (c) 2025-2026 Synapticon GmbH
// Copyright (c) 2026 b-robotized GmbH

/// @file
/// @brief The commissioning changes of the drive_commission tool, against a scripted object dictionary.

#include <cstdint>
#include <cstring>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include <gtest/gtest.h>

#include "synapticon_hardware/ethercat/drive_commissioning.hpp"

namespace
{
using namespace synapticon_hardware::ethercat;

constexpr uint32_t ABORT_NO_OBJECT = 0x06020000;
constexpr uint32_t RPM = 0x00B44700;
constexpr uint32_t CENTI_RPM = 0xFEB44700;
constexpr uint32_t MILLI_RPM = 0xFDB44700;
constexpr CoeAddress MAX_MOTOR_SPEED{ 0x6080, 0 };
constexpr CoeAddress VELOCITY_WINDOW{ 0x606D, 0 };
constexpr CoeAddress INTEGRAL_LIMIT{ 0x2012, 4 };
constexpr CoeAddress SENSOR_GAIN{ 0x2150, 4 };

using Key = std::pair<uint16_t, uint8_t>;

/// @brief One drive at ring position 0 that answers from a dictionary and keeps what is written to it.
class Dictionary : public SdoReader, public SdoWriter
{
public:
  void put(CoeAddress object, uint32_t value, std::size_t size = 4)
  {
    std::vector<uint8_t> bytes(size);
    for (std::size_t i = 0; i < size; ++i)
    {
      bytes[i] = static_cast<uint8_t>(value >> (8 * i));
    }
    objects_[{ object.index, object.subindex }] = bytes;
  }

  uint32_t get(CoeAddress object) const
  {
    uint32_t value = 0;
    const auto& bytes = objects_.at({ object.index, object.subindex });
    for (std::size_t i = 0; i < bytes.size(); ++i)
    {
      value |= static_cast<uint32_t>(bytes[i]) << (8 * i);
    }
    return value;
  }

  /// Answer reads of `object` with `abort_code`.
  void abort_reads(CoeAddress object, uint32_t abort_code)
  {
    read_aborts_[{ object.index, object.subindex }] = abort_code;
  }

  /// Answer writes of `object` with an abort, as a drive that refuses the value.
  void refuse(CoeAddress object)
  {
    refused_.insert({ object.index, object.subindex });
  }

  int upload(uint16_t, uint16_t index, uint8_t sub_index, std::vector<uint8_t>& bytes, std::size_t& size,
             uint32_t& abort_code) const override
  {
    if (const auto aborted = read_aborts_.find({ index, sub_index }); aborted != read_aborts_.end())
    {
      abort_code = aborted->second;
      return -1;
    }
    const auto found = objects_.find({ index, sub_index });
    if (found == objects_.end())
    {
      abort_code = ABORT_NO_OBJECT;
      return -1;
    }
    size = std::min(found->second.size(), bytes.size());
    std::copy_n(found->second.begin(), size, bytes.begin());
    return 0;
  }

  int download(uint16_t, uint16_t index, uint8_t sub_index, const std::vector<uint8_t>& bytes,
               uint32_t& abort_code) const override
  {
    writes.push_back({ index, sub_index });
    if (refused_.count({ index, sub_index }) > 0)
    {
      abort_code = 0x06090030;  // value range exceeded
      return -1;
    }
    objects_[{ index, sub_index }] = bytes;
    return 0;
  }

  mutable std::vector<Key> writes;

private:
  mutable std::map<Key, std::vector<uint8_t>> objects_;
  std::set<Key> refused_;
  std::map<Key, uint32_t> read_aborts_;
};

/// A drive in whole rpm with the cascaded position controller, as an ACTILINK-S comes delivered.
Dictionary drive_in_rpm()
{
  Dictionary drive;
  drive.put(coe::VELOCITY_UNIT, RPM);
  drive.put(POSITION_CONTROL_STRATEGY, CASCADED_POSITION_CONTROL, 2);
  drive.put(MAX_MOTOR_SPEED, 150);
  drive.put(coe::QUICK_STOP_DECELERATION, 5000);
  drive.put(VELOCITY_WINDOW, 20, 2);
  drive.put(INTEGRAL_LIMIT, 2147483647);  // off
  return drive;
}

const PlannedValue& entry(const std::vector<PlannedValue>& plan, CoeAddress object)
{
  for (const auto& value : plan)
  {
    if (value.object.index == object.index && value.object.subindex == object.subindex)
    {
      return value;
    }
  }
  throw std::out_of_range("not in the plan");
}

TEST(ParseVelocityUnit, ReadsNamesAndRawValues)
{
  EXPECT_EQ(parse_velocity_unit("rpm"), RPM);
  EXPECT_EQ(parse_velocity_unit("0.01rpm"), CENTI_RPM);
  EXPECT_EQ(parse_velocity_unit("0.001rpm"), MILLI_RPM);
  EXPECT_EQ(parse_velocity_unit("0.1rps"), 0xFFB40300u);
  EXPECT_EQ(parse_velocity_unit("0xFEB44700"), CENTI_RPM);
  EXPECT_FALSE(parse_velocity_unit("0.5rpm"));
  EXPECT_FALSE(parse_velocity_unit("rpm "));
  EXPECT_FALSE(parse_velocity_unit("0x12345678")) << "a raw value the stack does not understand";
  EXPECT_EQ(velocity_unit_name(CENTI_RPM), "0.01 rpm");
  EXPECT_EQ(velocity_unit_name(RPM), "rpm");
  EXPECT_EQ(velocity_unit_name(0x02B44700), "0x02B44700");
}

/// Velocities and accelerations scale with the unit. "No limit" values and objects the drive lacks are left alone.
TEST(PlanVelocityUnit, ConvertsTheValuesThatFollowTheUnit)
{
  const Dictionary drive = drive_in_rpm();
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_TRUE(possible(*plan));
  EXPECT_EQ(plan->front().planned, CENTI_RPM) << "the unit comes first";
  EXPECT_EQ(entry(*plan, MAX_MOTOR_SPEED).planned, 15000);
  EXPECT_EQ(entry(*plan, coe::QUICK_STOP_DECELERATION).planned, 500000);
  EXPECT_EQ(entry(*plan, VELOCITY_WINDOW).planned, 2000);
  EXPECT_FALSE(entry(*plan, INTEGRAL_LIMIT).changes());
  EXPECT_EQ(plan->size(), 5u) << "objects the drive does not have stay out of the plan";
}

/// SOMANET firmware answers some objects it lacks with a general error instead of "no object".
TEST(PlanVelocityUnit, LeavesOutObjectsTheDriveAnswersWithAGeneralError)
{
  Dictionary drive = drive_in_rpm();
  drive.abort_reads({ 0x607F, 0 }, 0x08000000);
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_EQ(plan->size(), 5u);

  drive.abort_reads({ 0x607F, 0 }, 0x06010000);  // read-only access: a real refusal, not a missing object
  EXPECT_FALSE(plan_velocity_unit(drive, 0, CENTI_RPM, error));
}

TEST(PlanVelocityUnit, BlocksAValueThatNoLongerFits)
{
  Dictionary drive = drive_in_rpm();
  drive.put(VELOCITY_WINDOW, 1000, 2);  // 1000 rpm is 100000 in 0.01 rpm, beyond uint16
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_FALSE(possible(*plan));
  EXPECT_TRUE(entry(*plan, VELOCITY_WINDOW).blocks);
}

/// Going to a coarser unit loses resolution: a value that would round to 0 or move by more than 1 % blocks.
TEST(PlanVelocityUnit, BlocksAValueThatRoundingWouldChange)
{
  Dictionary drive;
  drive.put(coe::VELOCITY_UNIT, MILLI_RPM);
  drive.put(MAX_MOTOR_SPEED, 150000);
  drive.put(VELOCITY_WINDOW, 400, 2);             // 0.4 rpm rounds to 0
  drive.put(coe::QUICK_STOP_DECELERATION, 2500);  // 2.5 rpm/s rounds to 3, 20 % off
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_FALSE(entry(*plan, MAX_MOTOR_SPEED).blocks);
  EXPECT_TRUE(entry(*plan, VELOCITY_WINDOW).blocks);
  EXPECT_TRUE(entry(*plan, coe::QUICK_STOP_DECELERATION).blocks);
}

/// With the simple PID position controller the integral limits are in mNm, so they stay.
TEST(PlanVelocityUnit, KeepsTheIntegralLimitOfTheSimplePid)
{
  Dictionary drive = drive_in_rpm();
  drive.put(POSITION_CONTROL_STRATEGY, 1, 2);
  drive.put(INTEGRAL_LIMIT, 300);
  std::string error;
  auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_FALSE(entry(*plan, INTEGRAL_LIMIT).changes());

  drive.put(POSITION_CONTROL_STRATEGY, CASCADED_POSITION_CONTROL, 2);
  plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_EQ(entry(*plan, INTEGRAL_LIMIT).planned, 30000);
}

TEST(PlanVelocityUnit, RefusesWithoutAReadableUnit)
{
  Dictionary drive;
  std::string error;
  EXPECT_FALSE(plan_velocity_unit(drive, 0, CENTI_RPM, error));
  EXPECT_NE(error.find("0x60A9"), std::string::npos) << error;
}

/// The unit is written first, then the values, and each is read back.
TEST(ApplyPlan, WritesTheChangesInOrder)
{
  Dictionary drive = drive_in_rpm();
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  ASSERT_TRUE(apply_plan(drive, drive, 0, *plan, error)) << error;
  EXPECT_EQ(drive.get(coe::VELOCITY_UNIT), CENTI_RPM);
  EXPECT_EQ(drive.get(MAX_MOTOR_SPEED), 15000u);
  ASSERT_FALSE(drive.writes.empty());
  EXPECT_EQ(drive.writes.front(), Key(0x60A9, 0));
  EXPECT_EQ(drive.writes.size(), 4u) << "the integral limit stays and is not written";
}

TEST(ApplyPlan, StopsAtAValueTheDriveRefuses)
{
  Dictionary drive = drive_in_rpm();
  drive.refuse(MAX_MOTOR_SPEED);
  std::string error;
  const auto plan = plan_velocity_unit(drive, 0, CENTI_RPM, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_FALSE(apply_plan(drive, drive, 0, *plan, error));
  EXPECT_NE(error.find("0x6080"), std::string::npos) << error;
}

TEST(StoreSettings, WritesTheSignature)
{
  Dictionary drive;
  std::string error;
  ASSERT_TRUE(store_settings(drive, 0, error)) << error;
  EXPECT_EQ(drive.get(STORE_ALL_SETTINGS), STORE_SIGNATURE);
}

/// The reset acts on the rising edge of bit 7, so the controlword goes to 0x80 and back to 0.
TEST(ResetFault, PulsesTheResetBit)
{
  Dictionary drive;
  std::string error;
  ASSERT_TRUE(reset_fault(drive, 0, error)) << error;
  EXPECT_EQ(drive.writes, (std::vector<Key>{ { 0x6040, 0 }, { 0x6040, 0 } }));
  EXPECT_EQ(drive.get({ 0x6040, 0 }), 0u);
}

/// A drive after a firmware flash: sensor type None. The plan sets Analog Input and keeps what is already right.
TEST(PlanTorqueSensor, SetsAnalogInputWithoutASensor)
{
  Dictionary drive;
  drive.put(coe::TORQUE_SENSOR_TYPE, 0, 1);
  drive.put({ 0x2150, 2 }, 0, 1);
  drive.put({ 0x2150, 3 }, 1, 1);
  drive.put(SENSOR_GAIN, 0);
  std::string error;
  const auto plan = plan_torque_sensor(drive, 0, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_TRUE(possible(*plan));
  ASSERT_TRUE(apply_plan(drive, drive, 0, *plan, error)) << error;
  EXPECT_EQ(drive.get(coe::TORQUE_SENSOR_TYPE), 1u);
  EXPECT_EQ(drive.writes.size(), 1u) << "only the type changes";
}

TEST(PlanTorqueSensor, BlocksWhenASensorGainIsSet)
{
  Dictionary drive;
  drive.put(coe::TORQUE_SENSOR_TYPE, 0, 1);
  drive.put({ 0x2150, 2 }, 0, 1);
  drive.put({ 0x2150, 3 }, 1, 1);
  const float gain = 2.5f;
  uint32_t bits = 0;
  std::memcpy(&bits, &gain, sizeof(bits));
  drive.put(SENSOR_GAIN, bits);
  std::string error;
  const auto plan = plan_torque_sensor(drive, 0, error);
  ASSERT_TRUE(plan) << error;
  EXPECT_FALSE(possible(*plan));
  EXPECT_EQ(value_text(entry(*plan, SENSOR_GAIN).now, "float32"), "2.5");
}

TEST(SameValues, NoticesAValueThatChangedBetweenTwoPlans)
{
  Dictionary drive;
  drive.put(coe::TORQUE_SENSOR_TYPE, 0, 1);
  drive.put({ 0x2150, 2 }, 0, 1);
  drive.put({ 0x2150, 3 }, 1, 1);
  drive.put(SENSOR_GAIN, 0);
  std::string error;
  const auto first = plan_torque_sensor(drive, 0, error);
  ASSERT_TRUE(first) << error;
  EXPECT_TRUE(same_values(*first, *plan_torque_sensor(drive, 0, error)));
  drive.put({ 0x2150, 3 }, 2, 1);
  EXPECT_FALSE(same_values(*first, *plan_torque_sensor(drive, 0, error)));
  EXPECT_FALSE(same_values(*first, {})) << "a plan with fewer objects";
}

TEST(ReadCommissioning, NamesWhatItCannotRead)
{
  Dictionary drive = drive_in_rpm();
  const auto rows = read_commissioning(drive, 0);
  ASSERT_FALSE(rows.empty());
  bool unit_shown = false;
  for (const auto& [name, value] : rows)
  {
    if (name.find("0x60A9") != std::string::npos)
    {
      unit_shown = value.find("rpm") != std::string::npos;
    }
    if (name.find("0x6076") != std::string::npos)
    {
      EXPECT_EQ(value, "not on this drive");
    }
  }
  EXPECT_TRUE(unit_shown);
}

}  // namespace
