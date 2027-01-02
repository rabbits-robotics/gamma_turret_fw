// 仕掛け（FirmwareRig と偽物）そのもののテスト
#include <gtest/gtest.h>

#include <cstring>
#include <set>
#include <vector>

#include <rabcl/protocol/protocol.hpp>

#include "firmware_rig.hpp"

namespace
{

constexpr int64_t MS = 1000;
constexpr int64_t S = 1000 * MS;

uint32_t CanId(const Event & event)
{
  return event.data[0] | (event.data[1] << 8) | (event.data[2] << 16) |
         (static_cast<uint32_t>(event.data[3]) << 24);
}

bool IsCan(const Event & event)
{
  return event.stream <= Stream::CAN_UNKNOWN;
}

bool IsYaw(const Event & event)
{
  return event.stream == CanStream(robot::YAW);
}

void SendChassisVel(FirmwareRig & rig, float vx, float vy, float wz)
{
  uint8_t buf[rabcl::protocol::MAX_FRAME];
  rig.SendPc(buf, rabcl::protocol::EncodeChassisVel({vx, vy, wz}, buf, sizeof(buf)));
}

}  // namespace

TEST(FirmwareRig, SendsNothingToSilentMotorsButWakeUp)
{
  FirmwareRig rig(false);
  rig.Run(100 * MS);
  const std::vector<uint8_t> enable = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
  const std::vector<uint8_t> read_state = {0x9C, 0, 0, 0, 0, 0, 0, 0};
  std::set<uint32_t> ids;
  for (const Event & event : rig.GetTrace()) {
    if (!IsCan(event)) {
      continue;
    }
    ids.insert(CanId(event));
    const std::vector<uint8_t> payload(event.data.begin() + 5, event.data.end());
    EXPECT_EQ(IsYaw(event) ? read_state : enable, payload);
  }
  const std::set<uint32_t> expected = {
    0x141, 0x01, 0x43, 0x44, 0x45, 0x46, 0x07, 0x08, 0x09, 0x0A};
  EXPECT_EQ(expected, ids);
}

TEST(FirmwareRig, WheelsRunAfterCommand)
{
  FirmwareRig rig;
  for (int i = 0; i < 100; ++i) {
    SendChassisVel(rig, 0.5f, 0.0f, 0.0f);
    rig.Run(10 * MS);
  }
  float speed = 0.0f;
  for (const Event & event : rig.GetTrace()) {
    if (event.stream == CanStream(robot::WHEEL_FR) && CanId(event) == 0x243) {
      std::memcpy(&speed, event.data.data() + 5, sizeof(speed));
    }
  }
  EXPECT_GT(std::abs(speed), 1.0f);
}

TEST(FirmwareRig, SlotsAlternate)
{
  FirmwareRig rig;
  rig.Run(10 * MS);
  std::vector<Stream> can1;
  std::vector<Stream> can2;
  for (const Event & event : rig.GetTrace()) {
    if (IsCan(event)) {
      (event.stream <= CanStream(robot::PITCH) ? can1 : can2).push_back(event.stream);
    }
  }
  ASSERT_GE(can1.size(), robot::CAN1_JOINT_COUNT);
  ASSERT_GE(can2.size(), robot::CAN2_JOINT_COUNT);
  for (size_t i = 0; i < robot::CAN1_JOINT_COUNT; ++i) {
    EXPECT_EQ(CanStream(robot::CAN1_ORDER[i]), can1[i]);
  }
  for (size_t i = 0; i < robot::CAN2_JOINT_COUNT; ++i) {
    EXPECT_EQ(CanStream(robot::CAN2_ORDER[i]), can2[i]);
  }
}

TEST(FirmwareRig, ReportsStatesToPc)
{
  FirmwareRig rig;
  rig.Run(1 * S);
  std::set<uint8_t> joints;
  int infos = 0;
  for (const Event & event : rig.GetTrace()) {
    if (event.stream == Stream::PC_JOINT_STATE) {
      rabcl::protocol::JointState states[rabcl::protocol::MAX_JOINT_STATES];
      uint8_t count = 0;
      ASSERT_TRUE(
        rabcl::protocol::DecodeJointState(
          event.data.data() + 1, static_cast<uint8_t>(event.data.size() - 1), states,
          rabcl::protocol::MAX_JOINT_STATES, count));
      for (uint8_t i = 0; i < count; ++i) {
        joints.insert(states[i].id);
      }
    } else if (event.stream == Stream::PC_OTHER &&
      event.data[0] == static_cast<uint8_t>(rabcl::protocol::Type::INFO))
    {
      ++infos;
    }
  }
  EXPECT_EQ(static_cast<size_t>(robot::JOINT_COUNT - 1), joints.size());
  EXPECT_EQ(0u, joints.count(robot::ROLL));
  EXPECT_GE(infos, 1);
}

TEST(FirmwareRig, FeederConnects)
{
  FirmwareRig rig;
  rig.Run(2 * S);
  EXPECT_EQ(3, rig.GetServo().GetMode());
  EXPECT_TRUE(rig.GetServo().IsTorqueOn());
}

TEST(FirmwareRig, SameInputSameOutput)
{
  std::vector<Trace> traces;
  for (int run = 0; run < 2; ++run) {
    FirmwareRig rig;
    rig.SetBody({0.1f, 0.05f, 0.0f}, 0.5f);
    for (int i = 0; i < 100; ++i) {
      SendChassisVel(rig, 0.3f, 0.2f, 1.0f);
      rig.Run(10 * MS);
    }
    traces.push_back(rig.GetTrace());
  }
  ASSERT_GT(traces[0].size(), 1000u);
  ASSERT_EQ(traces[0].size(), traces[1].size());
  for (size_t i = 0; i < traces[0].size(); ++i) {
    ASSERT_EQ(traces[0][i].time_us, traces[1][i].time_us) << i;
    ASSERT_EQ(traces[0][i].stream, traces[1][i].stream) << i;
    ASSERT_EQ(traces[0][i].data, traces[1][i].data) << i;
  }
}
