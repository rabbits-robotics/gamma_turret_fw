// 入力の並びが、狙った所を本当に通っているかのテスト（値が 1 ビットまで同じかは test_baseline.cpp）
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <map>
#include <vector>

#include <rabcl/component/st3215.hpp>
#include <rabcl/interface/can.hpp>
#include <rabcl/protocol/protocol.hpp>
#include <rabcl/utils/utils.hpp>

#include "firmware_rig.hpp"
#include "scenarios.hpp"

namespace
{

constexpr int64_t MS = 1000;
constexpr int64_t END = INT64_MAX;
constexpr uint8_t ENABLE = 0xFC;
constexpr uint8_t DISABLE = 0xFD;
constexpr uint8_t LK_READ = 0x9C;
constexpr uint8_t LK_TORQUE = 0xA1;
constexpr size_t CAN_HEADER = 5;  // ID 4 + DLC 1

struct Sample
{
  int64_t time_us;
  float value;
};

bool InRange(const Event & event, int64_t from_us, int64_t to_us)
{
  return event.time_us >= from_us && event.time_us < to_us;
}

// 関節に送った CAN のデータ（8 バイト）
std::vector<std::vector<uint8_t>> Frames(
  const Trace & trace, robot::Joint joint, int64_t from_us = 0, int64_t to_us = END)
{
  std::vector<std::vector<uint8_t>> frames;
  for (const Event & event : trace) {
    if (event.stream == CanStream(joint) && InRange(event, from_us, to_us)) {
      frames.emplace_back(event.data.begin() + CAN_HEADER, event.data.end());
    }
  }
  return frames;
}

bool IsSpecial(const std::vector<uint8_t> & frame, uint8_t last)
{
  return std::all_of(frame.begin(), frame.end() - 1, [](uint8_t b) {return b == 0xFF;}) &&
         frame.back() == last;
}

// DAMIAO の MIT 指令だけ（イネーブルとディセーブルを除く）
std::vector<std::vector<uint8_t>> MitFrames(
  const Trace & trace, robot::Joint joint, int64_t from_us = 0, int64_t to_us = END)
{
  auto frames = Frames(trace, joint, from_us, to_us);
  frames.erase(
    std::remove_if(
      frames.begin(), frames.end(),
      [](const auto & f) {return IsSpecial(f, ENABLE) || IsSpecial(f, DISABLE);}),
    frames.end());
  return frames;
}

float MitPosition(const std::vector<uint8_t> & frame, float range)
{
  return ((frame[0] << 8) | frame[1]) / 65535.0f * 2.0f * range - range;
}

float MitKp(const std::vector<uint8_t> & frame)
{
  return (((frame[3] & 0x0F) << 8) | frame[4]) / 4095.0f * rabcl::Can::DM_KP_MAX;
}

std::vector<Sample> WheelCommands(const Trace & trace, robot::Joint joint)
{
  std::vector<Sample> out;
  for (const Event & event : trace) {
    // 速度の指令は 0x200 + CAN_ID
    if (event.stream == CanStream(joint) && event.data[1] == 0x02) {
      float v;
      std::memcpy(&v, event.data.data() + CAN_HEADER, sizeof(v));
      out.push_back({event.time_us, v});
    }
  }
  return out;
}

// MOTOR_COMMAND の位置（PC に返す、関節の目標）
std::vector<Sample> Targets(
  const Trace & trace, robot::Joint joint, int64_t from_us = 0, int64_t to_us = END)
{
  std::vector<Sample> out;
  for (const Event & event : trace) {
    if (event.stream != Stream::PC_MOTOR_COMMAND || !InRange(event, from_us, to_us)) {
      continue;
    }
    rabcl::protocol::MotorCommand cmds[rabcl::protocol::MAX_MOTOR_COMMANDS];
    uint8_t count = 0;
    EXPECT_TRUE(
      rabcl::protocol::DecodeMotorCommand(
        event.data.data() + 1, static_cast<uint8_t>(event.data.size() - 1), cmds,
        rabcl::protocol::MAX_MOTOR_COMMANDS, count));
    for (uint8_t i = 0; i < count; ++i) {
      if (cmds[i].id == joint) {
        out.push_back({event.time_us, cmds[i].position});
      }
    }
  }
  return out;
}

// JOINT_STATE の角度のうち、time_us 以前の最後のもの
float AngleAt(const Trace & trace, robot::Joint joint, int64_t time_us)
{
  float angle = NAN;
  for (const Event & event : trace) {
    if (event.stream != Stream::PC_JOINT_STATE || event.time_us > time_us) {
      continue;
    }
    rabcl::protocol::JointState states[rabcl::protocol::MAX_JOINT_STATES];
    uint8_t count = 0;
    EXPECT_TRUE(
      rabcl::protocol::DecodeJointState(
        event.data.data() + 1, static_cast<uint8_t>(event.data.size() - 1), states,
        rabcl::protocol::MAX_JOINT_STATES, count));
    for (uint8_t i = 0; i < count; ++i) {
      if (states[i].id == joint) {
        angle = states[i].position;
      }
    }
  }
  return angle;
}

std::vector<uint32_t> ErrorFlags(const Trace & trace)
{
  std::vector<uint32_t> flags;
  for (const Event & event : trace) {
    rabcl::protocol::System system;
    if (event.stream == Stream::PC_SYSTEM &&
      rabcl::protocol::DecodeSystem(
        event.data.data() + 1, static_cast<uint8_t>(event.data.size() - 1), system))
    {
      flags.push_back(system.error_flags);
    }
  }
  return flags;
}

uint32_t ValueAt(const Trace & trace, Stream stream, int64_t time_us)
{
  uint32_t value = 0;
  for (const Event & event : trace) {
    if (event.stream == stream && event.time_us <= time_us) {
      value = event.data[0] | (event.data.size() > 1 ? event.data[1] << 8 : 0);
    }
  }
  return value;
}

float Travel(const std::vector<Sample> & samples)
{
  float sum = 0.0f;
  for (size_t i = 1; i < samples.size(); ++i) {
    sum += std::fabs(rabcl::Utils::WrapPi(samples[i].value - samples[i - 1].value));
  }
  return sum;
}

float MaxStep(const std::vector<Sample> & samples)
{
  float step = 0.0f;
  for (size_t i = 1; i < samples.size(); ++i) {
    step = std::max(
      step, std::fabs(rabcl::Utils::WrapPi(samples[i].value - samples[i - 1].value)));
  }
  return step;
}

std::pair<float, float> Range(const std::vector<Sample> & samples)
{
  float lo = INFINITY;
  float hi = -INFINITY;
  for (const Sample & s : samples) {
    lo = std::min(lo, s.value);
    hi = std::max(hi, s.value);
  }
  return {lo, hi};
}

}  // namespace

class Scenario : public ::testing::Test
{
protected:
  const Trace & Run(const char * name)
  {
    RunScenario(name, rig_);
    return rig_.GetTrace();
  }

  FirmwareRig rig_;
};

TEST_F(Scenario, Boot)
{
  const Trace & trace = Run("boot");
  const auto yaw = Frames(trace, robot::YAW, 0, 1000 * MS);
  ASSERT_GT(yaw.size(), 500u);
  for (const auto & frame : yaw) {
    ASSERT_EQ(LK_READ, frame[0]);
  }
  const auto pitch = MitFrames(trace, robot::PITCH, 0, 1000 * MS);
  ASSERT_GT(pitch.size(), 500u);
  for (const auto & frame : pitch) {
    ASSERT_EQ(0.0f, MitKp(frame));
  }
  ASSERT_FALSE(Frames(trace, robot::YAW, 2000 * MS).empty());
  EXPECT_EQ(LK_TORQUE, Frames(trace, robot::YAW, 2000 * MS).back()[0]);
}

TEST_F(Scenario, PowerLossAll)
{
  const auto flags = ErrorFlags(Run("power_loss_all"));
  const uint32_t bit = 1u << robot::ERROR_MOTOR_POWER_BIT;
  ASSERT_GE(flags.size(), 4u);
  EXPECT_TRUE(std::any_of(flags.begin(), flags.end(), [bit](uint32_t f) {return (f & bit) != 0;}));
  EXPECT_EQ(0u, flags.back() & bit);
}

TEST_F(Scenario, PowerLossWheels)
{
  const Trace & trace = Run("power_loss_wheels");
  for (const uint32_t flags : ErrorFlags(trace)) {
    EXPECT_EQ(0u, flags & (1u << robot::ERROR_MOTOR_POWER_BIT));
  }
  const auto commands = WheelCommands(trace, robot::WHEEL_FR);
  size_t i = 1;
  while (i < commands.size() && commands[i].time_us - commands[i - 1].time_us < 500 * MS) {
    ++i;
  }
  ASSERT_LT(i, commands.size()) << "途切れていない";
  EXPECT_GT(std::fabs(commands[i - 1].value), 15.0f);
  EXPECT_LE(std::fabs(commands[i].value), 3.001f);
  EXPECT_GT(std::fabs(commands.back().value), 15.0f);
}

TEST_F(Scenario, ReenableLeg)
{
  const Trace & trace = Run("reenable_leg");
  int64_t last_us = 0;
  for (const Event & event : trace) {
    if (event.stream != CanStream(robot::LEG_FR)) {
      continue;
    }
    const std::vector<uint8_t> frame(event.data.begin() + CAN_HEADER, event.data.end());
    if (IsSpecial(frame, ENABLE)) {
      continue;
    }
    if (last_us != 0 && event.time_us - last_us > 100 * MS) {
      const float target = MitPosition(frame, rabcl::Can::DM4310_PMAX);
      EXPECT_NEAR(AngleAt(trace, robot::LEG_FR, last_us + 100 * MS), target, 0.01f);
      // 止まっている間に車高を変えてあるので、行き先は離れている
      const auto frames = MitFrames(trace, robot::LEG_FR);
      EXPECT_GT(
        std::fabs(MitPosition(frames.back(), rabcl::Can::DM4310_PMAX) - target), 0.3f);
      return;
    }
    last_us = event.time_us;
  }
  FAIL() << "途切れていない";
}

TEST_F(Scenario, LegTrip)
{
  const Trace & trace = Run("leg_trip");
  for (const robot::Joint joint : {robot::LEG_FR, robot::LEG_FL, robot::LEG_BR}) {
    EXPECT_FALSE(MitFrames(trace, joint, 0, 1500 * MS).empty());
    const auto frames = Frames(trace, joint, 1600 * MS);
    ASSERT_GT(frames.size(), 100u);
    for (const auto & frame : frames) {
      ASSERT_TRUE(IsSpecial(frame, DISABLE));
    }
  }
  EXPECT_FALSE(MitFrames(trace, robot::LEG_BL, 1600 * MS).empty());
}

TEST_F(Scenario, CommandLost)
{
  const Trace & trace = Run("command_lost");
  EXPECT_EQ(robot::FIRE_PULSE_US, ValueAt(trace, Stream::ESC_PULSE, 1900 * MS));
  EXPECT_EQ(1u, ValueAt(trace, Stream::LOAD_MODE, 1900 * MS));
  EXPECT_EQ(robot::FIRE_IDLE_US, ValueAt(trace, Stream::ESC_PULSE, 2900 * MS));
  EXPECT_EQ(0u, ValueAt(trace, Stream::LOAD_MODE, 2900 * MS));
  EXPECT_EQ(robot::FIRE_PULSE_US, ValueAt(trace, Stream::ESC_PULSE, 3500 * MS));
  const auto yaw = Frames(trace, robot::YAW, 2800 * MS, 2900 * MS);
  ASSERT_FALSE(yaw.empty());
  EXPECT_EQ(LK_TORQUE, yaw.back()[0]);
}

TEST_F(Scenario, Gains)
{
  const Trace & trace = Run("gains");
  const auto kp_at = [&trace](int64_t time_us) {
      const auto frames = MitFrames(trace, robot::PITCH, 0, time_us);
      return frames.empty() ? NAN : MitKp(frames.back());
    };
  EXPECT_NEAR(5.0f, kp_at(1900 * MS), 0.13f);
  EXPECT_NEAR(robot::PITCH_KP_MAX, kp_at(2900 * MS), 0.13f);
  EXPECT_NEAR(robot::PITCH_KP, kp_at(3900 * MS), 0.13f);  // 途絶中
  EXPECT_NEAR(robot::PITCH_KP, kp_at(4900 * MS), 0.13f);  // 戻ったあと
}

TEST_F(Scenario, Spin)
{
  EXPECT_GT(Travel(Targets(Run("spin"), robot::YAW, 1000 * MS, 4000 * MS)), 8.0f);
}

TEST_F(Scenario, SpinNoImu)
{
  EXPECT_GT(Travel(Targets(Run("spin_no_imu"), robot::YAW, 1000 * MS, 4000 * MS)), 8.0f);
}

TEST_F(Scenario, ImuSwitch)
{
  const Trace & trace = Run("imu_switch");
  // 無限回転中なので、ふだんも 10 ms で 0.04 rad 動く。跳べば、寄せる速さの上限の 0.1 rad になる
  const auto targets = Targets(trace, robot::YAW, 2000 * MS);
  ASSERT_GT(targets.size(), 200u);
  EXPECT_LT(MaxStep(targets), robot::SPIN_SPEED * 0.01f + 0.02f);
  const auto flags = ErrorFlags(trace);
  const uint32_t bit = 1u << robot::ERROR_IMU_INVALID_BIT;
  EXPECT_TRUE(std::any_of(flags.begin(), flags.end(), [bit](uint32_t f) {return (f & bit) != 0;}));
  EXPECT_TRUE(std::any_of(flags.begin(), flags.end(), [bit](uint32_t f) {return (f & bit) == 0;}));
}

TEST_F(Scenario, Stabilize)
{
  const Trace & trace = Run("stabilize");
  const auto target_at = [&trace](int64_t time_us) {
      const auto targets = Targets(trace, robot::PITCH, 0, time_us);
      return targets.empty() ? NAN : targets.back().value;
    };
  const float before = target_at(1400 * MS);
  const float off = target_at(2900 * MS);
  const float on = target_at(END);
  EXPECT_NEAR(before, off, 0.005f);
  EXPECT_NEAR(before - 0.1f, on, 0.005f);
}

TEST_F(Scenario, ViewLate)
{
  const Trace & trace = Run("view_late");
  const auto targets = Targets(trace, robot::YAW);
  ASSERT_FALSE(targets.empty());
  EXPECT_GT(targets.front().time_us, 2000 * MS);
  // 最初の 10 ms で、寄せる速さの上限ぶんは動いている
  EXPECT_NEAR(0.8f, targets.front().value, robot::YAW_RAMP_RATE * 0.01f + 0.01f);
  EXPECT_NEAR(0.0f, targets.back().value, 0.01f);
}

TEST_F(Scenario, ViewSweep)
{
  const Trace & trace = Run("view_sweep");
  const auto pitch = Range(Targets(trace, robot::PITCH));
  EXPECT_FLOAT_EQ(robot::PITCH_MIN, pitch.first);
  EXPECT_FLOAT_EQ(robot::PITCH_MAX, pitch.second);
  const auto yaw = Range(Targets(trace, robot::YAW));
  EXPECT_LT(yaw.first, -3.0f);
  EXPECT_GT(yaw.second, 3.0f);
}

TEST_F(Scenario, DriveLimits)
{
  const auto wheel = Range(WheelCommands(Run("drive_limits"), robot::WHEEL_FR));
  const float peak = std::max(-wheel.first, wheel.second);
  EXPECT_LE(peak, robot::WHEEL_VEL_MAX + 0.001f);
  EXPECT_GT(peak, robot::WHEEL_VEL_MAX - 1.0f);
}

TEST_F(Scenario, Pose)
{
  const Trace & trace = Run("pose");
  for (const robot::Joint joint : {robot::LEG_FR, robot::LEG_FL, robot::LEG_BR, robot::LEG_BL}) {
    const auto height = Range(Targets(trace, joint, 0, 2000 * MS));
    EXPECT_GT(height.second - height.first, 1.0f);
    const auto tilt = Range(Targets(trace, joint, 3000 * MS));  // 傾けたまま首を回す
    EXPECT_GT(tilt.second - tilt.first, 0.3f);
  }
}

TEST_F(Scenario, Stall)
{
  // 止まっていた 60 ms のうち、進むのは上限の 50 ms ぶんだけ
  const auto commands = WheelCommands(Run("stall"), robot::WHEEL_FR);
  size_t i = 1;
  while (i < commands.size() && commands[i].time_us - commands[i - 1].time_us < 60 * MS) {
    ++i;
  }
  ASSERT_LT(i, commands.size()) << "止まっていない";
  const float step = std::fabs(commands[i].value - commands[i - 1].value);
  EXPECT_LE(step, robot::WHEEL_ACCEL_MAX * 0.05f + 0.2f);
  EXPECT_GT(step, robot::WHEEL_ACCEL_MAX * 0.04f + 0.2f);
}

TEST_F(Scenario, Feed)
{
  const Trace & trace = Run("feed");
  int steps = 0;
  int reverse_steps = 0;
  int recovery_backs = 0;
  int late_steps = 0;
  int64_t first_us = 0;
  for (const Event & event : trace) {
    // FF FF ID LEN 03 41 ACC 位置 2 時間 2 速度 2 CHK
    if (event.stream != Stream::SERVO || event.data.size() != 14 ||
      event.data[5] != rabcl::St3215Protocol::REG_ACC)
    {
      continue;
    }
    const int16_t move = rabcl::St3215Protocol::DecodeSigned(
      rabcl::St3215Protocol::GetU16(event.data.data() + 7));
    const uint16_t speed = rabcl::St3215Protocol::GetU16(event.data.data() + 11);
    if (speed == robot::FEED_STEP_SPEED) {
      first_us = first_us == 0 ? event.time_us : first_us;
      steps += event.time_us < 2400 * MS && move > 0 ? 1 : 0;
      reverse_steps += move < 0 ? 1 : 0;
      late_steps += event.time_us > 8000 * MS ? 1 : 0;
    } else if (event.time_us > 4000 * MS && move < 0) {
      ++recovery_backs;
    }
  }
  EXPECT_GE(first_us, 1000 * MS);
  EXPECT_NEAR(10, steps, 1);  // 押し続けて 1 s
  EXPECT_GE(reverse_steps, 3);
  EXPECT_GE(recovery_backs, 1);
  EXPECT_FALSE(rig_.GetServo().IsJammed());
  EXPECT_EQ(0, late_steps);  // 応答が戻ったあと、溜まった分を出さない
  EXPECT_TRUE(rig_.GetServo().IsTorqueOn());
}
