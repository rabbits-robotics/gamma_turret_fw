#include "fake_motor.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <rabcl/interface/can.hpp>

namespace
{

constexpr float TWO_PI = 2.0f * static_cast<float>(M_PI);
constexpr float MAX_DT_S = 0.05f;
constexpr float DM2325_GEAR = rabcl::Can::DM2325_GR;
constexpr float MIT_FOLLOW = 0.05f;        // MIT の指令 1 回で、目標との差のこれだけ寄る
constexpr float LK_ACCEL = 0.0005f;        // 1 回で、指令値 1 につき速度がこれだけ変わる [rad/s]
constexpr float LK_DRAG = 0.02f;           // 1 回で、速度がこの割合だけ落ちる
constexpr int LK_BOOT_FRAMES = 2;
constexpr uint8_t DM_ENABLED = 1;
constexpr uint8_t DM_FAULT_MIN = 8;

uint16_t ToRaw(float value, float range, uint16_t max)
{
  const float clamped = std::clamp(value, -range, range);
  return static_cast<uint16_t>(std::lround((clamped + range) / (2.0f * range) * max));
}

float FromRaw(uint16_t raw, float range, uint16_t max)
{
  return static_cast<float>(raw) / max * 2.0f * range - range;
}

bool IsSpecial(const uint8_t data[8], uint8_t last)
{
  return std::all_of(data, data + 7, [](uint8_t b) {return b == 0xFF;}) && data[7] == last;
}

}  // namespace

FakeMotor::FakeMotor(robot::Joint joint)
: joint_(joint), position_range_(0.0f), velocity_range_(0.0f), torque_range_(0.0f)
{
  using rabcl::Can;
  switch (robot::JOINTS[joint].motor) {
    case robot::MotorType::LK_MHF5005:
      position_ = robot::YAW_ZERO_OFFSET;  // 正面
      break;
    case robot::MotorType::DM3507:
      position_range_ = Can::DM3507_PMAX;
      velocity_range_ = Can::DM3507_VMAX;
      torque_range_ = Can::DM3507_TMAX;
      position_ = -robot::PITCH_ZERO_OFFSET;  // 水平
      break;
    case robot::MotorType::DM2325:
      position_range_ = Can::DM2325_PMAX;
      velocity_range_ = Can::DM2325_VMAX;
      torque_range_ = Can::DM2325_TMAX;
      break;
    case robot::MotorType::DM4310:
      position_range_ = Can::DM4310_PMAX;
      velocity_range_ = Can::DM4310_VMAX;
      torque_range_ = Can::DM4310_TMAX;
      position_ = 0.2f;
      break;
  }
}

std::optional<rabcl_esp32::CanFrame> FakeMotor::OnFrame(
  const rabcl_esp32::CanFrame & frame, int64_t now_us)
{
  if (!powered_) {
    return std::nullopt;
  }
  const float dt = std::min(static_cast<float>(now_us - last_us_) / 1e6f, MAX_DT_S);
  last_us_ = now_us;
  if (robot::IsDm(robot::JOINTS[joint_].motor)) {
    OnDamiao(frame, dt);
  } else {
    OnLk(frame, dt);
  }
  const rabcl_esp32::CanFrame reply = Reply(frame.data[0]);
  if (boot_frames_ > 0) {
    --boot_frames_;
  }
  return reply;
}

void FakeMotor::SetPowered(bool powered)
{
  if (powered && !powered_) {
    error_ = 0;
    velocity_ = 0.0f;
    current_ = 0;
    boot_frames_ = LK_BOOT_FRAMES;
  }
  powered_ = powered;
}

void FakeMotor::SetRawPosition(uint16_t raw)
{
  position_ = robot::IsDm(robot::JOINTS[joint_].motor) ?
    FromRaw(raw, position_range_, 65535) : raw / 65535.0f * TWO_PI;
}

void FakeMotor::OnDamiao(const rabcl_esp32::CanFrame & frame, float dt)
{
  if (IsSpecial(frame.data, 0xFC)) {
    if (error_ < DM_FAULT_MIN) {
      error_ = DM_ENABLED;
    }
    return;
  }
  if (IsSpecial(frame.data, 0xFD)) {
    if (error_ < DM_FAULT_MIN) {
      error_ = 0;
    }
    velocity_ = 0.0f;
    return;
  }
  if (error_ != DM_ENABLED) {
    velocity_ = 0.0f;
    return;
  }
  if (robot::IsWheel(joint_)) {
    std::memcpy(&velocity_, frame.data, sizeof(velocity_));
    position_ += velocity_ * DM2325_GEAR * dt;  // 送る角度はモータ軸
    position_ = std::remainder(position_, 2.0f * position_range_);
    return;
  }
  const uint16_t raw_position = static_cast<uint16_t>((frame.data[0] << 8) | frame.data[1]);
  const uint16_t raw_kp = static_cast<uint16_t>(((frame.data[3] & 0x0F) << 8) | frame.data[4]);
  float move = 0.0f;
  if (raw_kp > 0) {
    move = (FromRaw(raw_position, position_range_, 65535) - position_) * MIT_FOLLOW;
  }
  position_ += move;
  velocity_ = dt > 0.0f ? move / dt : 0.0f;
}

void FakeMotor::OnLk(const rabcl_esp32::CanFrame & frame, float dt)
{
  current_ = 0;
  if (frame.data[0] == 0xA1) {
    current_ = static_cast<int16_t>(frame.data[4] | (frame.data[5] << 8));
  }
  velocity_ += current_ * LK_ACCEL - velocity_ * LK_DRAG;
  position_ = std::fmod(position_ + velocity_ * dt + TWO_PI, TWO_PI);
}

rabcl_esp32::CanFrame FakeMotor::Reply(uint8_t command) const
{
  rabcl_esp32::CanFrame reply;
  reply.id = robot::JOINTS[joint_].mst_id;
  reply.dlc = 8;
  uint8_t * d = reply.data;
  if (robot::IsDm(robot::JOINTS[joint_].motor)) {
    const uint16_t position = ToRaw(position_, position_range_, 65535);
    const uint16_t velocity = ToRaw(velocity_, velocity_range_, 4095);
    const uint16_t torque = ToRaw(torque_, torque_range_, 4095);
    // 先頭は CAN_ID の下位 8 bit に状態 << 4 が重なる（CAN_ID が 16 以上だと混ざる）
    d[0] = static_cast<uint8_t>((robot::JOINTS[joint_].can_id & 0xFF) | (error_ << 4));
    d[1] = static_cast<uint8_t>(position >> 8);
    d[2] = static_cast<uint8_t>(position & 0xFF);
    d[3] = static_cast<uint8_t>(velocity >> 4);
    d[4] = static_cast<uint8_t>(((velocity & 0x0F) << 4) | (torque >> 8));
    d[5] = static_cast<uint8_t>(torque & 0xFF);
    d[6] = temperature_;
    d[7] = temperature_;
    return reply;
  }
  const auto speed = static_cast<int16_t>(
    std::clamp(velocity_ * 180.0f / static_cast<float>(M_PI), -32000.0f, 32000.0f));
  const uint16_t angle = boot_frames_ > 0 ?
    0 : static_cast<uint16_t>(std::lround(position_ / TWO_PI * 65535.0f));
  d[0] = command;
  d[1] = temperature_;
  d[2] = static_cast<uint8_t>(current_ & 0xFF);
  d[3] = static_cast<uint8_t>((current_ >> 8) & 0xFF);
  d[4] = static_cast<uint8_t>(speed & 0xFF);
  d[5] = static_cast<uint8_t>((speed >> 8) & 0xFF);
  d[6] = static_cast<uint8_t>(angle & 0xFF);
  d[7] = static_cast<uint8_t>(angle >> 8);
  return reply;
}
