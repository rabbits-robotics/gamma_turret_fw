#include "fake_servo.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <rabcl/component/st3215.hpp>

#include "board.hpp"

namespace
{

using Protocol = rabcl::St3215Protocol;

constexpr float START_POSITION = 1828.0f;  // [count] 起動したときの絶対角
constexpr float COUNTS_PER_TURN = 4096.0f;
constexpr float JAM_RELEASE_COUNTS = 85.0f;
constexpr int16_t IDLE_LOAD = 30;
constexpr int16_t JAM_LOAD = 1000;    // [0.1 %]
constexpr int16_t JAM_CURRENT = 500;  // [6.5 mA]
constexpr uint16_t LOAD_SIGN = 1u << 10;

}  // namespace

FakeServo::FakeServo()
: position_(START_POSITION)
{
  regs_[Protocol::REG_MODE] = static_cast<uint8_t>(Protocol::Mode::STEP);
  regs_[Protocol::REG_LOCK] = 1;
  regs_[Protocol::REG_PRESENT_VOLTAGE] = 120;
  regs_[Protocol::REG_PRESENT_TEMPERATURE] = 30;
}

std::vector<uint8_t> FakeServo::OnPacket(const std::vector<uint8_t> & packet)
{
  if (!responding_ || packet.size() < 6 || packet[2] != board::SERVO_ID) {
    return {};
  }
  std::vector<uint8_t> data;
  if (packet[4] == Protocol::INST_READ) {
    UpdatePresent();
    data.assign(regs_ + packet[5], regs_ + packet[5] + packet[6]);
  } else if (packet[4] == Protocol::INST_WRITE) {
    Write(packet[5], packet.data() + 6, static_cast<uint8_t>(packet[3] - 3));
  }
  std::vector<uint8_t> reply = {
    0xFF, 0xFF, board::SERVO_ID, static_cast<uint8_t>(data.size() + 2), 0};
  reply.insert(reply.end(), data.begin(), data.end());
  uint8_t sum = 0;
  for (size_t i = 2; i < reply.size(); ++i) {
    sum = static_cast<uint8_t>(sum + reply[i]);
  }
  reply.push_back(static_cast<uint8_t>(~sum));
  return reply;
}

void FakeServo::Advance(float dt)
{
  if (!IsTorqueOn() || remaining_ == 0.0f) {
    return;
  }
  const float speed = Protocol::GetU16(regs_ + Protocol::REG_GOAL_SPEED);
  float move = std::clamp(remaining_, -speed * dt, speed * dt);
  if (jammed_ && move > 0.0f) {
    move = std::clamp(jam_position_ - position_, 0.0f, move);  // 噛んだ所より先へは進めない
  }
  position_ += move;
  remaining_ -= move;
  if (jammed_ && position_ < jam_position_ - JAM_RELEASE_COUNTS) {
    jammed_ = false;
  }
}

void FakeServo::Jam()
{
  jammed_ = true;
  jam_position_ = position_;
}

uint8_t FakeServo::GetMode() const
{
  return regs_[Protocol::REG_MODE];
}

bool FakeServo::IsTorqueOn() const
{
  return regs_[Protocol::REG_TORQUE_ENABLE] != 0;
}

void FakeServo::Write(uint8_t reg, const uint8_t * data, uint8_t len)
{
  std::memcpy(regs_ + reg, data, len);
  if (reg == Protocol::REG_TORQUE_ENABLE) {
    remaining_ = 0.0f;
  } else if (reg == Protocol::REG_ACC && len == 7 && IsTorqueOn()) {
    remaining_ += Protocol::DecodeSigned(Protocol::GetU16(regs_ + Protocol::REG_GOAL_POSITION));
  }
}

void FakeServo::UpdatePresent()
{
  const bool step = GetMode() == static_cast<uint8_t>(Protocol::Mode::STEP);
  const float absolute = std::fmod(std::fmod(position_, COUNTS_PER_TURN) + COUNTS_PER_TURN, COUNTS_PER_TURN);
  const auto present = static_cast<int16_t>(std::lround(step ? remaining_ : absolute));
  const bool stuck = jammed_ && remaining_ > 0.0f && position_ >= jam_position_;
  const bool moving = remaining_ != 0.0f;
  const int16_t load = stuck ? JAM_LOAD : (moving ? IDLE_LOAD : 0);
  const int16_t current = stuck ? JAM_CURRENT : (moving ? IDLE_LOAD : 0);
  Protocol::PutU16(Protocol::EncodeSigned(present), regs_ + Protocol::REG_PRESENT_POSITION);
  Protocol::PutU16(
    static_cast<uint16_t>(load | LOAD_SIGN), regs_ + Protocol::REG_PRESENT_LOAD);
  Protocol::PutU16(Protocol::EncodeSigned(current), regs_ + Protocol::REG_PRESENT_CURRENT);
  regs_[Protocol::REG_MOVING] = moving ? 1 : 0;
}
