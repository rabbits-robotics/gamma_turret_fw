// 偽のモータ 1 個。届いた指令に、生の CAN フレームで答える。
// 動きは、指令が効いたことが次の値に出るだけの簡単なもの（物理としては正しくない）
#ifndef FAKE_MOTOR_HPP_
#define FAKE_MOTOR_HPP_

#include <cstdint>
#include <optional>

#include <rabcl_esp32/can_bus.hpp>

#include "robot.hpp"

class FakeMotor
{
public:
  explicit FakeMotor(robot::Joint joint);

  // 指令を受けて、返事を返す。電源が無ければ返さない
  std::optional<rabcl_esp32::CanFrame> OnFrame(const rabcl_esp32::CanFrame & frame, int64_t now_us);

  void SetPowered(bool powered);  // 切 → 入で、DAMIAO はディセーブルに戻り、LK は最初の 2 枚だけ角度が 0 になる
  // DAMIAO の状態コード。8 以上は、イネーブルを受けても消えない
  void SetError(uint8_t error) {error_ = error;}
  void SetRawPosition(uint16_t raw);  // モータが送る生の角度
  void SetTorque(float torque) {torque_ = torque;}  // [Nm] DAMIAO のフィードバックのトルク
  void SetTemperature(uint8_t temperature) {temperature_ = temperature;}  // [℃]

private:
  void OnDamiao(const rabcl_esp32::CanFrame & frame, float dt);
  void OnLk(const rabcl_esp32::CanFrame & frame, float dt);
  rabcl_esp32::CanFrame Reply(uint8_t command) const;

  robot::Joint joint_;
  float position_range_;  // DAMIAO の送る範囲 ±[rad]（モータ軸）
  float velocity_range_;
  float torque_range_;
  bool powered_ = false;
  int boot_frames_ = 0;  // LK: 角度が 0 のままの残りの枚数
  uint8_t error_ = 0;
  float position_ = 0.0f;  // [rad] DAMIAO は ±範囲、LK は 0〜2π
  float velocity_ = 0.0f;  // [rad/s]
  float torque_ = 0.0f;
  int16_t current_ = 0;
  uint8_t temperature_ = 30;
  int64_t last_us_ = 0;
};

#endif  // FAKE_MOTOR_HPP_
