// 偽の ST3215。レジスタを持ち、送られたバイト列に答え、ステップの指令ぶん動く
#ifndef FAKE_SERVO_HPP_
#define FAKE_SERVO_HPP_

#include <cstdint>
#include <vector>

class FakeServo
{
public:
  FakeServo();
  std::vector<uint8_t> OnPacket(const std::vector<uint8_t> & packet);
  void Advance(float dt);  // dt [s] だけ動かす

  void SetResponding(bool responding) {responding_ = responding;}
  // 正転の側に球が噛んだ。1 セルの半分より多く戻ると外れる
  void Jam();
  bool IsJammed() const {return jammed_;}
  uint8_t GetMode() const;
  bool IsTorqueOn() const;
  float GetPosition() const {return position_;}  // [count] 回ったぶんの合計

private:
  void Write(uint8_t reg, const uint8_t * data, uint8_t len);
  void UpdatePresent();

  uint8_t regs_[128] = {};
  bool responding_ = true;
  bool jammed_ = false;
  float jam_position_ = 0.0f;
  float position_ = 0.0f;
  float remaining_ = 0.0f;  // ステップモードで、目標までの残り
};

#endif  // FAKE_SERVO_HPP_
