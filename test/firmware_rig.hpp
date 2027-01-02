// いまのファームウェアを PC の上で組み立て、決まった順番で時刻を進める。
// 制御を共通ライブラリへ移したときは、ここの組み立てだけを書き換え、入力と基準は変えない
#ifndef FIRMWARE_RIG_HPP_
#define FIRMWARE_RIG_HPP_

#include <cstddef>
#include <cstdint>
#include <memory>

#include <rabcl/controller/body_attitude.hpp>

#include "fake_motor.hpp"
#include "fake_servo.hpp"
#include "robot.hpp"
#include "trace.hpp"

class FirmwareRig
{
public:
  static constexpr int64_t STEP_US = 500;     // CAN の送信の 1 枠
  static constexpr int64_t TICK_US = 10000;   // 制御タスクの周期

  explicit FirmwareRig(bool motors_powered = true);  // 時刻 0 で全部を組み立てて始める
  ~FirmwareRig();
  FirmwareRig(const FirmwareRig &) = delete;
  FirmwareRig & operator=(const FirmwareRig &) = delete;

  void Run(int64_t duration_us);  // STEP_US ずつ進める
  void Stall(int64_t duration_us);  // 何も動かさずに、時刻だけ進める（処理が止まった形。TICK_US の倍数）
  void SendPc(const uint8_t * data, size_t len);  // 次の 10 ms の枠で届く
  // 胴体の本当の向き。yaw は yaw_rate [rad/s] で進む。呼ぶと IMU が有効になり、10 ms ごとに、胴体の向き + 首の角度が入る
  void SetBody(const rabcl::Attitude & body, float yaw_rate);
  void ClearImu();
  rabcl::Attitude GetBody() const;  // いまの胴体の本当の向き

  FakeMotor & GetMotor(robot::Joint joint);
  FakeServo & GetServo();
  int64_t GetNowUs() const;
  const Trace & GetTrace() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

#endif  // FIRMWARE_RIG_HPP_
