#include "scenarios.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <stdexcept>
#include <utility>

#include <rabcl/protocol/protocol.hpp>
#include <rabcl/utils/utils.hpp>

namespace
{

constexpr int64_t TICK_MS = FirmwareRig::TICK_US / 1000;

// PC の役。持っている指令を、10 ms ごとに全部送る
class Pilot
{
public:
  explicit Pilot(FirmwareRig & rig)
  : rig_(rig)
  {
  }

  rabcl::protocol::ChassisVel vel = {0.0f, 0.0f, 0.0f};
  rabcl::protocol::BodyPose pose = {0.5f, 0.0f, 0.0f};
  rabcl::protocol::JointCmd yaw = {robot::YAW, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  rabcl::protocol::JointCmd pitch = {robot::PITCH, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  bool view = true;    // 首の目標を送るか
  bool tuning = true;  // 調整用のモード（YAW_FF、IMU_LEAD）も送るか
  uint8_t modes[robot::MODE_COUNT] = {
    0, 0, 0, 0, 1, robot::TUNE_DEFAULT, robot::TUNE_DEFAULT};

  // 指令を送りながら ms だけ進める。each は 10 ms ごとに、始めからの時間 [s] で呼ぶ
  void Hold(int64_t ms, const std::function<void(float)> & each = nullptr)
  {
    for (int64_t t = 0; t < ms; t += TICK_MS) {
      if (each) {
        each(static_cast<float>(t) / 1000.0f);
      }
      Send();
      rig_.Run(FirmwareRig::TICK_US);
    }
  }

  // 何も送らずに ms だけ進める
  void Silent(int64_t ms)
  {
    rig_.Run(ms * 1000);
  }

private:
  void Send()
  {
    uint8_t buf[rabcl::protocol::MAX_FRAME];
    rig_.SendPc(buf, rabcl::protocol::EncodeChassisVel(vel, buf, sizeof(buf)));
    rig_.SendPc(buf, rabcl::protocol::EncodeBodyPose(pose, buf, sizeof(buf)));
    if (view) {
      const rabcl::protocol::JointCmd cmds[2] = {yaw, pitch};
      rig_.SendPc(buf, rabcl::protocol::EncodeJointCmd(cmds, 2, buf, sizeof(buf)));
    }
    rabcl::protocol::ModeCmd mode_cmds[robot::MODE_COUNT];
    for (uint8_t i = 0; i < robot::MODE_COUNT; ++i) {
      mode_cmds[i] = {i, modes[i]};
    }
    const uint8_t count = tuning ? robot::MODE_COUNT : robot::YAW_FF;
    rig_.SendPc(buf, rabcl::protocol::EncodeMode(mode_cmds, count, buf, sizeof(buf)));
  }

  FirmwareRig & rig_;
};

void SetPowered(FirmwareRig & rig, robot::Joint first, robot::Joint last, bool powered)
{
  for (uint8_t j = first; j <= last; ++j) {
    rig.GetMotor(static_cast<robot::Joint>(j)).SetPowered(powered);
  }
}

// --- 並び ---

// PC の指令が無いまま起動し、24V が遅れて入る
void Boot(FirmwareRig & rig, Pilot & pilot)
{
  SetPowered(rig, robot::YAW, robot::LEG_BL, false);
  pilot.Silent(350);
  SetPowered(rig, robot::YAW, robot::LEG_BL, true);
  pilot.Silent(650);
  pilot.vel = {0.2f, 0.1f, 0.3f};
  pilot.yaw.position = 0.3f;
  pilot.pitch.position = 0.1f;
  pilot.Hold(2000);
}

// 全モータの電源が 1 s 切れる。傾けて、首の Yaw に積分が積もった状態から
void PowerLossAll(FirmwareRig & rig, Pilot & pilot)
{
  rig.SetBody({0.0f, 0.0f, 0.0f}, 0.0f);
  pilot.pose = {0.7f, 0.1f, 0.0f};
  pilot.yaw.position = 0.5f;
  pilot.pitch.position = 0.2f;
  pilot.Hold(1000);
  // 首の軸に外から力がかかり続けた形: 目標から少しずらし続ける
  pilot.Hold(500, [&pilot](float t) {pilot.yaw.position = 0.5f + 0.04f * t;});
  SetPowered(rig, robot::YAW, robot::LEG_BL, false);
  pilot.Hold(1000);
  SetPowered(rig, robot::YAW, robot::LEG_BL, true);
  pilot.Hold(2000);
}

void PowerLossWheels(FirmwareRig & rig, Pilot & pilot)
{
  pilot.modes[robot::CHASSIS] = 1;
  pilot.Hold(1500);
  SetPowered(rig, robot::WHEEL_FR, robot::WHEEL_BL, false);
  pilot.Hold(1000);
  SetPowered(rig, robot::WHEEL_FR, robot::WHEEL_BL, true);
  pilot.Hold(2500);
}

// 脚 1 本のイネーブルが外れ、その間に車高を変える
void ReenableLeg(FirmwareRig & rig, Pilot & pilot)
{
  pilot.pose.height = 0.2f;
  pilot.Hold(1300);
  rig.GetMotor(robot::LEG_FR).SetError(0);
  pilot.pose.height = 0.9f;
  pilot.Hold(2700);
}

void LegTrip(FirmwareRig & rig, Pilot & pilot)
{
  pilot.Hold(1500);
  rig.GetMotor(robot::LEG_FR).SetTorque(robot::LEG_TORQUE_LIMIT + 0.5f);
  rig.GetMotor(robot::LEG_FL).SetTemperature(static_cast<uint8_t>(robot::LEG_TEMP_LIMIT) + 1);
  rig.GetMotor(robot::LEG_BR).SetError(0x0A);
  pilot.Hold(1000);
  // 直って、電源が入り直しても、止まったまま
  rig.GetMotor(robot::LEG_FR).SetTorque(0.0f);
  rig.GetMotor(robot::LEG_FL).SetTemperature(30);
  SetPowered(rig, robot::LEG_FR, robot::LEG_BR, false);
  pilot.Hold(500);
  SetPowered(rig, robot::LEG_FR, robot::LEG_BR, true);
  pilot.Hold(1500);
}

void CommandLost(FirmwareRig &, Pilot & pilot)
{
  pilot.yaw.position = 0.4f;
  pilot.vel = {0.3f, 0.0f, 0.5f};
  pilot.pose.height = 1.0f;
  pilot.Hold(1000);
  pilot.modes[robot::CHASSIS] = 1;
  pilot.modes[robot::FIRE] = 1;
  pilot.modes[robot::LOAD] = 1;
  pilot.pose.height = 0.0f;
  pilot.Hold(1000);
  pilot.Silent(1000);
  pilot.Hold(1500);
}

void Gains(FirmwareRig & rig, Pilot & pilot)
{
  rig.SetBody({0.0f, 0.0f, 0.0f}, 0.0f);
  const auto sweep = [&pilot](float t) {
      pilot.yaw.position = 0.8f * std::sin(4.0f * t);
      pilot.pitch.position = 0.15f * std::sin(3.0f * t);
    };
  const auto set_gains = [&pilot](float yaw_kp, float yaw_kd, float pitch_kp, float pitch_kd) {
      pilot.yaw.kp = yaw_kp;
      pilot.yaw.kd = yaw_kd;
      pilot.pitch.kp = pitch_kp;
      pilot.pitch.kd = pitch_kd;
    };
  pilot.Hold(1000, sweep);
  set_gains(2000.0f, 400.0f, 5.0f, 0.2f);
  pilot.modes[robot::YAW_FF] = 30;
  pilot.modes[robot::IMU_LEAD] = 40;
  pilot.Hold(1000, sweep);
  set_gains(9000.0f, 2000.0f, 30.0f, 5.0f);
  pilot.modes[robot::YAW_FF] = 200;
  pilot.modes[robot::IMU_LEAD] = 200;
  pilot.Hold(1000, sweep);
  pilot.Silent(1000);
  // 調整用の値を送らない操作に戻る。はじめは首の目標も送らず、最後に受けた目標を持ち続ける
  set_gains(0.0f, 0.0f, 0.0f, 0.0f);
  pilot.tuning = false;
  pilot.view = false;
  pilot.Hold(500);
  pilot.view = true;
  pilot.Hold(1500, sweep);
}

// 無限回転 3 s。途中から並進し、切って 2 s
void SpinWith(FirmwareRig & rig, Pilot & pilot, bool imu)
{
  if (imu) {
    rig.SetBody({0.2f, 0.05f, 0.0f}, 0.0f);
  }
  pilot.yaw.position = 0.2f;
  pilot.Hold(1000);
  pilot.modes[robot::CHASSIS] = 1;
  if (imu) {
    rig.SetBody(rig.GetBody(), robot::SPIN_SPEED);
  }
  pilot.Hold(1500);
  pilot.vel = {0.5f, 0.0f, 0.0f};
  pilot.Hold(1500);
  pilot.modes[robot::CHASSIS] = 0;
  pilot.Hold(300);
  if (imu) {
    rig.SetBody(rig.GetBody(), 0.0f);
  }
  pilot.Hold(1700);
}

void Spin(FirmwareRig & rig, Pilot & pilot)
{
  SpinWith(rig, pilot, true);
}

void SpinNoImu(FirmwareRig & rig, Pilot & pilot)
{
  SpinWith(rig, pilot, false);
}

// 無限回転中に IMU が切れ、向きが 1 rad ずれて戻る
void ImuSwitch(FirmwareRig & rig, Pilot & pilot)
{
  rig.SetBody({0.0f, 0.0f, 0.0f}, 0.0f);
  pilot.Hold(1000);
  pilot.modes[robot::CHASSIS] = 1;
  rig.SetBody(rig.GetBody(), robot::SPIN_SPEED);
  pilot.Hold(1500);
  rabcl::Attitude body = rig.GetBody();
  rig.ClearImu();
  pilot.Hold(1000);
  body.yaw = rabcl::Utils::WrapPi(body.yaw + 1.0f);
  rig.SetBody(body, robot::SPIN_SPEED);
  pilot.Hold(1500);
}

void Stabilize(FirmwareRig & rig, Pilot & pilot)
{
  rig.SetBody({0.0f, 0.0f, 0.0f}, 0.0f);
  pilot.pitch.position = 0.2f;
  pilot.Hold(1500);
  pilot.modes[robot::STABILIZE] = 0;
  pilot.Hold(500);
  rig.SetBody({0.0f, 0.1f, 0.0f}, 0.0f);
  pilot.Hold(1000);
  pilot.modes[robot::STABILIZE] = 1;
  pilot.Hold(1000);
}

// 首の目標が来る前に、首が手で動かされている
void ViewLate(FirmwareRig & rig, Pilot & pilot)
{
  pilot.view = false;
  pilot.Hold(1000);
  const float encoder = 0.8f + robot::YAW_ZERO_OFFSET;
  rig.GetMotor(robot::YAW).SetRawPosition(
    static_cast<uint16_t>(std::lround(encoder / (2.0f * robot::PI_F) * 65535.0f)));
  pilot.Hold(1000);
  pilot.view = true;
  pilot.Hold(1500);
}

void ViewSweep(FirmwareRig & rig, Pilot & pilot)
{
  rig.SetBody({0.0f, 0.0f, 0.0f}, 0.0f);
  pilot.Hold(500);
  pilot.Hold(
    4000, [&pilot](float t) {
      pilot.yaw.position = rabcl::Utils::WrapPi(2.0f * t);
      pilot.pitch.position = std::sin(3.0f * t);
    });
  pilot.Hold(1000);
}

void DriveLimits(FirmwareRig &, Pilot & pilot)
{
  pilot.vel = {1.0f, 1.0f, 0.0f};
  pilot.Hold(1000);
  pilot.vel = {3.0f, 3.0f, 5.0f};
  pilot.Hold(1000);
  pilot.vel = {0.0f, 0.0f, 0.0f};
  pilot.Hold(500);
  pilot.modes[robot::CHASSIS] = 1;
  pilot.vel = {-3.0f, 1.0f, -5.0f};
  pilot.Hold(1000);
  pilot.modes[robot::CHASSIS] = 0;
  pilot.vel = {0.0f, 0.0f, 0.0f};
  pilot.Hold(1000);
}

// 車高を変え、傾けたまま首を 1 周させる
void Pose(FirmwareRig &, Pilot & pilot)
{
  pilot.pose.height = 0.0f;
  pilot.Hold(1000);
  pilot.pose.height = 1.0f;
  pilot.Hold(1000);
  pilot.pose = {0.5f, 0.15f, 0.0f};
  pilot.Hold(1000);
  pilot.Hold(
    3000, [&pilot](float t) {
      pilot.yaw.position = rabcl::Utils::WrapPi(2.0f * robot::PI_F * t / 3.0f);
    });
  pilot.pose = {0.5f, 0.0f, -0.1f};
  pilot.Hold(500);
}

// 車輪、脚、首が動き出した所で、処理が 60 ms 止まる
void Stall(FirmwareRig & rig, Pilot & pilot)
{
  pilot.Hold(1000);
  pilot.modes[robot::CHASSIS] = 1;
  pilot.pose.height = 1.0f;
  pilot.yaw.position = 1.5f;
  pilot.Hold(50);
  rig.Stall(60000);
  pilot.Hold(1000);
}

void Feed(FirmwareRig & rig, Pilot & pilot)
{
  const auto load = [&pilot](uint8_t mode, int64_t ms) {
      pilot.modes[robot::LOAD] = mode;
      pilot.Hold(ms);
    };
  load(0, 1000);
  load(1, 1000);  // 押し続ける
  load(0, 500);
  load(1, 30);    // 短く叩く
  load(0, 470);
  load(2, 500);   // 逆転
  load(0, 500);
  load(1, 300);
  rig.GetServo().Jam();
  load(1, 1700);
  load(0, 1000);
  load(1, 500);
  rig.GetServo().SetResponding(false);  // 押したまま応答が無くなり、離したあとに戻る
  load(1, 400);
  load(0, 600);
  rig.GetServo().SetResponding(true);
  load(0, 2000);
}

using ScenarioFunction = void (*)(FirmwareRig &, Pilot &);
const std::pair<const char *, ScenarioFunction> SCENARIOS[] = {
  {"boot", Boot},
  {"power_loss_all", PowerLossAll},
  {"power_loss_wheels", PowerLossWheels},
  {"reenable_leg", ReenableLeg},
  {"leg_trip", LegTrip},
  {"command_lost", CommandLost},
  {"gains", Gains},
  {"spin", Spin},
  {"spin_no_imu", SpinNoImu},
  {"imu_switch", ImuSwitch},
  {"stabilize", Stabilize},
  {"view_late", ViewLate},
  {"view_sweep", ViewSweep},
  {"drive_limits", DriveLimits},
  {"pose", Pose},
  {"stall", Stall},
  {"feed", Feed},
};

}  // namespace

const std::vector<std::string> & ScenarioNames()
{
  static const std::vector<std::string> NAMES = [] {
      std::vector<std::string> names;
      for (const auto & scenario : SCENARIOS) {
        names.emplace_back(scenario.first);
      }
      return names;
    }();
  return NAMES;
}

void RunScenario(const std::string & name, FirmwareRig & rig)
{
  for (const auto & scenario : SCENARIOS) {
    if (name == scenario.first) {
      Pilot pilot(rig);
      scenario.second(rig, pilot);
      return;
    }
  }
  throw std::invalid_argument("知らない並び: " + name);
}
