#include "control.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

#include <esp_timer.h>
#include <rabcl/interface/can.hpp>
#include <rabcl/utils/utils.hpp>

namespace proto = rabcl::protocol;

namespace
{

class Critical
{
public:
  explicit Critical(portMUX_TYPE & lock) : lock_(lock) {taskENTER_CRITICAL(&lock_);}
  ~Critical() {taskEXIT_CRITICAL(&lock_);}

private:
  portMUX_TYPE & lock_;
};

constexpr rabcl::LegDamperConfig LEG_CONFIG = {
  robot::LEG_KP, robot::LEG_KD, robot::LEG_FRICTION_FF, robot::LEG_FRICTION_DEAD, robot::LEG_FRICTION_FULL,
  robot::LEG_VELOCITY_TAU, robot::LEG_RAMP_RATE};

// 調整用のゲイン: 使う条件を満たし、受けた値が 0 より大きければ、上限で切って使う。それ以外は既定の値
float TuneGain(bool use, float value, float fallback, float max)
{
  return use && std::isfinite(value) && value > 0.0f ? std::min(value, max) : fallback;
}

// 調整用のモードの値: 受けていて TUNE_DEFAULT でなければ、上限で切った値 × scale。それ以外は既定の値
float TuneMode(bool present, uint8_t value, uint8_t max, float scale, float fallback)
{
  return present && value != robot::TUNE_DEFAULT ?
         static_cast<float>(std::min(value, max)) * scale : fallback;
}

void FillFrame(uint32_t id, const uint8_t data[8], rabcl_esp32::CanFrame & out)
{
  out.id = id;
  out.dlc = 8;
  out.ext = false;
  out.rtr = false;
  std::memcpy(out.data, data, 8);
}

}  // namespace

Controller::Controller(Comm & comm, ImuStore & imu)
: comm_(comm), imu_(imu),
  legs_{LegControl(LEG_CONFIG), LegControl(LEG_CONFIG), LegControl(LEG_CONFIG), LegControl(LEG_CONFIG)},
  omni_(robot::WHEEL_D, robot::BODY_D),
  wheel_ramp_(rabcl::WheelRampConfig{
      robot::WHEEL_ACCEL_MAX, robot::CHASSIS_ROT_SIGN * static_cast<float>(robot::WHEEL_D / robot::BODY_D)}),
  posture_(rabcl::BodyPostureConfig{
      robot::LEG_LINKAGE, robot::LEG_DROP_MIN, robot::LEG_DROP_MAX, robot::LEG_TILT_RADIUS,
      {robot::LEG_AZIMUTH[0], robot::LEG_AZIMUTH[1], robot::LEG_AZIMUTH[2], robot::LEG_AZIMUTH[3]}}),
  yaw_pid_(rabcl::AnglePidConfig{
      robot::YAW_KP, robot::YAW_KI, robot::YAW_KD, robot::YAW_OUTPUT_MAX,
      robot::YAW_I_MAX, robot::YAW_I_ZONE, robot::YAW_I_DEADBAND, robot::YAW_I_VEL_MAX}),
  yaw_cmd_rate_(rabcl::AngleRateConfig{robot::YAW_VEL_FF_TAU, robot::YAW_RAMP_RATE}),
  watchdog_(robot::WATCHDOG_S)
{
}

// --- フィードバック ---

void Controller::SetFeedback(robot::Joint joint, const rabcl::MotorInfo & info, uint8_t err)
{
  if (joint >= robot::JOINT_COUNT) {
    return;
  }
  Critical critical(lock_);
  JointState & js = joints_[joint];
  js.info = info;
  js.err = err;
  const bool first_or_resumed = js.rx == 0 || js.stale;
  js.rx = js.rx + 1;
  if (first_or_resumed) {
    js.fresh_rx = 1;
  } else if (js.fresh_rx < UINT32_MAX) {
    js.fresh_rx = js.fresh_rx + 1;
  }
  js.last_fb_us = esp_timer_get_time();
  js.stale = false;
  const bool was_enabled = js.enabled;
  if (robot::IsDm(robot::JOINTS[joint].motor)) {
    js.enabled = err == DM_ERR_ENABLED;
  } else {
    js.enabled = true;
  }
  if (robot::IsLeg(joint)) {
    if (js.enabled && !was_enabled) {
      js.reanchor = true;  // 再イネーブル後の最初の指令は現在角から（段差を作らない）
    }
    // モータ側の異常コードは復帰させない（復帰は再起動）
    if (err >= DM_ERR_FAULT_MIN) {
      js.tripped = true;
    }
    if (js.enabled && !js.tripped) {
      const bool over_torque = std::fabs(info.torque_) > robot::LEG_TORQUE_LIMIT;
      const bool over_temp = info.temperature_ > robot::LEG_TEMP_LIMIT;
      if (over_torque || over_temp) {
        js.tripped = true;
      }
    }
  }
}

Controller::JointStatus Controller::GetStatus(robot::Joint joint) const
{
  JointStatus status = {};
  if (joint >= robot::JOINT_COUNT) {
    return status;
  }
  Critical critical(lock_);
  const JointState & js = joints_[joint];
  status.info = js.info;
  status.err = js.err;
  status.enabled = js.enabled;
  status.tripped = js.tripped;
  status.stale = js.stale;
  status.rx = js.rx;
  status.target = js.target;
  return status;
}

float Controller::yaw_angle() const
{
  Critical critical(lock_);
  return joints_[robot::YAW].info.position_;
}

float Controller::pitch_angle() const
{
  Critical critical(lock_);
  return joints_[robot::PITCH].info.position_;
}

bool Controller::NeedsEnable(robot::Joint joint) const
{
  if (joint >= robot::JOINT_COUNT || joint == robot::ROLL) {
    return false;  // Roll はモータが無い
  }
  Critical critical(lock_);
  const JointState & js = joints_[joint];
  if (!robot::IsDm(robot::JOINTS[joint].motor)) {
    return js.rx == 0 || js.stale;  // LK: 最初の / 復電後のフィードバックを引き出す状態読み出し
  }
  return !js.tripped;
}

// --- 指令 ---

bool Controller::BuildCommand(robot::Joint joint, int64_t now_us, rabcl_esp32::CanFrame & out)
{
  CommandSnapshot cmd;
  {
    Critical critical(lock_);
    cmd = snapshot_;
  }
  if (robot::IsWheel(joint)) {
    return BuildWheel(joint, now_us, cmd, out);
  }
  if (robot::IsLeg(joint)) {
    return BuildLeg(joint, now_us, cmd, out);
  }
  if (joint == robot::YAW) {
    return BuildYaw(now_us, cmd, out);
  }
  if (joint == robot::PITCH) {
    return BuildPitch(cmd, out);
  }
  return false;  // ROLL: モータが無い
}

float Controller::ChassisWz(const CommandSnapshot & cmd) const
{
  if (cmd.lost) {
    return 0.0f;
  }
  float wz = std::clamp(cmd.chassis_vel.wz, -robot::CHASSIS_ROT_MAX, robot::CHASSIS_ROT_MAX);
  if (cmd.infinite_rotation) {
    wz += robot::SPIN_SPEED;
  }
  return wz;
}

bool Controller::BuildWheel(
  robot::Joint joint, int64_t now_us, const CommandSnapshot & cmd, rabcl_esp32::CanFrame & out)
{
  double vx = 0.0;
  double vy = 0.0;
  if (!cmd.lost) {
    // 並進は、合成の大きさで切る（向きは保つ。斜めでも上限は同じ）
    vx = cmd.chassis_vel.vx;
    vy = cmd.chassis_vel.vy;
    rabcl::Utils::LimitNorm(vx, vy, robot::CHASSIS_VEL_MAX);
  }
  const float wz = ChassisWz(cmd);
  float yaw_angle;
  uint32_t rx;
  bool stale;
  {
    Critical critical(lock_);
    yaw_angle = joints_[robot::YAW].info.position_;
    rx = joints_[joint].rx;
    stale = joints_[joint].stale;
  }
  if (rx == 0 || stale) {
    return false;  // フィードバックが来るまで / 途絶中（電源断）は送らない
  }
  double wheel[4];
  omni_.CalcVel(vx, vy, robot::CHASSIS_ROT_SIGN * wz, wheel[0], wheel[1], wheel[2], wheel[3], yaw_angle);
  // 旋回分は 4 輪共通（OmniDrive の式）。上限を超えるときは並進分だけ縮めて旋回を保つ
  const double rot_raw = static_cast<double>(robot::CHASSIS_ROT_SIGN * wz) * robot::BODY_D / robot::WHEEL_D;
  const double rot = std::clamp(
    rot_raw, -static_cast<double>(robot::WHEEL_VEL_MAX), static_cast<double>(robot::WHEEL_VEL_MAX));
  double trans_max = 0.0;
  for (double & w : wheel) {
    w -= rot_raw;
    trans_max = std::max(trans_max, std::fabs(w));
  }
  const double budget = robot::WHEEL_VEL_MAX - std::fabs(rot);
  const double scale = (trans_max > budget && trans_max > 0.0) ? budget / trans_max : 1.0;
  for (double & w : wheel) {
    w = rot + scale * w;
  }
  // 車輪に送る直前で、4 輪をそろえて加速の上限を掛ける（上限で縮めたあとなので、指令を 0 にすればすぐ下がり始める）
  const float target[4] = {
    static_cast<float>(wheel[0]), static_cast<float>(wheel[1]), static_cast<float>(wheel[2]),
    static_cast<float>(wheel[3])};
  float v;
  {
    Critical critical(lock_);
    const float dt = wheel_last_us_ == 0 ?
      0.0f : std::clamp(static_cast<float>(now_us - wheel_last_us_) / 1e6f, 0.0f, MAX_DT_S);
    wheel_last_us_ = now_us;
    wheel_ramp_.Update(target, dt);
    v = robot::WHEEL_SIGN * wheel_ramp_.wheel(joint - robot::WHEEL_FR);
  }

  uint8_t data[8];
  rabcl::Can::PrepareDMMotorVelocityCmd(v, data);
  FillFrame(board::DM_VELOCITY_CMD_BASE + robot::JOINTS[joint].can_id, data, out);
  {
    Critical critical(lock_);
    joints_[joint].target = v;
    joints_[joint].effort = 0.0f;
    joints_[joint].commanded = true;
  }
  return true;
}

bool Controller::BuildLeg(
  robot::Joint joint, int64_t now_us, const CommandSnapshot & cmd, rabcl_esp32::CanFrame & out)
{
  const size_t i = joint - robot::LEG_FR;
  LegControl & leg = legs_[i];
  JointState state;
  float yaw_angle;
  {
    Critical critical(lock_);
    state = joints_[joint];
    yaw_angle = joints_[robot::YAW].info.position_;
  }
  uint8_t data[8];
  if (state.tripped) {
    // トルク / 温度超過: ディセーブルを送り続ける（モータの LED で分かる。復帰は再起動）
    rabcl::Can::PrepareDMMotorDisable(data);
    FillFrame(robot::JOINTS[joint].can_id, data, out);
    return true;
  }
  if (!state.enabled || state.rx == 0 || state.stale) {
    return false;  // イネーブル応答が来るまで / 途絶中（電源断）は MIT 指令を送らない
  }
  if (state.reanchor) {
    // 起動時と再イネーブル時: 今の位置を目標にして保持（勝手に動かない。目標はここからランプで動く）
    leg.damper.Reset(state.info.position_);
    leg.last_cmd_us = now_us;
    Critical critical(lock_);
    joints_[joint].reanchor = false;
  }
  float target = leg.damper.ramped_target();
  if (cmd.body_pose_present) {
    float targets[4];
    posture_.Solve(
      cmd.body_pose.height, cmd.body_pose.roll, cmd.body_pose.pitch, yaw_angle, targets);
    target = targets[i];
  }
  float dt = static_cast<float>(now_us - leg.last_cmd_us) / 1e6f;
  leg.last_cmd_us = now_us;
  dt = std::clamp(dt, 0.0f, MAX_DT_S);
  // 荷重分の tff = 荷重 [N] × 車輪の下がりのヤコビアン [m/rad]（姿勢で変わる）
  const float load_torque =
    robot::LEG_LOAD_FORCE * posture_.linkage().DropJacobian(state.info.position_);
  const rabcl::MitCommand mit =
    leg.damper.Update(target, state.info.position_, state.info.velocity_, dt, load_torque);
  rabcl::Can::PrepareDMMotorMITCmd(
    mit.pos, mit.vel, mit.kp, mit.kd, mit.tff,
    rabcl::Can::DM4310_PMAX, rabcl::Can::DM4310_VMAX, rabcl::Can::DM4310_TMAX, data);
  FillFrame(robot::JOINTS[joint].can_id, data, out);
  {
    Critical critical(lock_);
    joints_[joint].target = mit.pos;
    joints_[joint].effort = mit.tff;
    joints_[joint].commanded = true;  // トリップ時のディセーブル送信では立てない（指令ではない）
  }
  return true;
}

bool Controller::BuildYaw(int64_t now_us, const CommandSnapshot & cmd, rabcl_esp32::CanFrame & out)
{
  JointState state;
  float vel_target;
  {
    Critical critical(lock_);
    state = joints_[robot::YAW];
    vel_target = wheel_ramp_.yaw_rate_target() + cmd.yaw_ff_rate;
  }
  // 調整用のゲインが変わったら差し替える（積もった積分は残る）
  if (cmd.yaw_kp != yaw_pid_.config().kp || cmd.yaw_kd != yaw_pid_.config().kd) {
    rabcl::AnglePidConfig config = yaw_pid_.config();
    config.kp = cmd.yaw_kp;
    config.kd = cmd.yaw_kd;
    yaw_pid_.SetConfig(config);
  }
  if (state.rx == 0 || state.stale) {
    yaw_pid_.Reset();  // 積もった積分を、復帰の瞬間に出さない
    return false;  // フィードバックが無い / 古い（電源断）間はトルクを出さない（1 Hz の状態読み出しが呼び起こす）
  }
  uint8_t data[8];
  const bool settling = state.fresh_rx < robot::YAW_SETTLE_FRAMES;
  if (settling || yaw_settling_ || !cmd.yaw_cmd_present) {
    // 起動時 / 復電時の最初の YAW_SETTLE_FRAMES 枚とその直後の 1 回、および目標が無い間は、ランプを現在角に置く
    // （次の指令は今の位置から始まる。最初のフレームの角度は当てにならない）
    yaw_ramp_ = state.info.position_;
    yaw_last_us_ = now_us;
    yaw_pid_.Reset();
  }
  yaw_settling_ = settling;
  if (settling || !cmd.yaw_cmd_present) {
    // 保留中と、PC から視点の目標が来るまでは、トルクを出さず、状態読み出しでフィードバックだけ続ける（PC に関節角を返す）
    rabcl::Can::PrepareLKMotorReadMotorState2(data);
    FillFrame(robot::JOINTS[robot::YAW].can_id, data, out);
    return true;
  }
  // 視点の目標（地面基準）− 胴体の向き = 首の関節角。途絶中は最後の目標を保持。
  // 目標へは YAW_RAMP_RATE で寄せる（差が大きくても全力で突進しない）
  const rabcl::Attitude desired = {cmd.yaw_cmd.position, 0.0f, 0.0f};
  const float goal = gimbal_.Solve(desired, cmd.body).yaw;
  const float dt = std::clamp(static_cast<float>(now_us - yaw_last_us_) / 1e6f, 0.0f, MAX_DT_S);
  yaw_last_us_ = now_us;
  const float step = robot::YAW_RAMP_RATE * dt;
  const float diff = std::clamp(rabcl::Utils::WrapPi(goal - yaw_ramp_), -step, step);
  yaw_ramp_ = rabcl::Utils::WrapPi(yaw_ramp_ + diff);
  const float target = yaw_ramp_;
  // 無限回転中は、首の目標が胴体の回転（+wz）と逆向きに動く。その速さを D 項の速度の目標にして、引き戻す力を出さない。
  // 速さは、なだらかにしたあとの車輪の指令から出す（vel_target。入りと終わりの傾きの間も、車輪と同じ形で動く）。
  // 普通の旋回では、胴体の向きの推定を据え置いていて首の目標は動かないので、入れない。車輪に電源が無い間は胴体が回らない。
  // 視点の指令が動く速さの分（yaw_ff_rate。効きが 0 なら 0）も足してある
  const float torque = yaw_pid_.Calc(
    target, vel_target, state.info.position_, state.info.velocity_, dt);
  rabcl::Can::PrepareLKMotorTorqueCmd(static_cast<int16_t>(torque), data);
  FillFrame(robot::JOINTS[robot::YAW].can_id, data, out);
  {
    Critical critical(lock_);
    joints_[robot::YAW].target = target;
    joints_[robot::YAW].effort = torque;
    joints_[robot::YAW].commanded = true;
  }
  return true;
}

bool Controller::BuildPitch(const CommandSnapshot & cmd, rabcl_esp32::CanFrame & out)
{
  JointState state;
  {
    Critical critical(lock_);
    state = joints_[robot::PITCH];
  }
  if (!state.enabled || state.rx == 0 || state.stale) {
    return false;  // イネーブル応答が来るまで / 途絶中（電源断）は MIT 指令を送らない
  }
  uint8_t data[8];
  if (!cmd.pitch_cmd_present) {
    // PC から視点の目標が来るまでトルクは出さない。ただし DM の CAN タイムアウト（通信途絶 D で赤点滅）に
    // 入らないよう、ゲイン 0 の MIT 指令を送り続ける（軸は自由。フィードバックも毎スロット返る）
    rabcl::Can::PrepareDMMotorMITCmd(
      0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
      rabcl::Can::DM3507_PMAX, rabcl::Can::DM3507_VMAX, rabcl::Can::DM3507_TMAX, data);
    FillFrame(robot::JOINTS[robot::PITCH].can_id, data, out);
    return true;
  }
  // 視点の目標（地面基準）− 胴体の向き = 首の関節角。可動角に収める
  const rabcl::Attitude desired = {0.0f, cmd.pitch_cmd.position, 0.0f};
  const float target =
    std::clamp(gimbal_.Solve(desired, cmd.body).pitch, robot::PITCH_MIN, robot::PITCH_MAX);
  const float tff = robot::PITCH_GRAVITY_FF * std::sin(state.info.position_);
  // 関節角 → モータ角（can_sched の変換の逆）。ゲインは向きに依らない
  const float motor_target = robot::PITCH_SIGN * (target - robot::PITCH_ZERO_OFFSET);
  rabcl::Can::PrepareDMMotorMITCmd(
    motor_target, 0.0f, cmd.pitch_kp, cmd.pitch_kd, robot::PITCH_SIGN * tff,
    rabcl::Can::DM3507_PMAX, rabcl::Can::DM3507_VMAX, rabcl::Can::DM3507_TMAX, data);
  FillFrame(robot::JOINTS[robot::PITCH].can_id, data, out);
  {
    Critical critical(lock_);
    joints_[robot::PITCH].target = target;
    joints_[robot::PITCH].effort = tff;
    joints_[robot::PITCH].commanded = true;
  }
  return true;
}

// --- 制御タスク（100 Hz） ---

void Controller::Tick(int64_t now_us)
{
  const float dt = last_tick_us_ == 0 ?
    0.0f : std::clamp(static_cast<float>(now_us - last_tick_us_) / 1e6f, 0.0f, MAX_DT_S);
  last_tick_us_ = now_us;

  // PC の指令を取り込む（Comm の mutex はここだけ）
  CommandSnapshot cmd;
  comm_.GetChassisVel(cmd.chassis_vel);
  cmd.body_pose_present = comm_.GetBodyPose(cmd.body_pose);
  cmd.yaw_cmd_present = comm_.GetJointCmd(robot::YAW, cmd.yaw_cmd);
  cmd.pitch_cmd_present = comm_.GetJointCmd(robot::PITCH, cmd.pitch_cmd);
  uint8_t mode = 0;
  cmd.infinite_rotation = comm_.GetMode(robot::CHASSIS, mode) && mode == 1;
  uint8_t fire = 0;
  cmd.fire = comm_.GetMode(robot::FIRE, fire) && fire == 1;
  uint8_t load = 0;
  cmd.load = comm_.GetMode(robot::LOAD, load) ? load : 0;
  uint8_t stabilize = 1;
  comm_.GetMode(robot::STABILIZE, stabilize);
  uint8_t yaw_ff_mode = robot::TUNE_DEFAULT;
  const bool yaw_ff_present = comm_.GetMode(robot::YAW_FF, yaw_ff_mode);
  uint8_t imu_lead_mode = robot::TUNE_DEFAULT;
  const bool imu_lead_present = comm_.GetMode(robot::IMU_LEAD, imu_lead_mode);

  // 途絶監視
  const int64_t rx_time_us = comm_.last_rx_time_us();
  if (rx_time_us != 0 && rx_time_us != fed_rx_time_us_) {
    watchdog_.Feed(static_cast<float>(rx_time_us) / 1e6f);
    fed_rx_time_us_ = rx_time_us;
  }
  cmd.lost = watchdog_.Expired(static_cast<float>(now_us) / 1e6f);
  if (cmd.lost) {
    cmd.infinite_rotation = false;
    cmd.fire = false;
    cmd.load = 0;
  }
  fire_pulse_us_ = cmd.fire ? robot::FIRE_PULSE_US : robot::FIRE_IDLE_US;
  load_mode_ = cmd.load;

  // 首の調整用の値。途絶中は robot.hpp の値に戻し、調整用のモードは「受けていない」に、覚えている kp / kd は 0 に戻す
  // （復帰したあと、調整用の値を送らない操作のノードで動かしても、前の値が残らない）
  if (cmd.lost) {
    comm_.ClearMode(robot::YAW_FF);
    comm_.ClearMode(robot::IMU_LEAD);
    comm_.ClearJointGains(robot::YAW);
    comm_.ClearJointGains(robot::PITCH);
  }
  const bool tune_yaw = !cmd.lost && cmd.yaw_cmd_present;
  const bool tune_pitch = !cmd.lost && cmd.pitch_cmd_present;
  cmd.yaw_kp = TuneGain(tune_yaw, cmd.yaw_cmd.kp, robot::YAW_KP, robot::YAW_KP_MAX);
  cmd.yaw_kd = TuneGain(tune_yaw, cmd.yaw_cmd.kd, robot::YAW_KD, robot::YAW_KD_MAX);
  cmd.pitch_kp = TuneGain(tune_pitch, cmd.pitch_cmd.kp, robot::PITCH_KP, robot::PITCH_KP_MAX);
  cmd.pitch_kd = TuneGain(tune_pitch, cmd.pitch_cmd.kd, robot::PITCH_KD, robot::PITCH_KD_MAX);
  const float yaw_ff = TuneMode(
    !cmd.lost && yaw_ff_present, yaw_ff_mode, robot::YAW_FF_MAX, 0.01f, robot::YAW_VEL_FF);
  const float imu_lead_s = 0.001f * TuneMode(
    !cmd.lost && imu_lead_present, imu_lead_mode, robot::IMU_LEAD_MAX_MS, 1.0f, robot::IMU_LEAD_MS);
  // 視点の Yaw の指令が動く速さ。指令が無い間と途絶中は、前の角度を忘れる（戻った最初の 1 回で跳ばない）
  if (tune_yaw) {
    cmd.yaw_ff_rate = yaw_ff * yaw_cmd_rate_.Update(cmd.yaw_cmd.position, dt);
  } else {
    yaw_cmd_rate_.Reset();
  }

  // フィードバックの鮮度: FEEDBACK_TIMEOUT_MS 止まった関節は「電源断」扱い。DM はイネーブルも落とす
  // （復電でフィードバックが戻ると 切 → 入 になり、脚は現在角から合わせ直す）
  bool any_dm_seen = false;
  bool all_dm_stale = true;
  bool wheels_powered = false;
  bool yaw_tracking;
  float body_wz;
  float yaw_angle;
  {
    Critical critical(lock_);
    for (uint8_t j = 0; j < robot::JOINT_COUNT; ++j) {
      JointState & js = joints_[j];
      if (js.rx == 0) {
        continue;
      }
      if (now_us - js.last_fb_us > static_cast<int64_t>(robot::FEEDBACK_TIMEOUT_MS) * 1000) {
        js.stale = true;
        if (robot::IsDm(robot::JOINTS[j].motor)) {
          js.enabled = false;
        }
      }
      if (robot::IsDm(robot::JOINTS[j].motor)) {
        any_dm_seen = true;
        all_dm_stale = all_dm_stale && js.stale;
      }
      if (robot::IsWheel(static_cast<robot::Joint>(j)) && !js.stale) {
        wheels_powered = true;
      }
    }
    // 無限回転のモードと車輪の電源を伝える（電源が無い間は、なだらかにした値を 0 に戻す）
    wheel_ramp_.SetMode(cmd.infinite_rotation, wheels_powered);
    yaw_tracking = wheel_ramp_.yaw_tracking();
    body_wz = wheel_ramp_.wz();
    yaw_angle = joints_[robot::YAW].info.position_;
  }
  const bool motor_power_lost = any_dm_seen && all_dm_stale;
  cmd.wheels_powered = wheels_powered;

  // 胴体の向き: IMU が有効で安定化ありなら IMU − 首関節角、そうでなければ旋回速度の積分（yaw_ff 相当）。
  // yaw は無限回転中と、切ったあとで車輪の旋回が収まるまでの間だけ追う（視点を世界に保つ）。
  // 普通の旋回（L2 / R2）では据え置き = 首は胴体と一緒に回る。
  // 車輪に電源が無い（回っていない）間は積分しない
  const ImuState imu = imu_.Get();
  // IMU の値が遅れて届く分を、IMU の角速度で先へ進める（進める時間が 0 なら、そのまま）
  const rabcl::Attitude imu_attitude = rabcl::BodyAttitude::Lead(imu.attitude, imu.gyro, imu_lead_s);
  attitude_.SetYawTracking(yaw_tracking);
  const bool use_imu = imu.valid && stabilize != 0;
  if (use_imu && !imu_used_) {
    // IMU が使えるようになった / 再初期化された / 安定化を入れた: IMU の yaw 基準（モード投入時 = 0）を
    // 今の推定に合わせて繋ぐ。これで切り替えや再初期化で砲塔が跳ばない
    attitude_.AnchorImu(imu_attitude, rabcl::NeckAngles{imu.neck_yaw, imu.neck_pitch, 0.0f});
    last_imu_time_us_ = 0;
  }
  imu_used_ = use_imu;
  if (use_imu) {
    if (imu.time_us != last_imu_time_us_) {
      // 計測時刻の首角（ImuTask が入れる）。IMU は Yaw と Pitch の先（砲身側）なので両方引いて胴体の向きにする
      attitude_.UpdateFromImu(imu_attitude, rabcl::NeckAngles{imu.neck_yaw, imu.neck_pitch, 0.0f});
      last_imu_time_us_ = imu.time_us;
    }
  } else if (cmd.wheels_powered) {
    attitude_.UpdateFromChassisRate(body_wz, dt);
  }
  cmd.body = attitude_.Get();

  // エラーフラグ
  uint32_t flags = 0;
  {
    Critical critical(lock_);
    for (size_t i = 0; i < 4; ++i) {
      if (joints_[robot::LEG_FR + i].tripped) {
        flags |= 1u << (robot::ERROR_LEG_TRIP_BIT + i);
      }
    }
    snapshot_ = cmd;
  }
  if (!imu.valid) {
    flags |= 1u << robot::ERROR_IMU_INVALID_BIT;
  }
  if (cmd.lost) {
    flags |= 1u << robot::ERROR_CMD_LOST_BIT;
  }
  if (motor_power_lost) {
    flags |= 1u << robot::ERROR_MOTOR_POWER_BIT;
  }
  lost_ = cmd.lost;
  motor_power_lost_ = motor_power_lost;
  error_flags_ = flags;
  comm_.SetErrorFlags(flags);

  // 前回の Tick 以降にモータへ送った指令を集めて PC に返す（MOTOR_COMMAND）。
  // 位置制御（脚・首 Yaw）は position、速度制御（車輪）は velocity、effort はフィードフォワード
  proto::MotorCommand motor_cmds[robot::JOINT_COUNT];
  uint8_t n_motor_cmds = 0;
  {
    Critical critical(lock_);
    for (uint8_t j = 0; j < robot::JOINT_COUNT; ++j) {
      JointState & js = joints_[j];
      if (!js.commanded) {
        continue;
      }
      js.commanded = false;
      proto::MotorCommand & mc = motor_cmds[n_motor_cmds++];
      mc.id = j;
      mc.position = robot::IsWheel(static_cast<robot::Joint>(j)) ? 0.0f : js.target;
      mc.velocity = robot::IsWheel(static_cast<robot::Joint>(j)) ? js.target : 0.0f;
      mc.effort = js.effort;
    }
  }
  if (n_motor_cmds > 0) {
    comm_.SetMotorCommands(motor_cmds, n_motor_cmds);  // Comm の mutex はタスク文脈（Tick）から。0 件なら未送信の組を消さない
  }
}
