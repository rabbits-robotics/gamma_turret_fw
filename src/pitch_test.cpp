// 首の Pitch（DM3507）の反応と摩擦の試験モード（pio run -e pitch_test）。USB コンソールから 1 行コマンドで、
// 小さなトルクを一瞬かけて動き出すまでの時間を 1 ms ごとの CSV で出す（s）か、ゆっくり三角波で往復させて
// 角度とトルクを 10 ms ごとの CSV で出す（g）。
// 制御本体（Controller、PC との通信、Yaw、車輪、脚、IMU）は起動しない。使うのは CAN1 と Pitch の DM3507 だけ。
// 角度は関節角（水平が 0、見下ろす向きが正）。
// 設計書: docs/superpowers/specs/2027-01-01-pitch-response-test-design.md
#ifdef GAMMA_PITCH_TEST

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

#include <driver/usb_serial_jtag.h>
#include <driver/usb_serial_jtag_vfs.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <rabcl/interface/can.hpp>
#include <rabcl/utils/type.hpp>
#include <rabcl_esp32/can_bus.hpp>

#include "board.hpp"
#include "robot.hpp"

namespace
{

using rabcl_esp32::CanBus;
using rabcl_esp32::CanBusConfig;
using rabcl_esp32::CanFrame;

constexpr const char * TAG = "pitch_test";
constexpr uint32_t SLOT_US = 1000;            // 指令の周期（1000 Hz。通常の fw と同じ）
constexpr uint32_t STEP_MS = 10;              // 目標角の更新と、往復の CSV の周期
constexpr uint32_t ENABLE_TIMEOUT_MS = 1000;  // イネーブルの応答を待つ時間
constexpr uint32_t DISABLE_HOLD_MS = 200;     // ディセーブルを送り続ける時間
constexpr float MAX_DT_S = 0.05f;             // 出力が詰まって周期が延びても、目標角を一度に大きく進めない
// 目標角の範囲 [rad]。ストッパーは −0.26（見上げ）と +0.52（見下ろし）
constexpr float TARGET_MIN = -0.20f;
constexpr float TARGET_MAX = 0.45f;
// 測っている間に、関節角がこの外へ出たら止める
constexpr float GUARD_MIN = -0.24f;
constexpr float GUARD_MAX = 0.50f;
constexpr float TORQUE_LIMIT = 1.5f;    // [Nm]
constexpr float VELOCITY_LIMIT = 8.0f;  // [rad/s]
constexpr float TEMP_LIMIT = 80.0f;     // [℃] ロータ温度
constexpr uint32_t FEEDBACK_LOST_MS = 50;
constexpr float KP_MAX = robot::PITCH_KP_MAX;
constexpr float KD_MAX = robot::PITCH_KD_MAX;
constexpr float APPROACH_SPEED = 0.2f;  // [rad/s] 測り始める角度へ寄せる速さと、始めの角度へ戻す速さ
// 反応（コマンド s）
constexpr float PULSE_ANGLE = 0.10f;       // [rad] 測る角度（可動角の中ほど）
constexpr float PULSE_TORQUE_MAX = 0.6f;   // [Nm]
constexpr int PULSE_MS_MIN = 5;
constexpr int PULSE_MS_MAX = 50;
constexpr int COUNT_DEFAULT = 10;
constexpr int COUNT_MAX = 20;
constexpr int PRE_TICKS = 20;              // [ms] トルクを入れる前に記録する時間
constexpr int POST_TICKS = 150;            // [ms] トルクを入れてから記録する時間
constexpr uint32_t PULSE_INTERVAL_MS = 1000;
constexpr float MOVE_THRESHOLD = 0.002f;   // [rad] これだけ動いたら、動き出したとみなす（読みの刻みの約 5 つ分）
constexpr size_t SAMPLE_MAX = 256;
// 往復（コマンド g）
constexpr float PERIOD_MIN_S = 2.0f;
constexpr int CYCLES_DEFAULT = 3;
constexpr int CYCLES_MAX = 20;
constexpr uint8_t DM_ERR_ENABLED = 1;
constexpr uint8_t DM_ERR_FAULT_MIN = 8;  // 8〜E はモータ側の異常

// 送るもの
enum class Send : uint8_t
{
  NONE,     // 何も送らない
  ENABLE,   // イネーブル
  MIT,      // MIT 指令
  DISABLE,  // ディセーブル
};

// 止めた理由
enum class Trip : uint8_t
{
  NONE,
  ANGLE,
  TORQUE,
  VELOCITY,
  TEMPERATURE,
  MOTOR_FAULT,
  NOT_ENABLED,
  FEEDBACK_LOST,
};

struct Motor
{
  Send send = Send::NONE;
  float target = 0.0f;  // [rad] 関節角
  float kp = 0.0f;
  float kd = 0.0f;
  bool watch = false;        // 保護を見る（イネーブルを確かめてから）
  bool watch_angle = false;  // 角度の範囲も見る（寄せ終わってから、戻し始めるまで）
  Trip trip = Trip::NONE;
  rabcl::MotorInfo info = {};  // 関節角に直した値
  uint8_t err = 0;
  int64_t last_fb_us = 0;
  uint32_t rx = 0;
};

// フィードバック 1 つ分
struct Sample
{
  int64_t t_us;
  float torque_cmd;
  float position;
  float velocity;
  float torque;
};

// 反応の記録。送信のコールバックが tick を進め、受信のタスクが標本を足す
struct Capture
{
  bool active = false;
  int tick = 0;           // 送った回数（1 回 1 ms）
  int pulse_ticks = 0;
  float torque = 0.0f;    // 足すトルク [Nm]
  float torque_now = 0.0f;
  int64_t start_us = 0;   // トルクを足した最初のフレームを送った時刻。0 = まだ
  size_t count = 0;
};

// 送信（esp_timer）、受信（タスク）、コンソール（main タスク）の 3 か所から触る
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Motor motor;
Capture capture;
std::array<Sample, SAMPLE_MAX> samples;  // capture.active が false の間だけ、main タスクが読む
CanBus * can = nullptr;

// コンソールで変える設定
float kp_setting = robot::PITCH_KP;
float kd_setting = robot::PITCH_KD;

class Critical
{
public:
  Critical() {taskENTER_CRITICAL(&lock);}
  ~Critical() {taskEXIT_CRITICAL(&lock);}
  Critical(const Critical &) = delete;
  Critical & operator=(const Critical &) = delete;
};

int64_t NowUs()
{
  return esp_timer_get_time();
}

Motor Snapshot()
{
  Critical critical;
  return motor;
}

// USB コンソールにキー入力が来ていれば true（ブロックしない）。改行は無視する
bool PollKey()
{
  uint8_t b;
  while (usb_serial_jtag_read_bytes(&b, 1, 0) > 0) {
    if (b != '\r' && b != '\n') {
      return true;
    }
  }
  return false;
}

// 測定中に押されたキーの残りを、次のコマンドに混ぜない
void DropKeys()
{
  while (PollKey()) {
  }
}

const char * TripText(Trip trip)
{
  switch (trip) {
    case Trip::NONE: return "none";
    case Trip::ANGLE: return "angle out of range";
    case Trip::TORQUE: return "torque over limit";
    case Trip::VELOCITY: return "speed over limit";
    case Trip::TEMPERATURE: return "rotor temperature over limit";
    case Trip::MOTOR_FAULT: return "motor fault code";
    case Trip::NOT_ENABLED: return "no longer enabled";
    case Trip::FEEDBACK_LOST: return "feedback lost";
  }
  return "unknown";
}

// --- CAN ---

// 止める。以後は、main タスクが片付けるまでディセーブルを送り続ける。lock を取ってから呼ぶ
void TripLocked(Trip trip)
{
  motor.trip = trip;
  motor.watch = false;
  motor.watch_angle = false;
  motor.send = Send::DISABLE;
  capture.active = false;
}

// 1 ms ごとに 1 フレーム送る
void OnSlot(void *)
{
  const int64_t now_us = NowUs();
  Motor m;
  float tff = 0.0f;
  {
    Critical critical;
    if (motor.watch && now_us - motor.last_fb_us > static_cast<int64_t>(FEEDBACK_LOST_MS) * 1000) {
      TripLocked(Trip::FEEDBACK_LOST);
    }
    if (capture.active) {
      if (capture.tick >= PRE_TICKS + POST_TICKS) {
        capture.active = false;
      } else {
        const int since = capture.tick - PRE_TICKS;
        if (since == 0) {
          capture.start_us = now_us;
        }
        tff = since >= 0 && since < capture.pulse_ticks ? capture.torque : 0.0f;
        ++capture.tick;
      }
    }
    capture.torque_now = tff;
    m = motor;
  }
  CanFrame frame;
  frame.id = board::PITCH_CAN_ID;
  frame.dlc = 8;
  switch (m.send) {
    case Send::NONE:
      return;
    case Send::ENABLE:
      rabcl::Can::PrepareDMMotorEnable(frame.data);
      break;
    case Send::MIT:
      // 関節角 → モータ角
      rabcl::Can::PrepareDMMotorMITCmd(
        robot::PITCH_SIGN * (m.target - robot::PITCH_ZERO_OFFSET), 0.0f, m.kp, m.kd,
        robot::PITCH_SIGN * tff,
        rabcl::Can::DM3507_PMAX, rabcl::Can::DM3507_VMAX, rabcl::Can::DM3507_TMAX, frame.data);
      break;
    case Send::DISABLE:
      rabcl::Can::PrepareDMMotorDisable(frame.data);
      break;
  }
  can->Send(frame, 0);
}

Trip CheckLimits(const rabcl::MotorInfo & info, uint8_t err, bool watch_angle)
{
  if (err >= DM_ERR_FAULT_MIN) {
    return Trip::MOTOR_FAULT;
  }
  if (err != DM_ERR_ENABLED) {
    return Trip::NOT_ENABLED;
  }
  if (std::fabs(info.torque_) > TORQUE_LIMIT) {
    return Trip::TORQUE;
  }
  if (std::fabs(info.velocity_) > VELOCITY_LIMIT) {
    return Trip::VELOCITY;
  }
  if (info.temperature_ > TEMP_LIMIT) {
    return Trip::TEMPERATURE;
  }
  if (watch_angle && (info.position_ < GUARD_MIN || info.position_ > GUARD_MAX)) {
    return Trip::ANGLE;
  }
  return Trip::NONE;
}

void RxTask(void *)
{
  CanFrame frame;
  while (true) {
    if (!can->Receive(frame, portMAX_DELAY)) {
      continue;
    }
    const int64_t now_us = NowUs();  // 送信の時刻と同じ時計で測る
    if (frame.id != board::PITCH_MST_ID) {
      continue;
    }
    rabcl::MotorInfo info = {};
    rabcl::Can::ParseDMMotorFeedback(
      frame.data, info, rabcl::Can::DM3507_PMAX, rabcl::Can::DM3507_VMAX,
      rabcl::Can::DM3507_TMAX, 1.0f);
    info.position_ = robot::PITCH_SIGN * info.position_ + robot::PITCH_ZERO_OFFSET;
    info.velocity_ *= robot::PITCH_SIGN;
    info.torque_ *= robot::PITCH_SIGN;
    const uint8_t err = rabcl::Can::DMFeedbackError(frame.data);
    Critical critical;
    motor.info = info;
    motor.err = err;
    motor.last_fb_us = now_us;
    motor.rx = motor.rx + 1;
    if (motor.watch) {
      const Trip trip = CheckLimits(info, err, motor.watch_angle);
      if (trip != Trip::NONE) {
        TripLocked(trip);
      }
    }
    if (capture.active && capture.tick > 0 && capture.count < SAMPLE_MAX) {
      samples[capture.count] =
        Sample{now_us, capture.torque_now, info.position_, info.velocity_, info.torque_};
      ++capture.count;
    }
  }
}

// --- イネーブル / ディセーブル ---

// ディセーブルを送り続けてから、何も送らない状態にする。どの終わり方でも最後に呼ぶ
void Disable()
{
  {
    Critical critical;
    capture.active = false;
    motor.watch = false;
    motor.watch_angle = false;
    motor.send = Send::DISABLE;
  }
  vTaskDelay(pdMS_TO_TICKS(DISABLE_HOLD_MS));
  Critical critical;
  motor.send = Send::NONE;
}

// イネーブルし、いまの角度を目標にして保つ状態にする（跳ねない）。応答が無ければ表示して、ディセーブルして false
bool Enable()
{
  {
    Critical critical;
    motor.send = Send::ENABLE;
    motor.rx = 0;
    motor.err = 0;
    motor.trip = Trip::NONE;
  }
  const int64_t deadline = NowUs() + static_cast<int64_t>(ENABLE_TIMEOUT_MS) * 1000;
  while (NowUs() < deadline) {
    vTaskDelay(1);
    Critical critical;
    if (motor.rx > 0 && motor.err == DM_ERR_ENABLED) {
      motor.target = motor.info.position_;
      motor.kp = kp_setting;
      motor.kd = kd_setting;
      motor.send = Send::MIT;
      motor.watch = true;
      return true;
    }
  }
  const Motor m = Snapshot();
  printf("pitch: %s (err=0x%X)\n", m.rx == 0 ? "NO RESPONSE" : "not enabled", m.err);
  Disable();
  return false;
}

// cur を goal へ step だけ近づける
float MoveToward(float cur, float goal, float step)
{
  if (goal > cur + step) {
    return cur + step;
  }
  if (goal < cur - step) {
    return cur - step;
  }
  return goal;
}

// 保護が働いていたら、表示して true
bool Tripped()
{
  const Motor m = Snapshot();
  if (m.trip == Trip::NONE) {
    return false;
  }
  printf("ABORT: %s (pos %.3f rad, vel %.2f rad/s, torque %.2f Nm, rotor %.0f C, err 0x%X)\n",
    TripText(m.trip), static_cast<double>(m.info.position_), static_cast<double>(m.info.velocity_),
    static_cast<double>(m.info.torque_), static_cast<double>(m.info.temperature_), m.err);
  return true;
}

// 目標角を goal までゆっくり動かす。止める条件に掛かったか、キーが押されたら false
bool MoveTo(float goal)
{
  TickType_t last_wake = xTaskGetTickCount();
  const float step = APPROACH_SPEED * static_cast<float>(STEP_MS) / 1000.0f;
  float target = Snapshot().target;
  while (target != goal) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STEP_MS));
    if (Tripped()) {
      return false;
    }
    if (PollKey()) {
      printf("stopped by key\n");
      return false;
    }
    target = MoveToward(target, goal, step);
    Critical critical;
    motor.target = target;
  }
  return true;
}

void WatchAngle(bool on)
{
  Critical critical;
  motor.watch_angle = on && motor.watch;
}

// --- 反応 ---

// 1 回の結果。負は、見つからなかった
struct Response
{
  float torque_ms = -1.0f;  // 送ってから、トルクの読みが指令の半分に届くまで
  float move_ms = -1.0f;    // 送ってから、MOVE_THRESHOLD だけ動くまで
};

// 始める前の平均からの変化で見る
Response Analyze(size_t count, int64_t start_us, float torque)
{
  Response r;
  float position = 0.0f;
  float torque_base = 0.0f;
  size_t base_count = 0;
  for (size_t i = 0; i < count && samples[i].t_us < start_us; ++i) {
    position += samples[i].position;
    torque_base += samples[i].torque;
    ++base_count;
  }
  if (base_count == 0) {
    return r;
  }
  position /= static_cast<float>(base_count);
  torque_base /= static_cast<float>(base_count);
  const float sign = torque < 0.0f ? -1.0f : 1.0f;
  for (size_t i = base_count; i < count; ++i) {
    const float ms = static_cast<float>(samples[i].t_us - start_us) / 1000.0f;
    if (r.torque_ms < 0.0f && sign * (samples[i].torque - torque_base) >= 0.5f * std::fabs(torque)) {
      r.torque_ms = ms;
    }
    if (r.move_ms < 0.0f && sign * (samples[i].position - position) >= MOVE_THRESHOLD) {
      r.move_ms = ms;
    }
  }
  return r;
}

// 見つかったものだけの中央値。1 つも無ければ −1
float Median(std::array<float, COUNT_MAX> values, int count)
{
  int found = 0;
  for (int i = 0; i < count; ++i) {
    if (values[i] >= 0.0f) {
      values[found++] = values[i];
    }
  }
  if (found == 0) {
    return -1.0f;
  }
  std::sort(values.begin(), values.begin() + found);
  const int mid = found / 2;
  return found % 2 == 1 ? values[mid] : 0.5f * (values[mid - 1] + values[mid]);
}

// トルクを 1 回入れて記録し、CSV と結果を出す。止める条件に掛かったら false
bool Pulse(int index, float torque, int pulse_ms, Response & response)
{
  {
    Critical critical;
    capture = Capture{};
    capture.pulse_ticks = pulse_ms;
    capture.torque = torque;
    capture.active = true;
  }
  vTaskDelay(pdMS_TO_TICKS(PRE_TICKS + POST_TICKS + 20));
  Capture done;
  {
    Critical critical;
    capture.active = false;
    done = capture;
  }
  if (Tripped()) {
    return false;
  }
  for (size_t i = 0; i < done.count; ++i) {
    const Sample & s = samples[i];
    printf("S,%d,%lld,%.2f,%.4f,%.3f,%.4f\n", index, static_cast<long long>(s.t_us - done.start_us),
      static_cast<double>(s.torque_cmd), static_cast<double>(s.position),
      static_cast<double>(s.velocity), static_cast<double>(s.torque));
  }
  response = Analyze(done.count, done.start_us, torque);
  printf("pulse %d: %+.2f Nm, torque delay %.2f ms, move delay %.2f ms, samples %u\n", index,
    static_cast<double>(torque), static_cast<double>(response.torque_ms),
    static_cast<double>(response.move_ms), static_cast<unsigned>(done.count));
  return true;
}

// 保ったまま、向きを交互に変えてトルクを入れる。最後まで行けば true
bool RunPulses(float torque, int pulse_ms, int count)
{
  std::array<std::array<float, COUNT_MAX>, 2> torque_ms;
  std::array<std::array<float, COUNT_MAX>, 2> move_ms;
  for (int i = 0; i < 2 * count; ++i) {
    vTaskDelay(pdMS_TO_TICKS(PULSE_INTERVAL_MS));
    if (Tripped()) {
      return false;
    }
    if (PollKey()) {
      printf("stopped by key, returning\n");
      return true;
    }
    const int side = i % 2;
    Response response;
    if (!Pulse(i, side == 0 ? torque : -torque, pulse_ms, response)) {
      return false;
    }
    torque_ms[side][i / 2] = response.torque_ms;
    move_ms[side][i / 2] = response.move_ms;
  }
  for (int side = 0; side < 2; ++side) {
    printf("median %+.2f Nm x %d ms (n = %d): torque delay %.2f ms, move delay %.2f ms\n",
      static_cast<double>(side == 0 ? torque : -torque), pulse_ms, count,
      static_cast<double>(Median(torque_ms[side], count)),
      static_cast<double>(Median(move_ms[side], count)));
  }
  return true;
}

void CmdPulse(float torque, int pulse_ms, int count)
{
  torque = std::fabs(torque);
  if (!(torque > 0.0f && torque <= PULSE_TORQUE_MAX) || pulse_ms < PULSE_MS_MIN ||
    pulse_ms > PULSE_MS_MAX || count < 1 || count > COUNT_MAX)
  {
    printf("usage: s <torque> <ms> [count]  (0 < torque <= %.1f Nm, ms %d..%d, count 1..%d)\n",
      static_cast<double>(PULSE_TORQUE_MAX), PULSE_MS_MIN, PULSE_MS_MAX, COUNT_MAX);
    return;
  }
  if (!Enable()) {
    return;
  }
  const float start = Snapshot().target;
  printf("pulse: +-%.2f Nm x %d ms, %d each way, at %.2f rad, kp %.2f kd %.2f\n",
    static_cast<double>(torque), pulse_ms, count, static_cast<double>(PULSE_ANGLE),
    static_cast<double>(kp_setting), static_cast<double>(kd_setting));
  if (MoveTo(PULSE_ANGLE)) {
    WatchAngle(true);
    const bool completed = RunPulses(torque, pulse_ms, count);
    WatchAngle(false);
    if (completed) {
      MoveTo(start);
    }
  }
  Disable();
  DropKeys();
  printf("done\n");
}

// --- 摩擦 ---

// イネーブル → いまの角度から lo へ寄せる → lo と hi の間を三角波で往復 → 始めの角度へ戻す → ディセーブル
void CmdSweep(float lo, float hi, float period_s, int cycles)
{
  lo = std::clamp(lo, TARGET_MIN, TARGET_MAX);
  hi = std::clamp(hi, TARGET_MIN, TARGET_MAX);
  if (!(lo < hi) || !(period_s >= PERIOD_MIN_S) || cycles < 1 || cycles > CYCLES_MAX) {
    printf("usage: g <lo> <hi> <period_s> [cycles]  (%.2f <= lo < hi <= %.2f rad, period_s >= %.0f, "
      "cycles 1..%d)\n", static_cast<double>(TARGET_MIN), static_cast<double>(TARGET_MAX),
      static_cast<double>(PERIOD_MIN_S), CYCLES_MAX);
    return;
  }
  if (!Enable()) {
    return;
  }
  const float start = Snapshot().target;
  const float speed = 2.0f * (hi - lo) / period_s;  // [rad/s]
  printf("sweep: lo %.3f hi %.3f rad, period %.1f s (%.3f rad/s), cycles %d, kp %.2f kd %.2f\n",
    static_cast<double>(lo), static_cast<double>(hi), static_cast<double>(period_s),
    static_cast<double>(speed), cycles, static_cast<double>(kp_setting),
    static_cast<double>(kd_setting));

  enum Phase {APPROACH = 0, SWEEP = 1, RETURN = 2, DONE = 3};
  Phase phase = APPROACH;
  float target = start;
  int direction = 1;
  int halves = 0;  // 片道を終えた回数。2 × cycles で往復が終わる
  const int64_t t0 = NowUs();
  int64_t last_us = t0;
  TickType_t last_wake = xTaskGetTickCount();
  while (phase != DONE) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STEP_MS));
    const int64_t now_us = NowUs();
    const float dt = std::clamp(static_cast<float>(now_us - last_us) / 1e6f, 0.0f, MAX_DT_S);
    last_us = now_us;
    if (Tripped()) {
      break;
    }
    if (PollKey()) {
      if (phase == RETURN) {
        printf("ABORT: key pressed while returning\n");
        break;
      }
      printf("stopped by key, returning (press again to disable now)\n");
      phase = RETURN;
      WatchAngle(false);
    }
    switch (phase) {
      case APPROACH:
        target = MoveToward(target, lo, APPROACH_SPEED * dt);
        if (target == lo) {
          phase = SWEEP;
          WatchAngle(true);
        }
        break;
      case SWEEP:
        target = MoveToward(target, direction > 0 ? hi : lo, speed * dt);
        if (target == (direction > 0 ? hi : lo)) {
          direction = -direction;
          ++halves;
        }
        if (halves >= 2 * cycles) {
          phase = RETURN;
          WatchAngle(false);
        }
        break;
      case RETURN:
        target = MoveToward(target, start, APPROACH_SPEED * dt);
        if (target == start) {
          phase = DONE;
        }
        break;
      case DONE:
        break;
    }
    Motor m;
    {
      Critical critical;
      motor.target = target;
      m = motor;
    }
    printf("D,%lu,%d,%.4f,%.4f,%.3f,%.4f\n", static_cast<unsigned long>((now_us - t0) / 1000),
      static_cast<int>(phase), static_cast<double>(target), static_cast<double>(m.info.position_),
      static_cast<double>(m.info.velocity_), static_cast<double>(m.info.torque_));
  }
  Disable();
  DropKeys();
  printf("%s: %.1f s\n", phase == DONE ? "done" : "aborted", static_cast<double>(NowUs() - t0) / 1e6);
}

// --- コマンド ---

void PrintHelp()
{
  printf(
    "commands:\n"
    "  s <torque> <ms> [count]           hold at %.2f rad and add a torque pulse, count times each way\n"
    "                                    (default %d). any key: stop and return\n"
    "  g <lo> <hi> <period_s> [cycles]   sweep lo..hi [rad] as a triangle wave. period_s = one round trip.\n"
    "                                    cycles default %d. any key: stop and return. again: disable now\n"
    "  k <kp> <kd>                       MIT gains\n"
    "  p                                 print status once (the motor is enabled for a moment)\n"
    "  h                                 this help\n"
    "now: kp %.2f  kd %.2f\n"
    "csv: S,index,t_us,torque_cmd,pos,vel,torque  (t = 0: first frame with the pulse was sent)\n"
    "     D,t_ms,phase(0 approach 1 sweep 2 return),target,pos,vel,torque\n",
    static_cast<double>(PULSE_ANGLE), COUNT_DEFAULT, CYCLES_DEFAULT,
    static_cast<double>(kp_setting), static_cast<double>(kd_setting));
}

void CmdPrint()
{
  if (!Enable()) {
    return;
  }
  vTaskDelay(pdMS_TO_TICKS(100));
  const Motor m = Snapshot();
  printf("pitch: pos=%.4f vel=%.3f tor=%.4f Nm t_rotor=%.0f err=0x%X rx=%lu\n",
    static_cast<double>(m.info.position_), static_cast<double>(m.info.velocity_),
    static_cast<double>(m.info.torque_), static_cast<double>(m.info.temperature_), m.err,
    static_cast<unsigned long>(m.rx));
  Disable();
}

void Dispatch(const char * line)
{
  char cmd = 0;
  float a = 0.0f;
  float b = 0.0f;
  float c = 0.0f;
  int cycles = CYCLES_DEFAULT;
  const int n = sscanf(line, " %c %f %f %f %d", &cmd, &a, &b, &c, &cycles);
  if (n < 1) {
    return;
  }
  switch (cmd) {
    case 's':
      // 足りない数は 0 のまま渡し、CmdPulse が使い方を出す
      CmdPulse(a, static_cast<int>(b), n >= 4 ? static_cast<int>(c) : COUNT_DEFAULT);
      break;
    case 'g':
      CmdSweep(a, b, c, cycles);
      break;
    case 'k':
      if (n < 3) {
        printf("usage: k <kp> <kd>\n");
        break;
      }
      kp_setting = std::clamp(a, 0.0f, KP_MAX);
      kd_setting = std::clamp(b, 0.0f, KD_MAX);
      printf("kp %.2f  kd %.2f\n", static_cast<double>(kp_setting), static_cast<double>(kd_setting));
      break;
    case 'p': CmdPrint(); break;
    case 'h': PrintHelp(); break;
    default: printf("unknown command '%c' (h for help)\n", cmd); break;
  }
}

}  // namespace

extern "C" void app_main(void)
{
  usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  usb_cfg.tx_buffer_size = 4096;
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));
  usb_serial_jtag_vfs_use_driver();
  setvbuf(stdin, nullptr, _IONBF, 0);

  CanBusConfig can_cfg;
  can_cfg.tx = board::CAN1_TX_PIN;
  can_cfg.rx = board::CAN1_RX_PIN;
  can_cfg.bitrate = board::CAN_BITRATE;
  can_cfg.rx_queue_depth = 64;
  static CanBus can1(can_cfg);
  can = &can1;
  ESP_ERROR_CHECK(can1.Start());
  if (xTaskCreate(RxTask, "pitch_rx", 4096, nullptr, 6, nullptr) != pdPASS) {
    ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
  }
  esp_timer_create_args_t timer_args = {};
  timer_args.callback = OnSlot;
  timer_args.name = "pitch_tx";
  esp_timer_handle_t timer = nullptr;
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, SLOT_US));

  ESP_LOGI(TAG, "pitch test mode: CAN1 tx=G%d rx=G%d, pitch only (DM3507)",
    static_cast<int>(board::CAN1_TX_PIN), static_cast<int>(board::CAN1_RX_PIN));
  PrintHelp();

  char line[64];
  while (true) {
    printf("> ");
    fflush(stdout);
    if (fgets(line, sizeof(line), stdin) == nullptr) {
      vTaskDelay(pdMS_TO_TICKS(10));
      continue;
    }
    Dispatch(line);
  }
}

#endif  // GAMMA_PITCH_TEST
