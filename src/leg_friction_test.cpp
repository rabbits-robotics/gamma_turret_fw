// 脚の摩擦の試験モード（pio run -e leg_friction_test）。USB コンソールから 1 行コマンドで、空中の脚をゆっくり
// 三角波で上下させ、4 脚の角度とトルクを 100 Hz の CSV で出す。同じ角度での上りと下りのトルクの差の半分が摩擦。
// 制御本体（Controller、PC との通信、車輪、首、IMU）は起動しない。使うのは CAN2 と脚の DM4310 だけ。
// 設計書: docs/superpowers/specs/2026-12-06-leg-friction-test-design.md
#ifdef GAMMA_LEG_FRICTION_TEST

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <driver/usb_serial_jtag.h>
#include <driver/usb_serial_jtag_vfs.h>
#include <esp_log.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include <rabcl/controller/leg_linkage.hpp>
#include <rabcl/interface/can.hpp>
#include <rabcl/utils/type.hpp>
#include <rabcl_esp32/can_bus.hpp>
#include <rabcl_esp32/debug_led.hpp>

#include "board.hpp"
#include "robot.hpp"

namespace
{

using rabcl_esp32::CanBus;
using rabcl_esp32::CanBusConfig;
using rabcl_esp32::CanFrame;

constexpr const char * TAG = "leg_friction";
constexpr size_t LEG_COUNT = 4;
constexpr const char * LEG_NAMES[LEG_COUNT] = {"FR", "FL", "BR", "BL"};
constexpr uint32_t SLOT_US = 1000;           // 1 ms ごとに 1 脚へ送る（各 250 Hz。通常の fw と同じ周期）
constexpr uint32_t STEP_MS = 10;             // 目標角の更新と CSV の周期
constexpr uint32_t ENABLE_TIMEOUT_MS = 1000;  // イネーブルの応答を待つ時間
constexpr uint32_t DISABLE_HOLD_MS = 200;    // ディセーブルを送り続ける時間
constexpr float MAX_DT_S = 0.05f;            // 出力が詰まって周期が延びても、目標角を一度に大きく進めない
constexpr float ANGLE_MIN = 0.05f;           // [rad] 目標角の範囲（メカストは 0 と 1.571）
constexpr float ANGLE_MAX = 1.50f;
constexpr float PERIOD_MIN_S = 2.0f;
constexpr int CYCLES_DEFAULT = 3;
constexpr int CYCLES_MAX = 20;
constexpr float KP_MAX = 20.0f;
constexpr float KD_MAX = 2.0f;
constexpr float LOAD_MAX_N = 40.0f;
// 手で確かめるモード（コマンド c）
constexpr float FEEL_KD = 0.02f;             // [Nm·s/rad] 速く動かしたときに、脚が勝手に動き続けないための小さな減衰
constexpr float FEEL_FC_MAX = 0.30f;         // [Nm] 摩擦の補償の上限
constexpr float FEEL_GRAV_MIN = -0.6f;       // [Nm] 脚の重さを支えるトルクの範囲（負 = 持ち上げる向き）
constexpr float FEEL_GRAV_DEFAULT = -0.28f;  // [Nm] 空中の測定の「和の半分」の平均
constexpr float FEEL_DEAD_DEFAULT = 0.05f;   // [rad/s] 速度の不感帯。止まっているときの読みは −0.007 で動かない
constexpr float FEEL_FULL_DEFAULT = 0.25f;   // [rad/s] 補償が最大になる速度
constexpr float FEEL_TFF_LIMIT = 0.8f;       // [Nm] フィードフォワードの合計の上限
constexpr float FEEL_VEL_LIMIT = 8.0f;       // [rad/s] これを超えたら、すぐにディセーブルする
constexpr float FEEL_GRAV_RAMP_S = 0.5f;     // [s] 重さの分を入れるのにかける時間
constexpr float VEL_FILTER_ALPHA = 4.0f / 24.0f;  // 速度のならし。脚ごとの周期 4 ms、時定数 20 ms
constexpr uint8_t DM_ERR_ENABLED = 1;
constexpr uint8_t DM_ERR_FAULT_MIN = 8;  // 8〜E はモータ側の異常

// 脚へ送るもの
enum class Send : uint8_t
{
  NONE,     // 何も送らない
  ENABLE,   // イネーブル
  MIT,      // MIT 指令（kp = kd = tff = 0 なら力を出さない）
  DISABLE,  // ディセーブル
};

struct Leg
{
  Send send = Send::NONE;
  float target = 0.0f;  // [rad]
  float kp = 0.0f;
  float kd = 0.0f;
  float tff = 0.0f;     // [Nm]
  bool feel = false;          // 手で確かめるモード。送信のたびに、ならした速度から摩擦の補償を足す
  float comp = 0.0f;          // [Nm] 摩擦の補償の大きさ（0 なら補償なし）
  float comp_dead = 0.0f;     // [rad/s] 速度の不感帯
  float comp_full = 1.0f;     // [rad/s] 補償が最大になる速度
  float vel_filtered = 0.0f;  // [rad/s] ならした速度（送信のコールバックだけが書く）
  rabcl::MotorInfo info = {};
  uint8_t err = 0;
  int64_t last_fb_us = 0;
  uint32_t rx = 0;
};

// 送信（esp_timer）、受信（タスク）、コンソール（main タスク）の 3 か所から触る
portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
Leg legs[LEG_COUNT];
CanBus * can = nullptr;
rabcl_esp32::DebugLed * led3 = nullptr;  // 摩擦の補償が入のとき点灯
uint32_t next_slot = 0;  // 送信のコールバックだけが触る

// コンソールで変える設定
float kp_setting = robot::LEG_KP;
float kd_setting = robot::LEG_KD;
float load_setting = 0.0f;  // [N] 荷重分のフィードフォワード。空中で測るので既定は 0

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

// USB コンソールにキー入力が来ていれば 1 バイト返す（ブロックしない）。改行は無視する
bool PollKey(char & c)
{
  uint8_t b;
  while (usb_serial_jtag_read_bytes(&b, 1, 0) > 0) {
    if (b == '\r' || b == '\n') {
      continue;
    }
    c = static_cast<char>(b);
    return true;
  }
  return false;
}

// 不感帯つきの飽和: |v| <= dead で 0、|v| >= full で ±1、間は直線。符号は v と同じ
float Saturate(float v, float dead, float full)
{
  const float a = std::fabs(v);
  if (a <= dead || full <= dead) {
    return 0.0f;
  }
  const float r = std::min((a - dead) / (full - dead), 1.0f);
  return v > 0.0f ? r : -r;
}

// --- CAN ---

// 1 ms ごとに 1 脚ずつ順に送る
void OnSlot(void *)
{
  const uint32_t i = next_slot;
  next_slot = (next_slot + 1) % LEG_COUNT;
  Leg leg;
  {
    Critical critical;
    leg = legs[i];
  }
  CanFrame frame;
  frame.id = board::LEG_CAN_ID[i];
  frame.dlc = 8;
  switch (leg.send) {
    case Send::NONE:
      return;
    case Send::ENABLE:
      rabcl::Can::PrepareDMMotorEnable(frame.data);
      break;
    case Send::MIT:
      if (leg.feel) {
        // 摩擦は動きに逆らうので、打ち消すトルクは動いている向きに足す
        const float v = leg.vel_filtered + VEL_FILTER_ALPHA * (leg.info.velocity_ - leg.vel_filtered);
        {
          Critical critical;
          legs[i].vel_filtered = v;
        }
        leg.tff = std::clamp(
          leg.tff + leg.comp * Saturate(v, leg.comp_dead, leg.comp_full), -FEEL_TFF_LIMIT, FEEL_TFF_LIMIT);
      }
      rabcl::Can::PrepareDMMotorMITCmd(
        leg.target, 0.0f, leg.kp, leg.kd, leg.tff,
        rabcl::Can::DM4310_PMAX, rabcl::Can::DM4310_VMAX, rabcl::Can::DM4310_TMAX, frame.data);
      break;
    case Send::DISABLE:
      rabcl::Can::PrepareDMMotorDisable(frame.data);
      break;
  }
  can->Send(frame, 0);
}

void RxTask(void *)
{
  CanFrame frame;
  while (true) {
    if (!can->Receive(frame, portMAX_DELAY)) {
      continue;
    }
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      if (frame.id != board::LEG_MST_ID[i]) {
        continue;
      }
      rabcl::MotorInfo info = {};
      rabcl::Can::ParseDMMotorFeedback(
        frame.data, info, rabcl::Can::DM4310_PMAX, rabcl::Can::DM4310_VMAX,
        rabcl::Can::DM4310_TMAX, 1.0f);
      const uint8_t err = rabcl::Can::DMFeedbackError(frame.data);
      Critical critical;
      legs[i].info = info;
      legs[i].err = err;
      legs[i].last_fb_us = NowUs();
      legs[i].rx = legs[i].rx + 1;
    }
  }
}

// --- イネーブル / ディセーブル ---

// 4 本にディセーブルを送り続けてから、何も送らない状態にする。どの終わり方でも最後に呼ぶ
void DisableLegs()
{
  {
    Critical critical;
    for (Leg & leg : legs) {
      leg.send = Send::DISABLE;
      leg.kp = 0.0f;
      leg.kd = 0.0f;
      leg.tff = 0.0f;
      leg.feel = false;
      leg.comp = 0.0f;
    }
  }
  vTaskDelay(pdMS_TO_TICKS(DISABLE_HOLD_MS));
  Critical critical;
  for (Leg & leg : legs) {
    leg.send = Send::NONE;
  }
}

// 4 本をイネーブルし、力を出さない MIT 指令（kp = kd = tff = 0）を流す状態にする。
// 応答の無い脚があれば表示して、ディセーブルして false
bool EnableLegs()
{
  {
    Critical critical;
    for (Leg & leg : legs) {
      leg.send = Send::ENABLE;
      leg.kp = 0.0f;
      leg.kd = 0.0f;
      leg.tff = 0.0f;
      leg.rx = 0;
      leg.err = 0;
    }
  }
  const int64_t deadline = NowUs() + static_cast<int64_t>(ENABLE_TIMEOUT_MS) * 1000;
  bool all = false;
  while (!all && NowUs() < deadline) {
    vTaskDelay(1);
    all = true;
    Critical critical;
    for (Leg & leg : legs) {
      if (leg.send != Send::ENABLE) {
        continue;
      }
      if (leg.rx > 0 && leg.err == DM_ERR_ENABLED) {
        leg.target = leg.info.position_;
        leg.send = Send::MIT;  // kp = kd = tff = 0。力は出さず、フィードバックだけ受け続ける
      } else {
        all = false;
      }
    }
  }
  if (!all) {
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      Leg leg;
      {
        Critical critical;
        leg = legs[i];
      }
      if (leg.send == Send::ENABLE) {
        printf("leg %s: %s (err=0x%X)\n", LEG_NAMES[i], leg.rx == 0 ? "NO RESPONSE" : "not enabled", leg.err);
      }
    }
    DisableLegs();
    return false;
  }
  vTaskDelay(pdMS_TO_TICKS(50));  // 力を出さない MIT 指令の応答で、現在角を新しくする
  return true;
}

// 止める条件に掛かっていれば、理由を buf に書いて true
bool CheckLegs(const Leg snapshot[LEG_COUNT], int64_t now_us, char * buf, size_t buf_len)
{
  for (size_t i = 0; i < LEG_COUNT; ++i) {
    const Leg & leg = snapshot[i];
    if (std::fabs(leg.info.torque_) > robot::LEG_TORQUE_LIMIT) {
      snprintf(buf, buf_len, "leg %s: torque %.2f Nm over limit", LEG_NAMES[i], static_cast<double>(leg.info.torque_));
      return true;
    }
    if (leg.info.temperature_ > robot::LEG_TEMP_LIMIT) {
      snprintf(buf, buf_len, "leg %s: rotor %.0f C over limit", LEG_NAMES[i], static_cast<double>(leg.info.temperature_));
      return true;
    }
    if (leg.err >= DM_ERR_FAULT_MIN) {
      snprintf(buf, buf_len, "leg %s: motor fault code 0x%X", LEG_NAMES[i], leg.err);
      return true;
    }
    if (leg.err != DM_ERR_ENABLED) {
      snprintf(buf, buf_len, "leg %s: no longer enabled (err=0x%X)", LEG_NAMES[i], leg.err);
      return true;
    }
    if (now_us - leg.last_fb_us > static_cast<int64_t>(robot::FEEDBACK_TIMEOUT_MS) * 1000) {
      snprintf(buf, buf_len, "leg %s: feedback lost", LEG_NAMES[i]);
      return true;
    }
  }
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

// --- コマンド ---

void PrintHelp()
{
  printf(
    "commands:\n"
    "  g <lo> <hi> <period_s> [cycles] [mask]  sweep target angle lo..hi [rad] as a triangle wave.\n"
    "                                          period_s = one round trip. cycles default %d.\n"
    "                                          mask bit0..3 = FR FL BR BL, default 15.\n"
    "                                          any key: stop and return. again: disable now\n"
    "  k <kp> <kd>                             MIT gains\n"
    "  f <N>                                   load feedforward [N] (0 in the air)\n"
    "  c <fc> [grav] [dead] [full] [mask]      feel by hand: no spring, gravity torque grav [Nm] (default %.2f),\n"
    "                                          friction compensation fc [Nm] along the velocity.\n"
    "                                          dead / full [rad/s] default %.2f / %.2f. any key: toggle\n"
    "                                          compensation (LED3 on = ON), q: quit\n"
    "  p                                       print leg status once\n"
    "  h                                       this help\n"
    "now: kp %.2f  kd %.2f  load %.1f N\n"
    "csv: D,t_ms,phase(0 approach 1 sweep 2 return, 10 feel OFF 11 feel ON),\n"
    "     then target,pos,vel,torque for FR FL BR BL\n",
    CYCLES_DEFAULT, static_cast<double>(FEEL_GRAV_DEFAULT), static_cast<double>(FEEL_DEAD_DEFAULT),
    static_cast<double>(FEEL_FULL_DEFAULT), static_cast<double>(kp_setting), static_cast<double>(kd_setting),
    static_cast<double>(load_setting));
}

void CmdPrint()
{
  if (!EnableLegs()) {
    return;
  }
  vTaskDelay(pdMS_TO_TICKS(100));
  for (size_t i = 0; i < LEG_COUNT; ++i) {
    Leg leg;
    {
      Critical critical;
      leg = legs[i];
    }
    printf("leg %s: pos=%.4f vel=%.3f tor=%.4f Nm t_rotor=%.0f err=0x%X rx=%lu\n", LEG_NAMES[i],
      static_cast<double>(leg.info.position_), static_cast<double>(leg.info.velocity_),
      static_cast<double>(leg.info.torque_), static_cast<double>(leg.info.temperature_), leg.err,
      static_cast<unsigned long>(leg.rx));
  }
  DisableLegs();
}

// イネーブル → いまの角度から lo へ寄せる → lo と hi の間を三角波で往復 → 始めの角度へ戻す → ディセーブル
void CmdRun(float lo, float hi, float period_s, int cycles, unsigned mask)
{
  lo = std::clamp(lo, ANGLE_MIN, ANGLE_MAX);
  hi = std::clamp(hi, ANGLE_MIN, ANGLE_MAX);
  mask &= 0xFu;
  if (!(lo < hi) || !(period_s >= PERIOD_MIN_S) || cycles < 1 || cycles > CYCLES_MAX || mask == 0) {
    printf("usage: g <lo> <hi> <period_s> [cycles] [mask]  (%.2f <= lo < hi <= %.2f rad, period_s >= %.0f, "
      "cycles 1..%d, mask 1..15)\n", static_cast<double>(ANGLE_MIN), static_cast<double>(ANGLE_MAX),
      static_cast<double>(PERIOD_MIN_S), CYCLES_MAX);
    return;
  }
  static const rabcl::LegLinkage linkage(robot::LEG_LINKAGE);
  if (!EnableLegs()) {
    return;
  }

  // 選んだ脚に、目標角 = 現在角でバネを入れる（跳ねない）。選ばなかった脚は力を出さないまま
  float start[LEG_COUNT];
  float target[LEG_COUNT];
  {
    Critical critical;
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      start[i] = legs[i].info.position_;
      target[i] = start[i];
      if (mask & (1u << i)) {
        legs[i].target = target[i];
        legs[i].kp = kp_setting;
        legs[i].kd = kd_setting;
      }
    }
  }
  const float speed = 2.0f * (hi - lo) / period_s;  // [rad/s]
  printf("run: lo %.3f hi %.3f rad, period %.1f s (%.3f rad/s), cycles %d, mask %u, kp %.2f kd %.2f load %.1f N\n",
    static_cast<double>(lo), static_cast<double>(hi), static_cast<double>(period_s), static_cast<double>(speed),
    cycles, mask, static_cast<double>(kp_setting), static_cast<double>(kd_setting),
    static_cast<double>(load_setting));

  enum Phase {APPROACH = 0, SWEEP = 1, RETURN = 2, DONE = 3};
  Phase phase = APPROACH;
  float sweep = lo;
  int direction = 1;
  int halves = 0;  // 片道を終えた回数。2 × cycles で往復が終わる
  uint32_t rows = 0;
  float torque_max[LEG_COUNT] = {};
  const int64_t t0 = NowUs();
  int64_t last_us = t0;
  TickType_t last_wake = xTaskGetTickCount();
  bool aborted = false;

  while (phase != DONE) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STEP_MS));
    const int64_t now_us = NowUs();
    const float dt = std::clamp(static_cast<float>(now_us - last_us) / 1e6f, 0.0f, MAX_DT_S);
    last_us = now_us;
    const float step = speed * dt;

    Leg snapshot[LEG_COUNT];
    {
      Critical critical;
      for (size_t i = 0; i < LEG_COUNT; ++i) {
        snapshot[i] = legs[i];
      }
    }
    char reason[64];
    if (CheckLegs(snapshot, now_us, reason, sizeof(reason))) {
      printf("ABORT: %s\n", reason);
      aborted = true;
      break;
    }
    char key;
    if (PollKey(key)) {
      if (phase == RETURN) {
        // 戻している途中にもう一度押されたら、その場でディセーブルする
        printf("ABORT: key pressed while returning\n");
        aborted = true;
        break;
      }
      printf("stopped by key, returning (press again to disable now)\n");
      phase = RETURN;
    }

    bool arrived = true;
    switch (phase) {
      case APPROACH:
        for (size_t i = 0; i < LEG_COUNT; ++i) {
          if (mask & (1u << i)) {
            target[i] = MoveToward(target[i], lo, step);
            arrived = arrived && target[i] == lo;
          }
        }
        if (arrived) {
          phase = SWEEP;
          sweep = lo;
          direction = 1;
        }
        break;
      case SWEEP:
        sweep += static_cast<float>(direction) * step;
        if (direction > 0 && sweep >= hi) {
          sweep = hi;
          direction = -1;
          ++halves;
        } else if (direction < 0 && sweep <= lo) {
          sweep = lo;
          direction = 1;
          ++halves;
        }
        for (size_t i = 0; i < LEG_COUNT; ++i) {
          if (mask & (1u << i)) {
            target[i] = sweep;
          }
        }
        if (halves >= 2 * cycles) {
          phase = RETURN;
        }
        break;
      case RETURN:
        for (size_t i = 0; i < LEG_COUNT; ++i) {
          if (mask & (1u << i)) {
            target[i] = MoveToward(target[i], start[i], step);
            arrived = arrived && target[i] == start[i];
          }
        }
        if (arrived) {
          phase = DONE;
        }
        break;
      case DONE:
        break;
    }
    {
      Critical critical;
      for (size_t i = 0; i < LEG_COUNT; ++i) {
        if (mask & (1u << i)) {
          legs[i].target = target[i];
          legs[i].tff = load_setting * linkage.DropJacobian(snapshot[i].info.position_);
        }
      }
    }

    printf("D,%lu,%d", static_cast<unsigned long>((now_us - t0) / 1000), static_cast<int>(phase));
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      const float shown_target = (mask & (1u << i)) ? target[i] : snapshot[i].info.position_;
      printf(",%.4f,%.4f,%.3f,%.4f", static_cast<double>(shown_target),
        static_cast<double>(snapshot[i].info.position_), static_cast<double>(snapshot[i].info.velocity_),
        static_cast<double>(snapshot[i].info.torque_));
      torque_max[i] = std::max(torque_max[i], std::fabs(snapshot[i].info.torque_));
    }
    printf("\n");
    ++rows;
  }

  DisableLegs();
  char leftover;
  while (PollKey(leftover)) {
    // 測定中に押されたキーの残りを、次のコマンドに混ぜない
  }
  printf("%s: rows %lu, %.1f s, max |torque| FR %.3f FL %.3f BR %.3f BL %.3f Nm\n", aborted ? "aborted" : "done",
    static_cast<unsigned long>(rows), static_cast<double>(NowUs() - t0) / 1e6,
    static_cast<double>(torque_max[0]), static_cast<double>(torque_max[1]),
    static_cast<double>(torque_max[2]), static_cast<double>(torque_max[3]));
}

// 手で確かめるモード: バネは切り、脚の重さだけを支えた状態で、摩擦の補償をキーで入 / 切する。
// イネーブル → 重さの分をゆっくり入れる → キーで入 / 切（LED3 が入のとき点灯）→ q で終わってディセーブル
void CmdFeel(float fc, float grav, float dead, float full, unsigned mask)
{
  fc = std::clamp(fc, 0.0f, FEEL_FC_MAX);
  grav = std::clamp(grav, FEEL_GRAV_MIN, 0.0f);
  dead = std::clamp(dead, 0.0f, 1.0f);
  full = std::clamp(full, dead + 0.01f, 5.0f);
  mask &= 0xFu;
  if (mask == 0) {
    printf("usage: c <fc> [grav] [dead] [full] [mask]  (mask 1..15)\n");
    return;
  }
  if (!EnableLegs()) {
    return;
  }
  printf("feel: fc %.3f Nm, grav %.3f Nm, dead %.3f rad/s, full %.3f rad/s, mask %u, kd %.3f\n"
    "compensation OFF. any key: toggle, q: quit\n",
    static_cast<double>(fc), static_cast<double>(grav), static_cast<double>(dead), static_cast<double>(full),
    mask, static_cast<double>(FEEL_KD));
  {
    Critical critical;
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      if (mask & (1u << i)) {
        legs[i].kp = 0.0f;
        legs[i].kd = FEEL_KD;
        legs[i].tff = 0.0f;
        legs[i].comp = 0.0f;
        legs[i].comp_dead = dead;
        legs[i].comp_full = full;
        legs[i].vel_filtered = legs[i].info.velocity_;
        legs[i].feel = true;
      }
    }
  }

  bool on = false;
  bool aborted = false;
  uint32_t toggles = 0;
  uint32_t rows = 0;
  const int64_t t0 = NowUs();
  TickType_t last_wake = xTaskGetTickCount();
  while (true) {
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(STEP_MS));
    const int64_t now_us = NowUs();
    Leg snapshot[LEG_COUNT];
    {
      Critical critical;
      for (size_t i = 0; i < LEG_COUNT; ++i) {
        snapshot[i] = legs[i];
      }
    }
    char reason[64];
    bool stop = CheckLegs(snapshot, now_us, reason, sizeof(reason));
    for (size_t i = 0; i < LEG_COUNT && !stop; ++i) {
      if (std::fabs(snapshot[i].info.velocity_) > FEEL_VEL_LIMIT) {
        snprintf(reason, sizeof(reason), "leg %s: speed %.1f rad/s over limit", LEG_NAMES[i],
          static_cast<double>(snapshot[i].info.velocity_));
        stop = true;
      }
    }
    if (stop) {
      printf("ABORT: %s\n", reason);
      aborted = true;
      break;
    }
    char key;
    if (PollKey(key)) {
      if (key == 'q') {
        break;
      }
      on = !on;
      ++toggles;
      led3->Set(on);
      printf("compensation %s\n", on ? "ON" : "OFF");
    }

    // 重さの分は、始めの FEEL_GRAV_RAMP_S でゆっくり入れる。入 / 切で変わるのは摩擦の補償だけ
    const float elapsed_s = static_cast<float>(now_us - t0) / 1e6f;
    const float grav_now = grav * std::min(elapsed_s / FEEL_GRAV_RAMP_S, 1.0f);
    {
      Critical critical;
      for (size_t i = 0; i < LEG_COUNT; ++i) {
        if (mask & (1u << i)) {
          legs[i].tff = grav_now;
          legs[i].comp = on ? fc : 0.0f;
        }
      }
    }

    printf("D,%lu,%d", static_cast<unsigned long>((now_us - t0) / 1000), on ? 11 : 10);
    for (size_t i = 0; i < LEG_COUNT; ++i) {
      printf(",%.4f,%.4f,%.3f,%.4f", static_cast<double>(snapshot[i].info.position_),
        static_cast<double>(snapshot[i].info.position_), static_cast<double>(snapshot[i].info.velocity_),
        static_cast<double>(snapshot[i].info.torque_));
    }
    printf("\n");
    ++rows;
  }

  led3->Set(false);
  DisableLegs();  // 補償の設定もここで消える
  char leftover;
  while (PollKey(leftover)) {
    // 押されたキーの残りを、次のコマンドに混ぜない
  }
  printf("%s: rows %lu, %.1f s, toggles %lu\n", aborted ? "aborted" : "done", static_cast<unsigned long>(rows),
    static_cast<double>(NowUs() - t0) / 1e6, static_cast<unsigned long>(toggles));
}

void Dispatch(char * line)
{
  char cmd = 0;
  float a = 0.0f, b = 0.0f, c = 0.0f;
  long n1 = 0, n2 = 0;
  const int n = sscanf(line, " %c %f %f %f %ld %ld", &cmd, &a, &b, &c, &n1, &n2);
  if (n < 1) {
    return;
  }
  switch (cmd) {
    case 'g':
      if (n < 4) {
        printf("usage: g <lo> <hi> <period_s> [cycles] [mask]\n");
        break;
      }
      CmdRun(a, b, c, n >= 5 ? static_cast<int>(n1) : CYCLES_DEFAULT, n >= 6 ? static_cast<unsigned>(n2) : 0xFu);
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
    case 'f':
      if (n < 2) {
        printf("usage: f <N>\n");
        break;
      }
      load_setting = std::clamp(a, 0.0f, LOAD_MAX_N);
      printf("load %.1f N\n", static_cast<double>(load_setting));
      break;
    case 'c': {
        float fc = 0.0f;
        float grav = FEEL_GRAV_DEFAULT;
        float dead = FEEL_DEAD_DEFAULT;
        float full = FEEL_FULL_DEFAULT;
        long feel_mask = 0xF;
        if (sscanf(line, " %*c %f %f %f %f %ld", &fc, &grav, &dead, &full, &feel_mask) < 1) {
          printf("usage: c <fc> [grav] [dead] [full] [mask]\n");
          break;
        }
        CmdFeel(fc, grav, dead, full, static_cast<unsigned>(feel_mask));
        break;
      }
    case 'p': CmdPrint(); break;
    case 'h': PrintHelp(); break;
    default: printf("unknown command '%c' (h for help)\n", cmd); break;
  }
}

}  // namespace

extern "C" void app_main(void)
{
  usb_serial_jtag_driver_config_t usb_cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  usb_cfg.tx_buffer_size = 4096;  // CSV を 100 Hz で出す
  ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb_cfg));
  usb_serial_jtag_vfs_use_driver();
  setvbuf(stdin, nullptr, _IONBF, 0);

  CanBusConfig can_cfg;
  can_cfg.tx = board::CAN2_TX_PIN;
  can_cfg.rx = board::CAN2_RX_PIN;
  can_cfg.bitrate = board::CAN_BITRATE;
  can_cfg.rx_queue_depth = 64;
  static CanBus can2(can_cfg);
  can = &can2;
  ESP_ERROR_CHECK(can2.Start());
  if (xTaskCreate(RxTask, "leg_rx", 4096, nullptr, 6, nullptr) != pdPASS) {
    ESP_ERROR_CHECK(ESP_ERR_NO_MEM);
  }
  esp_timer_create_args_t timer_args = {};
  timer_args.callback = OnSlot;
  timer_args.name = "leg_tx";
  esp_timer_handle_t timer = nullptr;
  ESP_ERROR_CHECK(esp_timer_create(&timer_args, &timer));
  ESP_ERROR_CHECK(esp_timer_start_periodic(timer, SLOT_US));

  static rabcl_esp32::DebugLed led(rabcl_esp32::DebugLedConfig{board::DEBUG_LED3_PIN, true});
  ESP_ERROR_CHECK(led.Start());
  led3 = &led;

  ESP_LOGI(TAG, "leg friction test mode: CAN2 tx=G%d rx=G%d, legs only (DM4310 x 4)",
    static_cast<int>(board::CAN2_TX_PIN), static_cast<int>(board::CAN2_RX_PIN));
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

#endif  // GAMMA_LEG_FRICTION_TEST
