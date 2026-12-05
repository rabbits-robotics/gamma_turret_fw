// gamma の機体定義（関節番号、モード番号、関節とモータの対応、制御定数）。
// 関節番号は rabbits_bridge の config/gamma.yaml の joints の並びと同じにする。
// ピンや CAN ID の値そのものは board.hpp に置く。制御定数は設計書 4.5（最初の値は仮。実機で合わせる）
#ifndef GAMMA_TURRET_FW__ROBOT_HPP_
#define GAMMA_TURRET_FW__ROBOT_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>

#include <rabcl/controller/leg_linkage.hpp>

#include "board.hpp"

namespace robot
{

constexpr char FIRMWARE_ID[8] = "gamma";  // ASCII。末尾の 0 が要るので 7 文字まで（8 文字はコンパイルエラーになる）

// 関節番号（rabcl::protocol の JointState / JointCmd の id）
enum Joint : uint8_t
{
  YAW = 0,   // yaw_joint（MHF5005、CAN1）
  PITCH,     // pitch_joint（DM3507、CAN1）
  ROLL,      // roll_joint。モータは無い（番号は PC 側の関節の並びと対なので残す。送らない）
  WHEEL_FR,  // right_front_wheel_joint（DM2325、CAN2）
  WHEEL_FL,  // left_front_wheel_joint
  WHEEL_BR,  // right_back_wheel_joint
  WHEEL_BL,  // left_back_wheel_joint
  LEG_FR,    // right_front_leg_joint（DM4310、CAN2）
  LEG_FL,    // left_front_leg_joint
  LEG_BR,    // right_back_leg_joint
  LEG_BL,    // left_back_leg_joint
  JOINT_COUNT
};

// モード番号（rabcl::protocol の ModeCmd の id）。config/gamma.yaml の modes の並び
enum Mode : uint8_t
{
  LOAD = 0,   // 0: 停止, 1: 正転, 2: 逆転
  FIRE,       // 0: 停止, 1: 射出
  SPEED,      // 0: 歩き, 1: 走り（速度の倍率は PC 側。ファームは保持するだけ）
  CHASSIS,    // 0: 通常, 1: 無限回転
  STABILIZE,  // 0: 首の安定化なし, 1: あり（既定）
  MODE_COUNT
};

enum class MotorType : uint8_t
{
  LK_MHF5005,
  DM3507,
  DM2325,
  DM4310,
};

enum class Bus : uint8_t
{
  CAN1,
  CAN2,
};

struct JointSpec
{
  Bus bus;
  MotorType motor;
  uint32_t can_id;  // 指令 ID（DAMIAO は CAN_ID、LK は 0x140 + ID）
  uint32_t mst_id;  // フィードバック ID（DAMIAO は MST_ID、LK は指令と同じ）
};

constexpr JointSpec JOINTS[JOINT_COUNT] = {
  {Bus::CAN1, MotorType::LK_MHF5005, board::YAW_ID, board::YAW_ID},
  {Bus::CAN1, MotorType::DM3507, board::PITCH_CAN_ID, board::PITCH_MST_ID},
  {Bus::CAN1, MotorType::DM3507, board::ROLL_CAN_ID, board::ROLL_MST_ID},
  {Bus::CAN2, MotorType::DM2325, board::CHASSIS_CAN_ID[0], board::CHASSIS_MST_ID[0]},
  {Bus::CAN2, MotorType::DM2325, board::CHASSIS_CAN_ID[1], board::CHASSIS_MST_ID[1]},
  {Bus::CAN2, MotorType::DM2325, board::CHASSIS_CAN_ID[2], board::CHASSIS_MST_ID[2]},
  {Bus::CAN2, MotorType::DM2325, board::CHASSIS_CAN_ID[3], board::CHASSIS_MST_ID[3]},
  {Bus::CAN2, MotorType::DM4310, board::LEG_CAN_ID[0], board::LEG_MST_ID[0]},
  {Bus::CAN2, MotorType::DM4310, board::LEG_CAN_ID[1], board::LEG_MST_ID[1]},
  {Bus::CAN2, MotorType::DM4310, board::LEG_CAN_ID[2], board::LEG_MST_ID[2]},
  {Bus::CAN2, MotorType::DM4310, board::LEG_CAN_ID[3], board::LEG_MST_ID[3]},
};

constexpr bool IsDm(MotorType motor)
{
  return motor != MotorType::LK_MHF5005;
}

constexpr bool IsLeg(Joint joint)
{
  return joint >= LEG_FR && joint <= LEG_BL;
}

constexpr bool IsWheel(Joint joint)
{
  return joint >= WHEEL_FR && joint <= WHEEL_BL;
}

// フィードバック ID から関節を引く。無ければ -1
inline int JointForFeedbackId(Bus bus, uint32_t id)
{
  for (uint8_t j = 0; j < JOINT_COUNT; ++j) {
    if (JOINTS[j].bus == bus && JOINTS[j].mst_id == id) {
      return j;
    }
  }
  return -1;
}

// 送信の並び（等間隔に 1 スロット 1 関節）。CAN2 は車輪と脚を交互に
constexpr size_t CAN2_JOINT_COUNT = 8;
constexpr Joint CAN2_ORDER[CAN2_JOINT_COUNT] = {
  WHEEL_FR, LEG_FR, WHEEL_FL, LEG_FL, WHEEL_BR, LEG_BR, WHEEL_BL, LEG_BL};
constexpr size_t CAN1_JOINT_COUNT = 2;
constexpr Joint CAN1_ORDER[CAN1_JOINT_COUNT] = {YAW, PITCH};  // Roll はモータが無い
constexpr uint32_t CAN2_SLOT_US = 500;  // 8 関節 → 各 250 Hz
constexpr uint32_t CAN1_SLOT_US = 500;  // 2 関節 → 各 1000 Hz（MHF5005 が全部返すかは実機で確認。足りなければ 1000 µs）
constexpr uint32_t DM_ENABLE_PERIOD_MS = 1000;  // DM モータへイネーブルを送る周期

// --- 制御定数（設計書 4.5。実機で合わせる） ---
constexpr float PI_F = static_cast<float>(M_PI);

// 脚（DM4310、MIT）。4 節リンクの寸法 [m / rad] は rabbits_description の config/gamma_linkage.yaml と **対で更新する**
// （記号は同リポジトリの docs/gamma_leg_linkage.svg、設計書は rabcl docs/superpowers/specs/2026-10-25-gamma-leg-linkage-design.md）
constexpr rabcl::LegLinkageConfig LEG_LINKAGE = {
  0.041f,         // crank_length Lc
  PI_F / 3.0f,    // crank_angle_zero α0（θ = 0 でのクランクの向き）
  0.03975f,       // coupler_length Lr
  0.060f,         // bar_length Lb
  -0.026f, -0.049f,  // bar_pivot B1（モータ軸から x, z）
  0.0f, 0.0175f,     // coupler_pin H1 → J
  0.0383f, -0.044f,  // wheel H1 → W（外へ 38.3、下へ 44）
  PI_F / 2.0f};   // theta_max（メカスト間 90°）
constexpr float LEG_DROP_MIN = 0.06906f;  // [m] 車高 0 の車輪の下がり（θ = 0.15 rad。メカストの余裕込み）
constexpr float LEG_DROP_MAX = 0.11527f;  // [m] 車高 1（θ = 1.42 rad）
constexpr float LEG_TILT_RADIUS = 0.164f;  // [m] 車体中心から車輪の接地点まで（傾き → 脚の下がりの差）
constexpr float LEG_AZIMUTH[4] = {-PI_F / 4.0f, PI_F / 4.0f, -3.0f * PI_F / 4.0f, 3.0f * PI_F / 4.0f};  // FR, FL, BR, BL
constexpr float LEG_KP = 5.0f;           // [Nm/rad] 接地で確定（2026-12-01。誤差 0.03 rad 未満、発振なし。空中は 1.0）
constexpr float LEG_KD = 0.3f;           // [Nm·s/rad] kp に合わせて（空中は 0.1）
constexpr float LEG_LOAD_FORCE = 17.0f;  // [N] 脚 1 本の荷重（体感 7 kg ÷ 4。2026-12-01 の接地で実測 71 N / 4 と一致、位置誤差 0.03 rad 未満）。トルクは × dd/dθ
constexpr float LEG_FRICTION_FF = 0.25f;  // [Nm] 摩擦分（脚モータ単体の実測 0.2〜0.3）
constexpr float LEG_FRICTION_BAND = 0.04f;  // [rad] 摩擦分を差に比例させる幅（局所の傾き 0.25 / 0.04 ≈ 6 Nm/rad）。縁の振動対策（2026-11-01）
constexpr float LEG_RAMP_RATE = 4.0f;    // [rad/s] 目標の移動速度（しゃがみ 0.17 s）。0.5 / 1.0 / 2.0 は実機で「遅い」（2026-11-01）
constexpr float LEG_TORQUE_LIMIT = 4.0f;  // [Nm] 超えたらその脚をディセーブル（DM4310 定格 10 Nm）
constexpr float LEG_TEMP_LIMIT = 80.0f;   // [℃] ロータ温度

// 首 Yaw（MHF5005、LK トルク指令。beta の yaw_pd）
constexpr float YAW_ZERO_OFFSET = 1.856f;  // [rad] エンコーダ 0 と機体前方のずれ（2026-11-28 機体で実測: 砲身を正面に手で合わせてエンコーダ 1.856。左に回すと増える）。首の配線後に実測して入れる（beta は 240°）
// 2026-11-28 に砲塔を載せて決めた値。モータ単体（無負荷）の 50 / 5 / 100（2026-11-15）だと砲塔の静摩擦（0.2〜0.8 A、位置で変わる）に負けて残差 0.3 rad。
// 500 / 50 は残差 0.045 rad で行き過ぎ、1000 / 150 は残差 0.03〜0.07 rad、2000 / 300 で残差 0.02〜0.03 rad・振動なし。
// beta の 5000 / 600 / 2000 は砲塔とギアが付いた状態では発振せず、単体では激しく発振した。kd / kp の比は 0.15（beta 0.12）
// 2026-12-02: 接地 bag（追記 16）で静止残差 0.02〜0.03 rad、マウスの飛びで上限 400 に 40 % 張り付き。方針は「まず KP / KD を上げ、足りなければ上限」。3000 / 450（比 0.15）を台上で確認: 静止残差 0.003 rad・発振なし。速く振ると上限 400 に張り付いて行き過ぎる → 上限を 800 に
constexpr float YAW_KP = 3000.0f;
constexpr float YAW_KD = 450.0f;
constexpr float YAW_GRAVITY_FF = 0.0f;
constexpr float YAW_OUTPUT_MAX = 800.0f;  // LK のトルク指令値（電流の LSB 単位 0.01 A）。2026-12-02 台上: 400 だとマウスを速く振ったとき張り付いたまま 7 rad/s で 0.44 rad 行き過ぎて揺れ戻るので 800 に。800 で最高 10 rad/s、行き過ぎ 0.2〜0.3 rad・0.5 s で収まる（追記 17）。400 は机上の安定化電源 5 A でも落ちなかった。機体全体 10 A の天井に収める
// 目標の移動速度の上限 [rad/s]。起動時 / 復電時は現在角から始めるので、目標との差が大きくても全力で突進しない
// （2026-11-15、机上で 1 A 制限の電源が落ちた）。無限回転中の関節目標は SPIN_SPEED + CHASSIS_ROT_MAX（7 rad/s）で
// 動くので、それより大きくしておく
constexpr float YAW_RAMP_RATE = 10.0f;
// 最初 / 途絶からの復帰から、このフレーム数のフィードバックが来るまで Yaw のトルクを出さない。
// 24V 投入直後の最初のフレームの角度が raw 0（−YAW_ZERO_OFFSET）で、ランプがそこに合って ±8 A のキックが出たため
constexpr uint32_t YAW_SETTLE_FRAMES = 3;

// 首 Pitch（DM3507、MIT 位置制御。beta の値）。関節角 = PITCH_SIGN × モータ角 + PITCH_ZERO_OFFSET（REP-103: 前が下がると正、水平が 0）。
// モータのゼロは DMTool の SaveZero で見上げ側のストッパー（−15°）に合わせた（2026-11-27）。符号は機体で確認して確定する
constexpr float PITCH_SIGN = 1.0f;                // モータの正方向が「前が下がる」なら +1、逆なら −1
constexpr float PITCH_ZERO_OFFSET = -PI_F / 12.0f;  // [rad] モータ角 0 のときの関節角（見上げ −15° のストッパー）
constexpr float PITCH_KP = 8.0f;    // [Nm/rad] MIT の剛性（0〜500。LSB 約 0.12）。beta の 4.0 では接地で静止残差 0.026 rad（1.5°。保持トルク 0.09 Nm、追記 16）→ 8.0 で台上の静止残差 0.005 rad・振動なし（2026-12-02、追記 17）
constexpr float PITCH_KD = 0.4f;    // [Nm s/rad] MIT の減衰（0〜5）。機体で 0.2 は 0.1〜0.25 rad 行き過ぎ、0.6 は静止時に細かく振動（2026-11-28）
constexpr float PITCH_GRAVITY_FF = 0.0f;  // [Nm] tff = PITCH_GRAVITY_FF × sin(現在角)
constexpr float PITCH_MIN = -PI_F / 12.0f;  // [rad] 見上げ −15°（URDF の pitch_joint と対）
constexpr float PITCH_MAX = PI_F / 6.0f;    // [rad] 見下ろし +30°

// 車輪（DM2325、速度モード。beta の omni_drive）
constexpr double WHEEL_D = 0.075;  // [m] 車輪径（φ75）
constexpr double BODY_D = 0.328;   // [m] 車輪の接地点の配置径（= 2 × LEG_TILT_RADIUS、中間の車高。車高で ±2% 変わるのは無視）
constexpr float WHEEL_SIGN = 1.0f;  // beta は −1。gamma は 1:1 ギア 1 段でモータと車輪が逆回転（2026-11-16 実機で確定）
constexpr float CHASSIS_ROT_SIGN = -1.0f;  // ミキサ（rabcl OmniDrive）へ渡す旋回 wz の符号。2026-12-01 の接地 bag で wz +2.0 のとき首が +1.9 rad/s で視点を保った = 胴体は右回りだったので反転（REP-103: 正 = 左回り）。並進は正しいので WHEEL_SIGN は触らない。ChassisWz()（胴体姿勢の積分）には掛けない。根本の原因は rabcl OmniDrive の式: 並進の項は車輪の正方向を時計回りの接線に取っているのに、旋回の項は全輪に +wz を足す（左回りを正にするなら −wz）
constexpr float CHASSIS_VEL_MAX = 1.0f;  // [m/s] ファーム側の上限（操作の上限は PC 側の launch）
constexpr float CHASSIS_ROT_MAX = 3.0f;  // [rad/s]
constexpr float WHEEL_VEL_MAX = 24.0f;   // [rad/s] 車輪 1 つの指令の上限。DM2325（1:25）の定格 380 rpm = 39.8 rad/s の 60 %（2026-12-02、販売店の仕様。公式は未確認）。超えるときは並進分だけ縮める（旋回は視点保持の前提なので保つ）
constexpr float SPIN_SPEED = 4.0f;       // [rad/s] 無限回転の旋回（一定）。2026-12-02 に 2.0 → 4.0（旋回分の車輪 17.5 rad/s、残りで前進 0.34 m/s）。Yaw の速度 FF が無いので回転中の視点は 0.15 × 4.0 = 0.6 rad ずれる（後回し）。接地初日（2026-12-01）は 2.0 で視点保持 OK

// 射出ローラー（ESC × 2、50 Hz サーボパルス）。起動直後から FIRE_IDLE_US（アーミング）。校正シーケンス（2000 → 1000 µs）は出さない:
// BLHeli_S は範囲を保存するし、アーミング済みの ESC に 2000 µs を出すとフルスロットルになる（docs/superpowers/specs/2026-11-16-esc-pwm-design.md）
constexpr uint32_t FIRE_IDLE_US = 1000;       // [us] 待機（BLHeli_S の既定 min 1040 未満 = ゼロスロットル）
// 射出のパルス幅は、弾速の上限 30 m/s に対して、外れの 1 発でも超えない値にする。台上の実測（ゲームモジュールの弾速表示）:
// 1200 µs 約 11 m/s、1300 µs 15.8〜16.3 m/s、1450 µs 16〜23.5 m/s（20 発）、1500 µs 約 25.8 m/s で 1 発だけ 31 m/s（不採用）。
// 1300〜1500 µs は 100 µs あたり約 4.9 m/s。ESC の電源は 2S 用の DCDC 経由なので、24V 側の電圧には依らない
constexpr uint32_t FIRE_PULSE_US = 1450;      // [us] 射出
constexpr uint32_t FIRE_PULSE_MAX_US = 1800;  // [us] 通常ファームが出せる上限（校正に入る高いパルスを出さない）
static_assert(FIRE_PULSE_US <= FIRE_PULSE_MAX_US, "fire pulse must stay below the calibration threshold");
static_assert(FIRE_IDLE_US < FIRE_PULSE_US, "idle pulse must be below the fire pulse");

// 装填（ST3215 ステップモード、トリガーホイール 8 セル、増速 3:1 = 装填側がサーボの 3 倍）。
// 1 セル = 4096 / 8 / 3 = 170.67 カウント（非整数。rabcl::Feeder が実数で累積して round の差分を送る）。
// 100 ms / acc 0 で 10 発/s。速度 3000 だと 171 カウントを約 57 ms で動いて約 40 ms 止まる（2026-11-16 サーボ単体で追従を確認、行き過ぎ 22 カウント）。
// 2026-11-28 金属パーツ版: 操作のステップは 1750 にして 1 セルを周期いっぱい（約 98 ms）かけて動かす。止まらずに回り、球が安定して出る（ユーザー判断）
constexpr float FEED_CELLS = 8.0f;
constexpr float FEED_GEAR_RATIO = 3.0f;
constexpr float FEED_COUNTS_PER_CELL = 4096.0f / FEED_CELLS / FEED_GEAR_RATIO;
constexpr uint32_t FEED_PERIOD_MS = 100;          // [ms] 1 セルの最短間隔（押し続けたときの連射周期）
constexpr uint16_t FEED_STEP_SPEED = 1750;        // [count/s] L1 / ○ のステップ（ST3215 の GOAL_SPEED）。1 セルが周期とほぼ同じ約 98 ms。1500 は 114 ms で周期に追いつかず溜まる
constexpr uint16_t FEED_RECOVERY_SPEED = 3000;    // [count/s] ジャム復旧の戻し / 進め直しと起動時の位相合わせ（171 カウントを約 57 ms。2026-11-21 の試験どおり）
constexpr uint8_t FEED_ACC = 0;                   // 加速度（ST3215 の ACC。0 は加速制限なし）
constexpr uint32_t FEED_RESPONSE_TIMEOUT_MS = 10;  // [ms] サーボの応答待ち
constexpr uint32_t FEED_STATUS_PERIOD_MS = 100;   // [ms] 状態（残りステップ・負荷・電流・温度）の読み出し周期
constexpr uint32_t FEED_FAIL_LIMIT = 5;           // 連続でこれだけ応答が無ければ NOT_READY に戻して再接続
// 穴の位相: サーボの絶対角（位置モードで読む）が FEED_PHASE_OFFSET + k × FEED_COUNTS_PER_CELL のときホイールの穴がストッパーに合う。
// 試験ビルドで実測（t 0 → m 0 → 穴に手で合わせて r 56 2 を 3 点）。3D プリント版 30（2026-11-21）、金属パーツ版 125（2026-11-28: 1828 / 1490 / 1154 → 位相 120 / 125 / 130）。メカを組み替えたら測り直す
constexpr float FEED_PHASE_OFFSET = 125.0f;       // [count] 金属パーツ版（2026-11-28 実測）
// ジャム検知と自動復旧（docs/superpowers/specs/2026-11-21-feeder-jam-recovery-design.md）。
// 球ありの実測（2026-11-21）: 普段は負荷 −14 % 以下・0.44 A 以下、詰まると −100 %・3.5 A
constexpr int16_t FEED_JAM_LOAD = 800;              // [0.1 %] |負荷| がこれ以上で詰まり
constexpr int16_t FEED_JAM_CURRENT = 308;           // [6.5 mA] = 2.0 A
constexpr uint8_t FEED_JAM_READS = 1;               // 100 ms の読みで連続この回数（誤検知が出たら 2）
constexpr uint8_t FEED_QUEUE_LIMIT_CELLS = 2;       // |残り| がこれを超えたら同じ向きのステップを出さない
constexpr uint8_t FEED_RETRY_LIMIT = 3;             // 進め直しの失敗がこの回数で JAMMED
constexpr uint32_t FEED_RECOVERY_TIMEOUT_MS = 1000;  // [ms] 戻し・進め直しの移動の待ち
constexpr int16_t FEED_SETTLE_COUNTS = 20;          // [count] |残り| がこれ以下なら到達。静止時 ±5、球に押されていると 12〜17 残る（2026-11-21）

// IMU（BNO055、UART）。設計書 rabcl docs/superpowers/specs/2026-10-24-bno055-uart-design.md 5.2
// 軸の入れ替えは BNO055 の AXIS_MAP で行い、出力をカメラ座標系（x 前、y 左、z 上）にする。
// 実機で確定するまで既定値（本番: 部品面が後ろ・USB-C が左 / 試験: 部品面が上・USB-C が右。README の手順で合わせる）
// 試験向き（部品面が上・USB-C が右・USB-C を右にして座ったときの奥を前）で確定（2026-11-01）。
// 本番向き（部品面が後ろ・USB-C が左）に載せたら再確定する。試験向きからの計算値は CONFIG 0x06 / SIGN 0x07 の見込み（未確認）
constexpr uint8_t IMU_AXIS_MAP_CONFIG = 0x18;   // 本番向き（部品面が後ろ・USB-C が左）: X'←X, Y'←Z, Z'←Y。試験向き（部品面が上・USB-C が右）は 0x24 / 0x00。README の見込み 0x06 / 0x07 は pitch +90° になり不正解（2026-11-28）
constexpr uint8_t IMU_AXIS_MAP_SIGN = 0x01;     // Z' だけ反転。0x07 だと水平面で 180° 回った座標になり pitch とジャイロの符号が逆だった（2026-11-28 機体で実測）
constexpr float IMU_PITCH_SIGN = 1.0f;          // BNO055 の pitch → REP-103（前が下がると正）。試験向きで確定（前を下げて +0.19 rad）
constexpr float IMU_ROLL_SIGN = 1.0f;           // BNO055 の roll → REP-103（右が下がると正）。本番向きの機体で確定（2026-12-05 接地。−1 では左リーン −8.6° が +7.8° と出た）。試験向きは −1 だった
// ジャイロ → 機体座標（x 前、y 左、z 上）。body[i] = IMU_GYRO_SIGN[i] * sample.gyro[IMU_GYRO_INDEX[i]]。
// 試験向きの実測: 前を下げると gyro[0] が正、右を下げると gyro[1] が正、左回りで gyro[2] が正（BNO055 の X は左右軸、Y は前後軸）
// 本番向きの機体では x（ロール）だけ逆だった（2026-12-05 接地。+1 では左へ傾き始めるときに正と出た）
constexpr int IMU_GYRO_INDEX[3] = {1, 0, 2};
constexpr float IMU_GYRO_SIGN[3] = {-1.0f, 1.0f, 1.0f};
constexpr uint8_t IMU_OPERATION_MODE = 0x08;    // IMU（加速度 + ジャイロ、磁気なし）
constexpr bool IMU_USE_EXTERNAL_CRYSTAL = true;  // AE-BNO055-BO は XT1（FC-135 32.768 kHz）を XIN32/XOUT32 に実装（秋月説明書 2022-04-13 の回路図）
constexpr uint32_t IMU_SAMPLE_PERIOD_MS = 10;   // 融合出力 100 Hz
constexpr uint32_t IMU_RESPONSE_TIMEOUT_MS = 20;
constexpr uint32_t IMU_BOOT_WAIT_MS = 700;      // 電源投入 / ソフトリセットから最初の要求まで
constexpr uint32_t IMU_CLOCK_SETTLE_MS = 20;
constexpr uint8_t IMU_MAX_CONSECUTIVE_ERRORS = 10;

// 指令途絶
constexpr float WATCHDOG_S = 0.5f;

// モータの電源断（HP 0 で 24V だけ切れ、P4 は USB 給電で生きる場合）: フィードバックがこの時間止まったら
// 「電源が落ちた」とみなし、復電でフィードバックが戻るまで指令を送らない。脚は復帰時に現在角から（再イネーブルと同じ）
constexpr uint32_t FEEDBACK_TIMEOUT_MS = 200;

// SYSTEM の error_flags
constexpr uint32_t ERROR_LEG_TRIP_BIT = 0;   // bit0〜3 = 脚 FR, FL, BR, BL のトリップ
constexpr uint32_t ERROR_IMU_INVALID_BIT = 4;
constexpr uint32_t ERROR_CMD_LOST_BIT = 5;
constexpr uint32_t ERROR_MOTOR_POWER_BIT = 6;  // フィードバックのある DM モータすべてが途絶（24V 断）

}  // namespace robot

#endif  // GAMMA_TURRET_FW__ROBOT_HPP_
