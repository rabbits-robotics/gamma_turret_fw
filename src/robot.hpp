// gamma の機体定義（関節番号、モード番号、関節とモータの対応、制御定数）。
// 関節番号は rabbits_bridge の config/gamma.yaml の joints の並びと同じにする。
// ピンや CAN ID の値そのものは board.hpp に置く。制御定数は実機で合わせた値（根拠は各行のコメント）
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
  YAW_FF,     // 調整用。0〜100: 首 Yaw の速度の目標の効き [%]。255 / 未受信: 既定（YAW_VEL_FF）
  IMU_LEAD,   // 調整用。0〜100: IMU の向きを先へ進める時間 [ms]。255 / 未受信: 既定（IMU_LEAD_MS）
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

// --- 制御定数（実機で合わせる） ---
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
// 脚の硬さ（バネ）と減衰（ダンパ）。硬いと、4 脚の高さが少し食い違うだけで荷重が対角の 2 脚に寄り、車輪が浮く。
// 接地して走らせずに比べた結果（kd は 0.15）: リーンしたまま首を 1 周させて荷重が抜ける時間は、kp 5.0 で 19〜34 %、3.0 で 12〜15 %、
// 2.0 で 4〜7 %。1 輪を 10 mm 持ち上げると、5.0 では対角の 2 輪が完全に抜け、2.0 では荷重が残る。
// 引き換えに、止まる位置のずれ（摩擦 ÷ kp）が広がる: 3.0 で車輪の位置に 2〜3.5 mm、2.0 で 3〜4 mm。2.0 は姿勢の追従も 0.1 s → 0.17 s に遅れる。
// 3.0 を既定にする。走らせて車輪の浮きが気になるなら 2.0 にする
constexpr float LEG_KP = 3.0f;           // [Nm/rad] 以前の 5.0 は、位置誤差 0.03 rad 未満を狙って決めた値。空中だけなら 1.0 で足りる
// 0.3 では、地面が下がったときに脚が伸びる速さが 0.08 m/s で頭打ちになる。0.15 で 1.7 倍になり、押して離したあとの行き過ぎは
// 約 1 mm、1 回で止まる。0.08 は約 4 mm 跳ね返り、速さは 1〜2 割しか増えない
constexpr float LEG_KD = 0.15f;          // [Nm·s/rad]
constexpr float LEG_LOAD_FORCE = 17.0f;  // [N] 脚 1 本の荷重（接地の実測 71 N ÷ 4。位置誤差 0.03 rad 未満）。トルクは × dd/dθ
// 摩擦分は、脚が動いている向きに足す（摩擦は動きに逆らうので）。空中で測った摩擦は 0.14〜0.22 Nm で、
// いちばん小さいのは左前の 0.112 Nm（0.40 rad/s のとき）。実際の摩擦より大きくすると脚が勝手に動き続けるので、その約 7 割にする。
// バネを切って手で動かした確認で、0.08 Nm で軽くなり、勝手に動き続けず、震えなかった
constexpr float LEG_FRICTION_FF = 0.08f;    // [Nm] 摩擦分
constexpr float LEG_FRICTION_DEAD = 0.05f;  // [rad/s] これより遅ければ摩擦分は 0。止まっているときの速度の読みは −0.007 rad/s で動かない
constexpr float LEG_FRICTION_FULL = 0.25f;  // [rad/s] これ以上で摩擦分が最大。LEG_FRICTION_DEAD との間は直線
constexpr float LEG_VELOCITY_TAU = 0.02f;   // [s] 速度をならす時定数。動いているときの速度の読みは ±0.1 rad/s ほど揺れる
constexpr float LEG_RAMP_RATE = 4.0f;    // [rad/s] 目標の移動速度（しゃがみ 0.17 s）。0.5 / 1.0 / 2.0 は実機で遅かった
constexpr float LEG_TORQUE_LIMIT = 4.0f;  // [Nm] 超えたらその脚をディセーブル（DM4310 定格 10 Nm）
constexpr float LEG_TEMP_LIMIT = 80.0f;   // [℃] ロータ温度

// 首 Yaw（MHF5005、LK トルク指令。rabcl の AnglePid）
constexpr float YAW_ZERO_OFFSET = 1.856f;  // [rad] エンコーダ 0 と機体前方のずれ。機体で実測（砲身を正面に手で合わせてエンコーダ 1.856。左に回すと増える）。首を組み替えたら測り直す
// 砲塔を載せた状態で決めた値（KP / KD）。kd / kp の比は 0.2（beta は 0.12）。実測:
//   50 / 5（モータ単体で合わせた値）は、砲塔の静摩擦（0.2〜0.8 A、位置で変わる）に負けて残差 0.3 rad
//   500 / 50 は残差 0.045 rad で行き過ぎ、1000 / 150 は残差 0.03〜0.07 rad
//   2000 / 300 は残差 0.02〜0.03 rad・振動なし。接地ではマウスの飛びで上限 400 に 40 % 張り付いた
//   3000 / 450 は台上で静止残差 0.003 rad・発振なし。YAW_VEL_FF を入れると、止めたあとに行き過ぎる（0.65 で、2 rad/s から 0.04 rad）
//   3000 / 600 は YAW_VEL_FF と組み合わせても行き過ぎが小さく、台上で静止時の振動なし（採用）
// beta の 5000 / 600 は、砲塔とギアが付いた状態では発振せず、モータ単体では激しく発振した
constexpr float YAW_KP = 3000.0f;
constexpr float YAW_KD = 600.0f;
// 積分項。リーンで首の軸が傾くと、首の重さの偏りを支える 0.6〜1.0 A を P 項が出して、0.021 rad の残差が残った（水平では 0.013 rad）。
// 静止摩擦と組み合わさって行ったり来たりしないよう、小さな誤差では積もらせない。大きな誤差と、出力が張り付いている間も積もらせない
constexpr float YAW_KI = 10000.0f;        // [指令値 / (rad·s)] KP ÷ KI = 0.3 s。0.02 rad の残差なら、0.3 s で P 項と同じ大きさ（約 0.6 A）まで積もる
constexpr float YAW_I_MAX = 150.0f;       // [指令値] 積分の項の上限（1.5 A）。リーン中に P 項が支えていた 0.6〜1.0 A の 1.5 倍
constexpr float YAW_I_ZONE = 0.2f;        // [rad] これより大きい誤差（視点を大きく振った直後、無限回転の入り）では積もらせない
constexpr float YAW_I_DEADBAND = 0.003f;  // [rad] これより小さい誤差では積もらせない。残差の狙いはこの値以下
// 視点を動かしている間と、止めた直後に追いつく間は、D 項の遅れ（KD ÷ KP × 速度）で誤差が出る。それを積もらせると、
// 止まったあとに行き過ぎる（0.5 rad/s で 1 s 振ると、上限まで積もって 0.05 rad）。速度の目標との差が小さい間だけ積もらせる
constexpr float YAW_I_VEL_MAX = 0.05f;    // [rad/s] 関節の速度と速度の目標の差がこれより大きい間は積もらせない（約 3 deg/s）
constexpr float YAW_OUTPUT_MAX = 800.0f;  // LK のトルク指令値（電流の LSB 単位 0.01 A）。台上の実測: 400 だとマウスを速く振ったとき張り付いたまま 7 rad/s で 0.44 rad 行き過ぎて揺れ戻る。800 で最高 10 rad/s、行き過ぎ 0.2〜0.3 rad・0.5 s で収まる。機体全体 10 A の天井に収める
// 目標の移動速度の上限 [rad/s]。起動時 / 復電時は現在角から始めるので、目標との差が大きくても全力で突進しない
// （全力で動かすと、机上の 1 A 制限の電源が落ちた）。無限回転中の関節目標は SPIN_SPEED + CHASSIS_ROT_MAX（7 rad/s）で
// 動くので、それより大きくしておく
constexpr float YAW_RAMP_RATE = 10.0f;
// 最初 / 途絶からの復帰から、このフレーム数のフィードバックが来るまで Yaw のトルクを出さない。
// 24V 投入直後の最初のフレームの角度が raw 0（−YAW_ZERO_OFFSET）で、ランプがそこに合って ±8 A のキックが出たため
constexpr uint32_t YAW_SETTLE_FRAMES = 3;
// 視点の Yaw の指令が動く速さを、D 項の速度の目標に足す割合（0〜1）。D 項は「関節の速度を 0 に近づける」向きに効くので、
// 0 だと、視点を動かしている間は KD ÷ KP = 0.2 s 分だけ遅れる。大きくすると遅れは減り、止めたあとの行き過ぎと、電流の細かい波が増える。
// 台上の実測（2 rad/s、KD 600）: 0.35 は遅れ 0.27 rad、0.55 は 0.19 rad で行き過ぎ 0.01 rad 以下、0.65 は 0.14 rad で行き過ぎ 0.03 rad
constexpr float YAW_VEL_FF = 0.55f;
// 指令の動く速さをならす時定数 [s]。指令（100 Hz）は制御の周期と同期していないので、差分は 0 と 2 倍を行き来する。
// 短いと、その波が電流に出て首が細かく震える（0.03 で 2.1 A、0.06 で 1.4 A。YAW_VEL_FF 0.65 のとき）。長いと、止めたあとの行き過ぎが増える
constexpr float YAW_VEL_FF_TAU = 0.06f;

// 首 Pitch（DM3507、MIT 位置制御。beta の値）。関節角 = PITCH_SIGN × モータ角 + PITCH_ZERO_OFFSET（REP-103: 前が下がると正、水平が 0）。
// モータのゼロは DMTool の SaveZero で見上げ側のストッパー（−15°）に合わせてある
constexpr float PITCH_SIGN = 1.0f;                // モータの正方向が「前が下がる」なら +1、逆なら −1
constexpr float PITCH_ZERO_OFFSET = -PI_F / 12.0f;  // [rad] モータ角 0 のときの関節角（見上げ −15° のストッパー）
constexpr float PITCH_KP = 8.0f;    // [Nm/rad] MIT の剛性（0〜500。LSB 約 0.12）。beta の 4.0 では接地で静止残差 0.026 rad（1.5°。保持トルク 0.09 Nm）。8.0 で台上の静止残差 0.005 rad・振動なし
constexpr float PITCH_KD = 0.4f;    // [Nm s/rad] MIT の減衰（0〜5）。機体で 0.2 は 0.1〜0.25 rad 行き過ぎ、0.6 は静止時に細かく振動
constexpr float PITCH_GRAVITY_FF = 0.0f;  // [Nm] tff = PITCH_GRAVITY_FF × sin(現在角)
constexpr float PITCH_MIN = -PI_F / 12.0f;  // [rad] 見上げ −15°（URDF の pitch_joint と対）
constexpr float PITCH_MAX = PI_F / 6.0f;    // [rad] 見下ろし +30°

// 首の調整用の値。書き込み直さずに、PC から変えて試す（決めた値は、上の定数に入れる）。
// - ゲイン: 首の JOINT_CMD の kp / kd が 0 より大きければ、その値を使う。0 なら上の定数。上限で切る
// - モード YAW_FF / IMU_LEAD: 値が TUNE_DEFAULT か、受けていなければ、YAW_VEL_FF / IMU_LEAD_MS
// 指令が途絶えたら、どれも定数の値に戻す（調整中の値で発振したまま保持しない）
constexpr float YAW_KP_MAX = 6000.0f;
constexpr float YAW_KD_MAX = 900.0f;
constexpr float PITCH_KP_MAX = 16.0f;
constexpr float PITCH_KD_MAX = 1.0f;
constexpr uint8_t TUNE_DEFAULT = 255;
constexpr uint8_t YAW_FF_MAX = 100;       // [%]
constexpr uint8_t IMU_LEAD_MAX_MS = 100;  // [ms]

// 車輪（DM2325、速度モード。beta の omni_drive）
constexpr double WHEEL_D = 0.075;  // [m] 車輪径（φ75）
constexpr double BODY_D = 0.328;   // [m] 車輪の接地点の配置径（= 2 × LEG_TILT_RADIUS、中間の車高。車高で ±2% 変わるのは無視）
constexpr float WHEEL_SIGN = 1.0f;  // beta は −1。gamma は 1:1 ギア 1 段でモータと車輪が逆回転するので +1（実機で確認）
constexpr float CHASSIS_ROT_SIGN = -1.0f;  // ミキサ（rabcl OmniDrive）へ渡す旋回 wz の符号。+1 だと、接地で wz +2.0 のとき胴体が右回りだった（首が +1.9 rad/s で視点を保った）ので反転（REP-103: 正 = 左回り）。並進は正しいので WHEEL_SIGN は触らない。ChassisWz()（胴体姿勢の積分）には掛けない。根本の原因は rabcl OmniDrive の式: 並進の項は車輪の正方向を時計回りの接線に取っているのに、旋回の項は全輪に +wz を足す（左回りを正にするなら −wz）
constexpr float CHASSIS_VEL_MAX = 1.0f;  // [m/s] ファーム側の並進の上限（vx と vy の合成の大きさ。操作の上限は PC 側の launch）
constexpr float CHASSIS_ROT_MAX = 3.0f;  // [rad/s]
constexpr float WHEEL_VEL_MAX = 30.0f;   // [rad/s] 車輪 1 つの指令の上限。DM2325（1:25）の定格 380 rpm = 39.8 rad/s の 75 %（販売店の仕様。公式の資料では未確認）。超えるときは並進分だけ縮める（旋回は視点保持の前提なので保つ）
// 車輪の加速の上限 [rad/s²]。車輪に送る直前で、4 輪をそろえて掛ける（rabcl WheelRamp）。0 にすると、なだらかにしない。
// 60 は、直進 0.6 m/s（車輪 11.3 rad/s）まで 0.19 s、無限回転（車輪 17.5 rad/s）まで 0.29 s。車体の並進で約 3 m/s²。
// 38 では、動き出しの車輪トルクは 0.80 → 0.76 Nm とほとんど下がらず、止まるまでが 0.2 s 延びて鈍く感じた
// モータ側の加速の頭打ち（実測で約 90 rad/s²）より緩くないと効かない。無限回転しながら並進すると、車輪の指令は
// 正弦波で動き、最大で（WHEEL_VEL_MAX − 旋回分）× SPIN_SPEED = 50 rad/s² 要る。これより小さくすると、進む向きが遅れる
constexpr float WHEEL_ACCEL_MAX = 60.0f;
constexpr float SPIN_SPEED = 4.0f;       // [rad/s] 無限回転の旋回（一定）。旋回分の車輪 17.5 rad/s、残りで並進は、どの向きでも 0.47 m/s まで。回転中は、この速さを Yaw の D 項の速度の目標に入れる（入れないと、視点が KD / KP × 4.0 = 0.8 rad ずれる）。突入のランプは入れない: 接地で突入したときの車輪トルクは最大 0.7 Nm で、定格 1.35 Nm に収まる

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
// 100 ms / acc 0 で 10 発/s。速度 3000 だと 171 カウントを約 57 ms で動いて約 40 ms 止まる（サーボ単体で追従を確認、行き過ぎ 22 カウント）。
// 金属パーツ版では、操作のステップを 1750 にして 1 セルを周期いっぱい（約 98 ms）かけて動かす。止まらずに回り、球が安定して出る
constexpr float FEED_CELLS = 8.0f;
constexpr float FEED_GEAR_RATIO = 3.0f;
constexpr float FEED_COUNTS_PER_CELL = 4096.0f / FEED_CELLS / FEED_GEAR_RATIO;
constexpr uint32_t FEED_PERIOD_MS = 100;          // [ms] 1 セルの最短間隔（押し続けたときの連射周期）
constexpr uint16_t FEED_STEP_SPEED = 1750;        // [count/s] L1 / ○ のステップ（ST3215 の GOAL_SPEED）。1 セルが周期とほぼ同じ約 98 ms。1500 は 114 ms で周期に追いつかず溜まる
constexpr uint16_t FEED_RECOVERY_SPEED = 3000;    // [count/s] ジャム復旧の戻し / 進め直しと起動時の位相合わせ（171 カウントを約 57 ms）
constexpr uint8_t FEED_ACC = 0;                   // 加速度（ST3215 の ACC。0 は加速制限なし）
constexpr uint32_t FEED_RESPONSE_TIMEOUT_MS = 10;  // [ms] サーボの応答待ち
constexpr uint32_t FEED_STATUS_PERIOD_MS = 100;   // [ms] 状態（残りステップ・負荷・電流・温度）の読み出し周期
constexpr uint32_t FEED_FAIL_LIMIT = 5;           // 連続でこれだけ応答が無ければ NOT_READY に戻して再接続
// 穴の位相: サーボの絶対角（位置モードで読む）が FEED_PHASE_OFFSET + k × FEED_COUNTS_PER_CELL のときホイールの穴がストッパーに合う。
// 試験ビルドで実測（t 0 → m 0 → 穴に手で合わせて r 56 2 を 3 点）。3D プリント版は 30、金属パーツ版は 125（1828 / 1490 / 1154 → 位相 120 / 125 / 130）。メカを組み替えたら測り直す
constexpr float FEED_PHASE_OFFSET = 125.0f;       // [count] 金属パーツ版の実測
// ジャム検知と自動復旧（docs/superpowers/specs/2026-11-21-feeder-jam-recovery-design.md）。
// 球ありの実測: 普段は負荷 −14 % 以下・0.44 A 以下、詰まると −100 %・3.5 A
constexpr int16_t FEED_JAM_LOAD = 800;              // [0.1 %] |負荷| がこれ以上で詰まり
constexpr int16_t FEED_JAM_CURRENT = 308;           // [6.5 mA] = 2.0 A
constexpr uint8_t FEED_JAM_READS = 1;               // 100 ms の読みで連続この回数（誤検知が出たら 2）
constexpr uint8_t FEED_QUEUE_LIMIT_CELLS = 2;       // |残り| がこれを超えたら同じ向きのステップを出さない
constexpr uint8_t FEED_RETRY_LIMIT = 3;             // 進め直しの失敗がこの回数で JAMMED
constexpr uint32_t FEED_RECOVERY_TIMEOUT_MS = 1000;  // [ms] 戻し・進め直しの移動の待ち
constexpr int16_t FEED_SETTLE_COUNTS = 20;          // [count] |残り| がこれ以下なら到達。静止時 ±5、球に押されていると 12〜17 残る

// IMU（BNO055、UART）。設計書は rabcl の docs/superpowers/specs/2026-10-24-bno055-uart-design.md
// 軸の入れ替えは BNO055 の AXIS_MAP で行い、出力をカメラ座標系（x 前、y 左、z 上）にする。
// 値は本番の取り付け向き（部品面が後ろ・USB-C が左）のもので、機体で確かめてある。
// 試験の向き（部品面が上・USB-C が右）は CONFIG 0x24 / SIGN 0x00
constexpr uint8_t IMU_AXIS_MAP_CONFIG = 0x18;   // X'←X, Y'←Z, Z'←Y。0x06 だと pitch が +90° になる
constexpr uint8_t IMU_AXIS_MAP_SIGN = 0x01;     // Z' だけ反転。0x07 だと水平面で 180° 回った座標になり、pitch とジャイロの符号が逆になる（機体で実測）
constexpr float IMU_PITCH_SIGN = 1.0f;          // BNO055 の pitch → REP-103（前が下がると正）。実測は、前を下げて +0.19 rad
constexpr float IMU_ROLL_SIGN = 1.0f;           // BNO055 の roll → REP-103（右が下がると正）。本番の向きの機体で確認（−1 では、左リーン −8.6° が +7.8° と出た）。試験の向きでは −1
// ジャイロ → 機体座標（x 前、y 左、z 上）。body[i] = IMU_GYRO_SIGN[i] * sample.gyro[IMU_GYRO_INDEX[i]]。
// 試験の向きの実測: 前を下げると gyro[0] が正、右を下げると gyro[1] が正、左回りで gyro[2] が正（BNO055 の X は左右軸、Y は前後軸）
// 本番の向きの機体では x（ロール）だけ逆だった（+1 では、左へ傾き始めるときに正と出た）
constexpr int IMU_GYRO_INDEX[3] = {1, 0, 2};
constexpr float IMU_GYRO_SIGN[3] = {-1.0f, 1.0f, 1.0f};
constexpr uint8_t IMU_OPERATION_MODE = 0x08;    // IMU（加速度 + ジャイロ、磁気なし）
constexpr bool IMU_USE_EXTERNAL_CRYSTAL = true;  // AE-BNO055-BO は XT1（FC-135 32.768 kHz）を XIN32/XOUT32 に実装（秋月の説明書の回路図）
constexpr uint32_t IMU_SAMPLE_PERIOD_MS = 10;   // 融合出力 100 Hz
// 胴体の向きを出すとき、IMU の向き（yaw / pitch）を、IMU の角速度 × この時間 だけ先へ進めてから使う [ms]。
// PC の側の記録では、IMU の値が関節角より約 43 ms 遅れていて、視点を動かすと Pitch の関節の目標が行き過ぎる。
// 台上の実測（2 rad/s で動かして止める）: 0 は Pitch が 0.05 rad 行き過ぎる。20 は行き過ぎなし。40 も行き過ぎないが、収まるのが遅い
constexpr float IMU_LEAD_MS = 20.0f;
constexpr uint32_t IMU_RESPONSE_TIMEOUT_MS = 20;
constexpr uint32_t IMU_BOOT_WAIT_MS = 700;      // 電源投入 / ソフトリセットから最初の要求まで
constexpr uint32_t IMU_CLOCK_SETTLE_MS = 20;
constexpr uint8_t IMU_MAX_CONSECUTIVE_ERRORS = 10;

// 指令途絶
constexpr float WATCHDOG_S = 0.5f;

// モータの電源断（P4 が生きたままフィードバックだけ止まった場合。本番は P4 も 24V で動くので、24V が切れると P4 ごと落ちる。
// USB をつないだ台上や、CAN の断線で通る）: フィードバックがこの時間止まったら
// 「電源が落ちた」とみなし、復電でフィードバックが戻るまで指令を送らない。脚は復帰時に現在角から（再イネーブルと同じ）
constexpr uint32_t FEEDBACK_TIMEOUT_MS = 200;

// SYSTEM の error_flags
constexpr uint32_t ERROR_LEG_TRIP_BIT = 0;   // bit0〜3 = 脚 FR, FL, BR, BL のトリップ
constexpr uint32_t ERROR_IMU_INVALID_BIT = 4;
constexpr uint32_t ERROR_CMD_LOST_BIT = 5;
constexpr uint32_t ERROR_MOTOR_POWER_BIT = 6;  // フィードバックのある DM モータすべてが途絶（24V 断）

}  // namespace robot

#endif  // GAMMA_TURRET_FW__ROBOT_HPP_
