# Yaw に速度のフィードフォワードと積分項を入れる Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 無限回転中の視点のずれ（0.52 rad）と、リーン中の Yaw の静止残差（0.021 rad）を消す。

**Architecture:** rabcl に `AnglePid`（角度の PID。速度の目標つき、積分は条件つき）を足し、gtest で確かめる。gamma_turret_fw は rabcl の submodule を進め、`BuildYaw` の計算を `PdGravityFf` から `AnglePid` に替える。速度の目標は、無限回転中だけ −旋回の指令。

**Tech Stack:** rabcl（C++17、gtest、`colcon test`）、gamma_turret_fw（pioarduino、ESP32-P4、env `stamp_p4`）

**Spec:** `docs/superpowers/specs/2026-12-06-yaw-velocity-ff-integral-design.md`

## Global Constraints

- 値: `YAW_KI` 10000、`YAW_I_MAX` 150、`YAW_I_ZONE` 0.2 rad、`YAW_I_DEADBAND` 0.003 rad、`YAW_I_VEL_MAX` 0.05 rad/s。`YAW_KP` 3000、`YAW_KD` 450、`YAW_OUTPUT_MAX` 800、`YAW_RAMP_RATE` 10 は変えない
- `PdGravityFf` は変えない（Pitch と、ほかの機体が使っている）
- rabcl に機体の値を入れない（値は fw の `robot.hpp` に置く）
- rabcl は LF、整形は `ament_uncrustify`（`colcon test` で検査される）。gamma_turret_fw は、ファイルごとの改行コードを保つ
- 定数は UPPER_SNAKE_CASE、関数は PascalCase、メンバ変数は末尾に `_`。名前空間の別名は使わない
- `pio run` は PowerShell から、1 つずつ
- コミットはリポジトリごとに、ユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し。コミットの前に、ステージした差分の個人情報の検査を行う
- fw の submodule は、push 済みの rabcl のコミットを指す（rabcl の push もユーザーの OK の後）

## Review Focus

- 速度の目標の符号: 胴体の向きの推定は `UpdateFromChassisRate(ChassisWz(cmd), dt)` で +wz に進む。首の目標はその逆に動くので、速度の目標は −`ChassisWz(cmd)`。逆だと、ずれが 2 倍（約 1.2 rad）になる
- 普通の旋回（無限回転でない）で、速度の目標が入らない。入ると、首が胴体と一緒に回らず、旋回のたびに首が引っ張られる
- 24V の入れ直しや、PC の指令が来ていない間に積もった積分が、再開の瞬間に出ない（キックの再発）。保留の間と、目標が無い間は `Reset()` する
- 視点を大きく振った直後や、出力が上限に張り付いている間に、積分が積もらない（行き過ぎの原因になる）。普通の速さで視点を動かしている間も同じ: D 項の遅れ（0.15 s × 速度）が誤差として出るので、速度の目標との差が大きい間は積もらせない
- `dt` が 0（最初の 1 回、保留明け）のとき、積分が進まず、NaN にならない

---

### Task 1: rabcl の `AnglePid`

**Files:**
- Create: `include/rabcl/controller/angle_pid.hpp`、`src/controller/angle_pid.cpp`、`test/test_angle_pid.cpp`（rabcl リポジトリ）
- Modify: `CMakeLists.txt`（`RABCL_SRCS` に `src/controller/angle_pid.cpp`、テストに `test_angle_pid` を足す。`test_leg_damper` の 2 行と同じ形）

**Interfaces:**
- Produces:

```cpp
namespace rabcl
{
struct AnglePidConfig
{
  float kp;                 // [出力 / rad]
  float ki;                 // [出力 / (rad·s)]
  float kd;                 // [出力 / (rad/s)]
  float output_max;         // 出力の絶対値の上限
  float integral_max;       // 積分の項（出力の単位）の絶対値の上限
  float integral_zone;      // [rad] 誤差の絶対値がこれより大きい間は、積分を進めない
  float integral_deadband;  // [rad] 誤差の絶対値がこれより小さい間は、積分を進めない
  float integral_vel_max;   // [rad/s] 実際の速度と速度の目標の差の絶対値がこれより大きい間は、積分を進めない
};

class AnglePid
{
public:
  explicit AnglePid(const AnglePidConfig & config);
  // 上限で切ったあとの出力を返す。dt [s] が 0 以下なら、積分を進めない
  float Calc(float pos_target, float vel_target, float pos_actual, float vel_actual, float dt);
  void Reset();  // 積分を 0 に戻す
  float integral() const {return integral_;}
};
}  // namespace rabcl
```

`Calc` の計算の順番（この順で書く）:

1. `err = Utils::WrapPi(pos_target - pos_actual)`
2. `pd = kp * err - kd * (vel_actual - vel_target)`
3. `dt > 0` かつ `integral_deadband <= |err| <= integral_zone` かつ `|vel_actual - vel_target| <= integral_vel_max` かつ `|pd + integral_| < output_max` のときだけ、`integral_ = clamp(integral_ + ki * err * dt, ±integral_max)`
4. `clamp(pd + integral_, ±output_max)` を返す

- [ ] **Step 1: 失敗するテストを書く**

`test/test_angle_pid.cpp`。フィクスチャの設定は `{100.0f, 200.0f, 10.0f, 1000.0f, 30.0f, 0.2f, 0.01f, 0.5f}`（kp, ki, kd, output_max, integral_max, integral_zone, integral_deadband, integral_vel_max）。

| テスト名 | 入力（target, vel_target, actual, vel, dt） | 期待 |
|---|---|---|
| `MatchesPdGravityFfWithoutIntegral` | (0.5, 0, 0, 1.0, 0.01)。誤差が zone の外 | `PdGravityFf(100, 10, 0, 1000).CalcAngular(0.5, 0, 1.0)` と同じ（40.0） |
| `VelocityTargetCancelsDamping` | (0, 2.0, 0, 2.0, 0.0) | 0.0。`vel_target` を 0 にすると −20.0 |
| `IntegralAccumulates` | (0.1, 0, 0, 0, 0.01) を 1 回 | 出力 10.2、`integral()` 0.2。10 回呼ぶと `integral()` 2.0 |
| `IntegralClampsAtMax` | (0.1, 0, 0, 0, 0.01) を 1000 回 | `integral()` 30.0、出力 40.0 |
| `NoIntegrationOutsideZone` | (0.3, 0, 0, 0, 0.01) を 10 回 | `integral()` 0.0 |
| `NoIntegrationInsideDeadband` | (0.005, 0, 0, 0, 0.01) を 10 回 | `integral()` 0.0 |
| `NoIntegrationWhileSaturated` | `output_max` を 5.0 にした設定で (0.1, 0, 0, 0, 0.01) を 10 回 | `integral()` 0.0、出力 5.0 |
| `IntegrationStopsWhenIntegralReachesOutputLimit` | `output_max` を 10.5 にした設定で (0.1, 0, 0, 0, 0.01) を 10 回。負の側も | `integral()` が 0.6 で止まり、出力 10.5（負の側は −0.6、−10.5） |
| `NoIntegrationWhileMovingRelativeToTarget` | (0.1, 0, 0, ±1.0, 0.01) を 10 回ずつ | `integral()` 0.0 |
| `IntegratesWhileTrackingMovingTarget` | (0.1, −4.0, 0, −4.0, 0.01)、続けて速度 −3.6 | `integral()` 0.2、0.4 |
| `IntegralHoldsWhenNotIntegrating` | 2.0 まで積もらせてから、不感帯の中、zone の外、動いている、の 3 通り | `integral()` は 2.0 のまま。出力に 2.0 が残る |
| `ResetClearsIntegral` | 積もらせてから `Reset()` | `integral()` 0.0 |
| `IntegralUnwindsWithOppositeError` | (0.1, …) を 10 回のあと (−0.1, …) を 10 回 | `integral()` が 0.0 に戻る（±1e-5） |
| `WrapsAcrossPi` | (3.1, 0, −3.1, 0, 0.0) | 負の出力。`100 * (6.2 − 2π)` = −8.32（±0.01） |
| `NonPositiveDtDoesNotIntegrate` | (0.1, 0, 0, 0, 0.0) と dt −1.0 | `integral()` 0.0、出力 10.0 |

数値の比較は、積み上げがあるものは `EXPECT_NEAR`（1e-4）、それ以外は `EXPECT_FLOAT_EQ`。

- [ ] **Step 2: ビルドして、テストが落ちることを見る**

Run（Dev Container）: `colcon build --packages-select rabcl`
Expected: `angle_pid.hpp` が無いので、コンパイルエラー

- [ ] **Step 3: `AnglePid` を実装する**

上の「計算の順番」のとおり。メンバは `config_` と `integral_`（初期値 0）。

- [ ] **Step 4: テストと整形の検査を通す**

Run: `colcon build --packages-select rabcl && colcon test --packages-select rabcl && colcon test-result --verbose`
Expected: 失敗 0（`test_angle_pid` の 15 個を含む。uncrustify も通る）

- [ ] **Step 5: 個人情報の検査をして、ユーザーに見せる。OK のあとにコミットして push する**

コミットメッセージ: `AnglePid を追加（速度の目標つきの角度の PID。積分は条件つき）`

### Task 2: gamma_turret_fw を `AnglePid` に替える

**Files:**
- Modify: `components/rabcl`（submodule を Task 1 のコミットへ）
- Modify: `src/robot.hpp`（定数を足す）
- Modify: `src/control.hpp`（`yaw_pd_` を `rabcl::AnglePid yaw_pid_` に。include とファイル先頭の説明も）
- Modify: `src/control.cpp`（コンストラクタ、`BuildYaw`）
- Modify: `README.md`（首の動きの箇条書きに、無限回転中の速度の目標と積分項を 1 行）

**Interfaces:**
- Consumes: Task 1 の `rabcl::AnglePid`、`rabcl::AnglePidConfig`

- [ ] **Step 1: submodule を進める**

`components/rabcl` を Task 1 のコミットにする。`git -C components/rabcl log --oneline -1` で確かめる。

- [ ] **Step 2: `robot.hpp` に定数を足す**

`YAW_KD` の下に、設計書の表の値と根拠をコメントで書く。

```cpp
constexpr float YAW_KI = 10000.0f;        // [指令値 / (rad·s)]
constexpr float YAW_I_MAX = 150.0f;       // [指令値] 積分の項の上限（1.5 A）
constexpr float YAW_I_ZONE = 0.2f;        // [rad]
constexpr float YAW_I_DEADBAND = 0.003f;  // [rad]
constexpr float YAW_I_VEL_MAX = 0.05f;    // [rad/s]
```

`YAW_GRAVITY_FF` は、ほかで使っていなければ消す（`grep` で確かめる）。

- [ ] **Step 3: `BuildYaw` を替える**

- コンストラクタ: `yaw_pid_(rabcl::AnglePidConfig{YAW_KP, YAW_KI, YAW_KD, YAW_OUTPUT_MAX, YAW_I_MAX, YAW_I_ZONE, YAW_I_DEADBAND, YAW_I_VEL_MAX})`
- ランプを現在角に置き直している分岐（保留の間、保留明けの 1 回、目標が無い間）で、`yaw_pid_.Reset()` も呼ぶ。フィードバックが無い / 古いときの早い `return` の前でも呼ぶ
- 速度の目標: `cmd.infinite_rotation && cmd.wheels_powered` のとき `-ChassisWz(cmd)`、それ以外は 0（`ChassisWz` は、指令が途絶えていれば 0 を返す）
- 出力: `yaw_pid_.Calc(target, vel_target, state.info.position_, state.info.velocity_, dt)`。`dt` は、ランプに使っているもの（0〜`MAX_DT_S` に切ってある）をそのまま渡す

- [ ] **Step 4: ビルドする**

Run（PowerShell）: `pio run -e stamp_p4`
Expected: `SUCCESS`。`leg_friction_test` と `st3215_test` も、それぞれ `pio run -e <名前>` で `SUCCESS`（1 つずつ）

- [ ] **Step 5: 差分を読み直す**

Review Focus の 5 つを、差分の上で 1 つずつ確かめる（符号、無限回転のときだけ、`Reset()` の場所、`dt`）。

- [ ] **Step 6: 個人情報の検査をして、ユーザーに見せる。OK のあとにコミットする**

コミットメッセージ: `Yaw に無限回転中の速度の目標と積分項を入れる`

### Task 3: 台の上で確かめて記録する（機体を動かせるとき）

**Files:**
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（追記を足す）

- [ ] **Step 1: 焼く**

24V を切って USB を挿し、`pio run -e stamp_p4 --target upload --upload-port <ポート>`。USB を抜いて 24V を入れる。

- [ ] **Step 2: 設計書の「台の上」の 5 つを確かめる**

| 確認 | 合格 |
|---|---|
| 止まって狙う、マウスで視点を振る | 発振しない。止まったあと 10 秒、ゆっくり行ったり来たりしない（Yaw の角度の振れが 0.005 rad 以下） |
| 視点を 0.5 rad/s ほどで 1 秒動かして止める（いまの fw でも同じ動きを記録して比べる） | 止まったあとの行き過ぎが、いまの fw より大きくならない |
| 無限回転を入れる（安定化あり） | 発振しない。視点が 0.6 rad ほどずれて止まる（台の上では正しい） |
| 24V を 3 回入れ直す | Yaw が現れた最初の effort が ±0.1 A 以内（キックが無い） |
| 安定化を切って無限回転 | 首が回り続け、目標角と実際の角度の差が、いまの fw の 0.6 rad より小さい |

行ったり来たりが出たら、`YAW_I_DEADBAND` を 0.006、`YAW_KI` を 5000 の順に試す。変えた値と理由を追記に書く。

- [ ] **Step 3: Pi の bag から数字を取り、チェックリストに追記する**

書くこと: fw のコミット、bag の名前、5 つの確認の数字、変えた値。接地の確認（無限回転の前 / 中 / 後の視点のずれ 0.05 rad 以下、リーン中の静止残差、無限回転の入りの視点の振れと Yaw の張り付きの時間）は、走らせられる場所でやる、と書いておく。

- [ ] **Step 4: 個人情報の検査をして、ユーザーに見せる。OK のあとにコミットする**
