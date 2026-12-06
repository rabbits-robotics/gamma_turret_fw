# 脚の摩擦分を、動いている向きに足す Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 脚の摩擦分のフィードフォワードを、「目標へ戻す向き」から「動いている向き」に変え、量を 0.08 Nm にする。

**Architecture:** rabcl の `LegDamper` の設定と計算を変え、gtest で確かめる。rabbits_sim は設定を作る 1 行を合わせる。gamma_turret_fw は rabcl の submodule を進め、`robot.hpp` の定数と `control.cpp` の設定を合わせる。リポジトリは 3 つで、rabcl → rabbits_sim → gamma_turret_fw の順に進める（fw の submodule は、push 済みの rabcl のコミットを指す必要がある）。

**Tech Stack:** rabcl（C++17、gtest、`colcon test`）、rabbits_sim（ROS 2 Jazzy）、gamma_turret_fw（pioarduino、ESP32-P4）

**Spec:** `docs/superpowers/specs/2026-12-06-leg-friction-velocity-design.md`

## Global Constraints

- 値: `LEG_FRICTION_FF` 0.08 Nm、`LEG_FRICTION_DEAD` 0.05 rad/s、`LEG_FRICTION_FULL` 0.25 rad/s、`LEG_VELOCITY_TAU` 0.02 s。kp 5.0 と kd 0.3 は変えない
- rabcl に機体の値を入れない（値は fw の `robot.hpp` に置く）
- rabcl と rabbits_sim は LF、整形は `ament_uncrustify`（`colcon test` で検査される）。gamma_turret_fw は、ファイルごとの改行コードを保つ
- 定数は UPPER_SNAKE_CASE、関数は PascalCase、メンバ変数は末尾に `_`
- `pio run` は PowerShell から、1 つずつ
- コミットはリポジトリごとに、ユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し。コミットの前に、ステージした差分の個人情報の検査を行う

## Review Focus

- 摩擦分の符号: 速度と同じ向き。逆だと摩擦を増やすことになる
- 止まっているときの速度の読み（−0.007 rad/s）で、摩擦分が出ない
- `friction_full` が `friction_dead` 以下のとき、0 で割らない
- `dt` が 0 のとき（最初の呼び出し）、速度のならしで 0 割りや NaN が出ない
- 再イネーブルの `Reset` で、ならした速度が残らない
- rabbits_sim の設定の並びがずれて、ランプの速さが別の値にならない
- submodule を進めて入る ST3215 の応答の ID の確認で、装填が止まらない（サーボの ID と、fw が渡している ID が合っていること）

---

### Task 1: rabcl の `LegDamper`

**Files:**
- Modify: `include/rabcl/controller/leg_damper.hpp`
- Modify: `src/controller/leg_damper.cpp`
- Modify: `test/test_leg_damper.cpp`

**Interfaces:**
- Produces: `struct LegDamperConfig { float kp; float kd; float friction_ff; float friction_dead; float friction_full; float velocity_tau; float ramp_rate; };`、`MitCommand LegDamper::Update(float target, float angle, float vel, float dt, float load_torque)`（引数は今と同じ）

- [ ] **Step 1: テストを書き換える**

既定の設定は `LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.0f, 0.5f}`（ならし無し）。目標へ戻す向きを確かめている 3 つ（`FrictionFfSaturatesOutsideBand`、`FrictionFfIsLinearInsideBand`、`FrictionFfWithZeroBandFallsBackToSign`）を消し、次を足す。荷重分は 0.5。

```cpp
TEST_F(LegDamperTest, FrictionFfFollowsVelocityDirection)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 1.0f, 0.01f, 0.5f).tff, 0.75f);   // 速度が正 → +0.25
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, -1.0f, 0.01f, 0.5f).tff, 0.25f);  // 速度が負 → −0.25
}

TEST_F(LegDamperTest, FrictionFfIsZeroInsideDeadband)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.0f, 0.01f, 0.5f).tff, 0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, -0.007f, 0.01f, 0.5f).tff, 0.5f);  // 止まっているときの読み
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.05f, 0.01f, 0.5f).tff, 0.5f);    // 不感帯の縁
}

TEST_F(LegDamperTest, FrictionFfIsLinearBetweenDeadAndFull)
{
  damper_.Reset(0.5f);
  EXPECT_NEAR(damper_.Update(0.5f, 0.5f, 0.15f, 0.01f, 0.5f).tff, 0.625f, 1e-6f);   // 中間 → +0.125
  EXPECT_NEAR(damper_.Update(0.5f, 0.5f, -0.15f, 0.01f, 0.5f).tff, 0.375f, 1e-6f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.5f, 0.25f, 0.01f, 0.5f).tff, 0.75f);       // friction_full の縁
}

TEST_F(LegDamperTest, FrictionFfIgnoresPositionError)
{
  damper_.Reset(0.5f);
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.4f, 0.0f, 0.01f, 0.5f).tff, 0.5f);  // 差があっても、止まっていれば 0
  EXPECT_FLOAT_EQ(damper_.Update(0.5f, 0.6f, 0.0f, 0.01f, 0.5f).tff, 0.5f);
}

TEST_F(LegDamperTest, VelocityIsSmoothed)
{
  // 時定数 0.02 s、周期 0.004 s → 1 回で 1 / 6 ずつ追いつく
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.02f, 0.5f}};
  d.Reset(0.5f);
  // 1 回目: 0 + (1 − 0) / 6 = 0.1667 → s = (0.1667 − 0.05) / 0.2 = 0.5833
  EXPECT_NEAR(d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f).tff, 0.25f * 0.58333f, 1e-4f);
  for (int i = 0; i < 100; ++i) {
    d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f);
  }
  EXPECT_NEAR(d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f).tff, 0.25f, 1e-4f);  // 追いつく
}

TEST_F(LegDamperTest, ResetClearsSmoothedVelocity)
{
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.25f, 0.02f, 0.5f}};
  d.Reset(0.5f);
  for (int i = 0; i < 100; ++i) {
    d.Update(0.5f, 0.5f, 1.0f, 0.004f, 0.0f);
  }
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.0f, 0.004f, 0.0f).tff, 0.0f);
}

TEST_F(LegDamperTest, FullNotAboveDeadGivesStepWithoutNan)
{
  LegDamper d{LegDamperConfig{1.0f, 0.1f, 0.25f, 0.05f, 0.05f, 0.0f, 0.5f}};
  d.Reset(0.5f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.05f, 0.01f, 0.0f).tff, 0.0f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, 0.06f, 0.01f, 0.0f).tff, 0.25f);
  EXPECT_FLOAT_EQ(d.Update(0.5f, 0.5f, -0.06f, 0.01f, 0.0f).tff, -0.25f);
}
```

残すテスト（`ZeroFrictionFfAndZeroBandGiveNoNan`、`GainsPassThrough` など）は、設定の並びだけを新しい形に合わせる。`ZeroFrictionFfAndZeroBandGiveNoNan` は名前を `ZeroFrictionFfGivesNoNan` にする。

- [ ] **Step 2: テストが失敗することを確かめる**

Run（Dev Container `ws_dev`、`rabbits_ws` で）: `colcon build --packages-select rabcl`
Expected: `LegDamperConfig` の初期化子の数が合わず、コンパイルエラー

- [ ] **Step 3: `LegDamperConfig` と `LegDamper` を書き換える**

- 設定は Interfaces の並び。コメントに、摩擦分は「脚が動いている向き」に足すことと、打ち消しすぎると脚が勝手に動き続けることを書く
- `LegDamper` に、ならした速度のメンバを足す。`Update` の頭で `velocity_tau > 0` かつ `dt > 0` なら `v += (vel − v) × dt / (velocity_tau + dt)`、そうでなければ `v = vel`
- 摩擦分 = `friction_ff` × s(v)。s は、|v| ≤ `friction_dead` で 0、`friction_full` ≤ `friction_dead` なら符号だけ、それ以外は `min((|v| − dead) / (full − dead), 1)` に符号
- `(void)vel;` と、目標との差から摩擦分を作る部分を消す

- [ ] **Step 4: テストが通ることを確かめる**

Run: `colcon build --packages-select rabcl && colcon test --packages-select rabcl && colcon test-result --test-result-base build/rabcl`
Expected: 失敗 0（整形の検査を含む）

- [ ] **Step 5: 差分をユーザーに見せ、OK をもらってからコミットして push**

メッセージ: `LegDamper の摩擦分を、脚が動いている向きに足す形に変える`

---

### Task 2: rabbits_sim を新しい設定に合わせる

**Files:**
- Modify: `src/gamma_model.cpp`（`LegConfig` の 1 行）

- [ ] **Step 1: 設定を作る行を直す**

`return {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, c.leg_ramp_rate};`（kp、kd、摩擦分の 4 つは 0。ランプだけを使う）

- [ ] **Step 2: ビルドとテスト**

Run: `colcon build --packages-select rabbits_sim && colcon test --packages-select rabbits_sim && colcon test-result --test-result-base build/rabbits_sim`
Expected: 失敗 0

- [ ] **Step 3: 差分をユーザーに見せ、OK をもらってからコミットして push**

メッセージ: `LegDamper の設定の並びの変更に合わせる`

---

### Task 3: gamma_turret_fw

**Files:**
- Modify: `components/rabcl`（submodule を、Task 1 で push したコミットへ進める）
- Modify: `src/robot.hpp`（脚の定数）
- Modify: `src/control.cpp`（`LEG_CONFIG`）
- Modify: `README.md`（設計方針の、脚のフィードフォワードの説明）

**Interfaces:**
- Consumes: Task 1 の `LegDamperConfig`
- Produces: `robot::LEG_FRICTION_FF`（0.08）、`robot::LEG_FRICTION_DEAD`（0.05）、`robot::LEG_FRICTION_FULL`（0.25）、`robot::LEG_VELOCITY_TAU`（0.02）

- [ ] **Step 1: submodule を進める**

`git -C components/rabcl fetch && git -C components/rabcl checkout <Task 1 のコミット>`。間に入るコミットの一覧を控える。

- [ ] **Step 2: 定数と設定**

`robot.hpp`: `LEG_FRICTION_FF` を 0.08 にし、`LEG_FRICTION_BAND` を消して、`LEG_FRICTION_DEAD`、`LEG_FRICTION_FULL`、`LEG_VELOCITY_TAU` を足す。コメントに、測った値（設計書の表の根拠）を書く。
`control.cpp`: `LEG_CONFIG = {LEG_KP, LEG_KD, LEG_FRICTION_FF, LEG_FRICTION_DEAD, LEG_FRICTION_FULL, LEG_VELOCITY_TAU, LEG_RAMP_RATE}`。

- [ ] **Step 3: README**

設計方針の「脚は MIT モードの弱い kp / kd に、荷重分と摩擦分のフィードフォワードを足して支える」に、摩擦分は脚が動いている向きに足すことを書き足す。

- [ ] **Step 4: ビルド**

Run（PowerShell、1 つずつ）: `pio run -e stamp_p4`、`pio run -e leg_friction_test`、`pio run -e st3215_test`
Expected: 3 つとも `[SUCCESS]`、警告 0

- [ ] **Step 5: 差分をユーザーに見せ、OK をもらってからコミット**

設計書、計画、コード、README、submodule を 1 つのコミットにする。メッセージ: `脚の摩擦分を、動いている向きに足す（0.08 Nm）`

---

### Task 4: 台上で確かめて記録する

**Files:**
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（末尾に追記）

- [ ] **Step 1: 焼く**（USB-C だけで焼き、抜いてから Pi と 24V を入れる）

- [ ] **Step 2: 空中**

しゃがみ、立ち、左右のリーンを数回。脚を手で押して離す。手で弾く。装填を 1 回動かす。
Expected: 設計書の「確認」の台上の 5 項目

- [ ] **Step 3: 接地（立たせるだけ）**

機体を床に置いて立たせ、30 秒静止。
Expected: 4 脚の目標角と現在角の差が 0.05 rad 以下

- [ ] **Step 4: 値を読む**

Pi の bag から、空中の動作中と静止、接地の静止について、脚ごとの目標角と現在角の差、トルクを出す。変える前（追記 16・19 の値）と並べる。

- [ ] **Step 5: 記録**

チェックリストの末尾に追記として、fw のコミット、確認の結果、位置のずれ、4 脚のトルクの偏りを書く。

- [ ] **Step 6: 追記をユーザーに見せ、OK をもらってからコミットして push**

メッセージ: `台上の結果: 脚の摩擦分を動いている向きに足した確認`
