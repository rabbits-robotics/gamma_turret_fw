# リーンのトグル化と片側下げ 実装計画

> **For agentic workers:** REQUIRED SUB-SKILL: superpowers:executing-plans（インラインで実施）。

**Goal:** リーンをトグルにし、しゃがみ中は解除。rabcl の BodyPosture を片側下げにして通常の車高を 0.75 に上げる。

**Architecture:** rabcl（共用部品）→ rabbits_interface（PC 側の操作）→ gamma_turret_fw（submodule を進めて焼く）。rabbits_sim の偽ファームは rabcl を共用するので数値のテストだけ合わせる。

**Tech Stack:** C++17 / rclcpp / gtest / colcon（Docker ws_dev）、pioarduino（PowerShell）。

**Spec:** `fw_ws/gamma_turret_fw/docs/superpowers/specs/2026-11-30-lean-toggle-design.md`

## Global Constraints

- 定数は UPPER_SNAKE_CASE。include は外部 `<>`、自リポジトリ `""`、グループを空行で分ける
- RED を見てから GREEN。コミットはユーザーの承認後、1 行の日本語、Co-Authored-By なし
- 実機で未確認のものはコミットしない（ここでは sim とユニットテストで確認してから push、実機は空中で確認）

## Review Focus

- Q と E を同じフレームで同時に押した瞬間 → 状態を変えない
- Shift を押したまま Q を押す → リーンは入らない
- 途絶後に入力が戻ったとき、戻った最初のフレームで Q が押されたままなら立ち上がりと見なさない（前フレーム = 全部離した扱いなので入る。これは許容: 押しているのは操作者）
- 車高 0.75・roll 0.15 で下がる側は drop_min でクランプ（0.13 mm）、高い側は動かない
- gamepad の `lean_*_button` が −1（無し）のときは何もしない

---

### Task 1: rabcl BodyPosture を片側下げに

**Files:** Modify `rabbits_ws/src/rabcl/src/controller/body_posture.cpp`, `include/rabcl/controller/body_posture.hpp`（コメント）, Test `test/test_body_posture.cpp`

- [ ] RED: `RollPositiveLowersRightSide` を h 0.75 / roll 0.1 → FR 0.080524, FL 0.103718, BR 0.080524, BL 0.103718 に。`PitchPositiveLowersFront` → 前 0.080524、後 0.103718。`YawOffset*` も同様。追加 `HighSideStaysAtBase`（roll ±0.1 で高い側 = base）、`LeanAtDefaultHeightClampsAtDropMin`（h 0.75 / roll 0.15 → 右 = DROP_MIN、左 = base）
- [ ] 実行して失敗を見る（ws_dev: `colcon test --packages-select rabcl`）
- [ ] GREEN: `Solve` で `max_delta` を求めて `drop = base + (delta − max_delta)`
- [ ] rabbits_sim `test_gamma_model` を実行、同じ数値に直す
- [ ] 承認後コミット: rabcl「BodyPosture の傾きを片側下げにする（しゃがみとリーンで可動域を共用）」

### Task 2: rabbits_interface のトグル

**Files:** Modify `src/game_client_node.cpp`, `include/.../game_client_node.hpp`, `src/gamepad_node.cpp`, `include/.../gamepad_node.hpp`, `launch/*.py`（0.75）, Test `test/test_game_client.cpp`, `test/test_gamepad.cpp`

**Interfaces:** 両ノードに `LeanToggle` 相当の状態（`int lean_ = 0` : −1 左 / 0 無し / +1 右、`bool prev_left_`, `prev_right_`）。共通化は `reference_builder.hpp` に `struct LeanToggle { int Update(bool left, bool right, bool squat); void Reset(); }` を置く（ヘッダのみ、テストは game_client / gamepad 経由）

- [ ] RED（game_client）: QPressToggleLeanLeftOn、QAgainTurnsOff、EWhileLeftSwitchesRight、HoldingQKeepsState、BothPressedSameFrameIgnored、ShiftClearsLean（Shift 中 roll 0、離しても 0）、ShiftThenQDoesNotLean、RebootClearsLean、TimeoutClearsLean、DefaultHeightIs075
- [ ] RED（gamepad）: 同じ内容を背面ボタン / □ で。lean ボタン −1 なら何も起きない
- [ ] GREEN
- [ ] launch の既定 0.75、README
- [ ] 承認後コミット: 「リーンをトグルにし、しゃがみで解除。通常の車高を 0.75 に」

### Task 3: gamma_turret_fw

- [ ] submodule rabcl を Task 1 のコミットへ。`pio run`（PowerShell、1 つずつ）
- [ ] 設計書 4.2 / 4.3、README の車高調整の行
- [ ] 承認後コミット、焼く（USB-C）

### Task 4: sim で確認（この PC）→ Pi で pull・ビルド → 空中で確認
