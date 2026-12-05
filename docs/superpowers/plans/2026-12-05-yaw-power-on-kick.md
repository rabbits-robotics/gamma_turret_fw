# 24V 投入直後の Yaw のキック Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 24V を入れた直後、Yaw のフィードバックが 3 枚来るまでトルクを出さず、最初のフレームの角度（raw 0）にランプが合うことで起きる ±8 A のキックを無くす。

**Architecture:** 変更は gamma_turret_fw の `Controller` だけ。関節の状態に「最初 / 途絶からの復帰から数えたフィードバックの枚数」を足し、`BuildYaw` がその枚数で保留を判定する。Yaw の `reanchor` フラグはこの判定に置き換える。rabcl は触らない。単体テストが無いので、確認は `pio run` と、焼いて台上での 24V の入れ直し。

**Tech Stack:** pioarduino（`pio run`、既定の環境 `stamp_p4`）、ESP32-P4、rabcl（submodule、変更なし）

**Spec:** `docs/superpowers/specs/2026-12-05-yaw-power-on-kick-design.md`

## Global Constraints

- 起動に待ちを入れない。保留は Yaw のフレーム 3 枚（1 ms ごと）だけ
- 脚の `reanchor` と、スケジューラの `rx == 0` の判定（`can_sched.cpp`）は触らない
- 定数は UPPER_SNAKE_CASE。メンバ変数は末尾に `_`。include は外部 `<>`、自リポジトリ `""`
- `pio run` は PowerShell から。2 つのビルドを同時に走らせない
- コミットはユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し。fw_ws のファイルは CRLF（`git -c core.safecrlf=false commit`）
- コミットの前に、ステージした差分の個人情報の検査を行う

## Review Focus

- P4 が生きたままの復帰: 枚数は `rx == 0` のときだけでなく、`stale` からの復帰でも 1 に戻る
- 保留が明けた最初の 1 回で、ランプをもう一度現在角に合わせてからトルクを出す（保留中に最後に合わせた角度が悪いフレームでも残らない）
- PC から目標が来ていない間（`!cmd.yaw_cmd_present`）の動きは、保留の前後で今までと同じ（状態読み出しだけ、ランプは現在角）
- 保留中に LK が黙った場合: 200 ms で `stale` になり、`BuildYaw` は false を返す。復帰で枚数は 1 に戻る（保留が明けないまま固まらない）
- 枚数のカウンタがあふれない（500 Hz で 99 日。上限で止める）

---

### Task 1: 最初 / 復帰から 3 枚はトルクを出さない

**Files:**
- Modify: `src/robot.hpp`（`YAW_RAMP_RATE` の直後に定数を足す）
- Modify: `src/control.hpp`（`JointState` に枚数、`Controller` に保留中のフラグ）
- Modify: `src/control.cpp`（`SetFeedback` と `BuildYaw`）
- Modify: `README.md`（「起動と復電で待たない、勝手に動かない」の 3 つ目の項目）

**Interfaces:**
- Produces: `constexpr uint32_t YAW_SETTLE_FRAMES = 3;`（robot.hpp）、`JointState::fresh_rx`（`uint32_t`）、`Controller::yaw_settling_`（`bool`）

- [ ] **Step 1: 定数（`src/robot.hpp`）**

`YAW_RAMP_RATE` の直後に:
```cpp
// 最初 / 途絶からの復帰から、このフレーム数のフィードバックが来るまで Yaw のトルクを出さない。
// 24V 投入直後の最初のフレームの角度が raw 0（−YAW_ZERO_OFFSET）で、ランプがそこに合って ±8 A のキックが出たため
constexpr uint32_t YAW_SETTLE_FRAMES = 3;
```

- [ ] **Step 2: 状態（`src/control.hpp`）**

- `JointState` の `rx` の次に `uint32_t fresh_rx = 0;`。コメントは「最初 / 途絶からの復帰から数えたフィードバックの枚数（首 Yaw の保留の判定に使う）」
- `JointState::reanchor` のコメントから首 Yaw の説明を外す（脚だけが使う）
- `yaw_last_us_` の次に `bool yaw_settling_ = true;`。コメントは「首 Yaw が保留中だった（明けた最初の 1 回でランプを合わせ直す。BuildYaw だけが触る）」

- [ ] **Step 3: 枚数を数える（`src/control.cpp` `SetFeedback`）**

- `js.rx = js.rx + 1;` の次で、`first_or_resumed` なら `js.fresh_rx = 1`、そうでなければ `UINT32_MAX` 未満のときだけ 1 増やす
- `if (joint == robot::YAW && first_or_resumed) { js.reanchor = true; }` の 3 行を消す

- [ ] **Step 4: 保留（`src/control.cpp` `BuildYaw`）**

- 先頭の `joints_[robot::YAW].reanchor = false;` を消す
- `rx == 0 || stale` の return の次で `const bool settling = state.fresh_rx < robot::YAW_SETTLE_FRAMES;`
- ランプを現在角に置く条件を `settling || yaw_settling_ || !cmd.yaw_cmd_present` にし、そのあとで `yaw_settling_ = settling;`
- 状態読み出しだけを送って return する条件を `settling || !cmd.yaw_cmd_present` にする
- 2 つのコメントを、保留のことが分かるように直す（「起動時 / 復電時は最初の YAW_SETTLE_FRAMES 枚」）

- [ ] **Step 5: README**

「起動と復電で待たない、勝手に動かない」の 3 つ目の項目を、次の文に置き換える:
```markdown
- 首は PC から最初の目標が来るまでトルクを出さない。首 Yaw は、電源が入ってから最初のフィードバック 3 枚が来るまでもトルクを出さない（最初のフレームの角度が当てにならない）
```

- [ ] **Step 6: ビルド**

Run（PowerShell、`fw_ws/gamma_turret_fw` で）: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run`
Expected: `[SUCCESS]`、警告が増えていない

- [ ] **Step 7: 差分をユーザーに見せ、OK をもらってからコミット**

設計書、計画、コードを 1 つのコミットにする。メッセージ: `24V 投入直後の Yaw のキックを止める（最初の 3 フレームはトルクを出さない）`

---

### Task 2: 台上で確認して記録する

**Files:**
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（末尾に追記 20）

- [ ] **Step 1: 焼く**

ユーザーが USB-C をつなぐ。Run: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run --target upload --upload-port <ポート>`。終わったら USB-C を抜く（挿したまま 24V を切ると DAMIAO がラッチする）。

- [ ] **Step 2: 正面付近で 24V を 5 回入れ直す**

Pi の `gamma_launch.service` と `gamma_record.service` が動いたまま、砲身を正面付近に置いて、24V を切 → 入を 5 回（毎回 5 s 以上あける）。各回の時刻を控える。

- [ ] **Step 3: 0.5 rad 回した位置で 1 回**

24V を切り、砲身を手で 0.5 rad ほど回して、24V を入れる。

- [ ] **Step 4: 値を読む**

gamma_record の bag（または Pi 上の `ros2 topic echo --csv /joint_states`）から、`yaw_joint` の position と effort（単位 A）を、Yaw が現れてから 1 s のあいだ取り出す。列は関節名で引く。

Expected:
- Step 2 の 5 回とも、effort の絶対値が 8 に張り付かず、position の振れが 0.05 rad 未満
- Step 3 は、回した位置から正面へ一方向に寄る（逆向きに振れない）
- 4 脚が 0.35〜0.40 s、Pitch が 0.15 s、Yaw が 0.66 s 前後で現れる（追記 19 と同じ）

- [ ] **Step 5: 記録**

`docs/2026-10-25-control-bringup-checklist.md` の末尾に「追記 20」として、fw のコミット、6 回の effort の最大と position の振れ、立ち上がりの時間を書く。キックが残った場合は、残った回の最初の数フレームの角度を書き、設計書の案 C（続けて受けた 2 フレームの角度が近いときだけ合わせる）に切り替えるかをユーザーに聞く。

- [ ] **Step 6: 追記をユーザーに見せ、OK をもらってからコミット**

メッセージ: `台上の結果（追記 20）: 24V 投入直後の Yaw のキックが無いことを確認`
