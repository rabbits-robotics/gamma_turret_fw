# 摩擦の補償を手で確かめるモード Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 試験モード `leg_friction_test` に、脚の重さだけを支えた状態で摩擦の補償を入 / 切できるコマンド `c` を足し、手で動かして違いを確かめる。

**Architecture:** 変更は `src/leg_friction_test.cpp` だけ。脚の状態に「補償の設定」と「ならした速度」を足し、送信のコールバック（各脚 250 Hz）で、フィードフォワード = 重さの分 + 摩擦の補償を計算する。コンソール側は、入 / 切の切り替え、LED、CSV、止める条件を受け持つ。

**Tech Stack:** pioarduino（`pio run -e leg_friction_test`）、ESP32-P4、rabcl_esp32 の `DebugLed`

**Spec:** `docs/superpowers/specs/2026-12-06-leg-friction-feel-design.md`

## Global Constraints

- 通常のビルド（`stamp_p4`）と `st3215_test` は変えない
- 引数の範囲: `fc` 0〜0.30 Nm、`grav` −0.6〜0 Nm（既定 −0.28）、`dead` 0〜1 rad/s（既定 0.05）、`full` は dead + 0.01 以上 5 以下（既定 0.25）、`mask` 1〜15（既定 15）
- フィードフォワードの合計は ±0.8 Nm に丸める。バネは 0、ダンパは 0.02 Nm·s/rad
- 速度のならしは時定数 20 ms の一次遅れ（周期 4 ms なので係数 4 / (20 + 4)）
- 速度の絶対値が 8 rad/s を超えたら、すぐにディセーブルする
- どの終わり方でも、最後に 4 本ともディセーブルし、LED3 を消す
- 定数は UPPER_SNAKE_CASE、関数は PascalCase
- コミットはユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し

## Review Focus

- 補償の向き: 速度と同じ向きにトルクを足す（摩擦は動きに逆らうので、打ち消すには動きの向き）
- 補償が切のとき、フィードフォワードは重さの分だけになる。入 / 切の切り替えで、重さの分は変わらない
- 止まっているときの速度の読み（−0.007 rad/s）で補償が入らない（不感帯の中）
- grav を 0.5 秒かけて入れる。イネーブルの直後に脚が跳ねない
- 測定のコマンド `g` の動きを変えない（補償の設定は `c` の間だけ有効で、終わったら消す）
- 送信のコールバックの中で重い計算をしない（掛け算と比較だけ）

---

### Task 1: コマンド `c` を足す

**Files:**
- Modify: `src/leg_friction_test.cpp`
- Modify: `README.md`（「脚の摩擦の試験モード」の表に 1 行）

**Interfaces:**
- Produces: コマンド `c <fc> [grav] [dead] [full] [mask]`。CSV の段階 10（補償 切）/ 11（補償 入）

- [ ] **Step 1: 脚の状態と、送信での計算**

`Leg` に、補償の大きさ（0 なら補償なし）、不感帯、比例の終わりの速度、ならした速度を足す。`OnSlot` で MIT 指令を作るとき、補償の大きさが 0 でなければ、ならした速度を更新し、`tff + 補償 × s(v)` を ±0.8 Nm に丸めて送る。ならした速度は `OnSlot` だけが書く。

- [ ] **Step 2: `void CmdFeel(float fc, float grav, float dead, float full, unsigned mask)`**

1. 引数を範囲に丸める
2. `EnableLegs()`。選んだ脚の kd を 0.02 にし、0.5 秒かけて tff を 0 から grav へ動かす
3. 10 ms ごとに回す: 止める条件（測定と同じ + 速度 8 rad/s 超）、キー（`q` で終わり、それ以外で入 / 切を切り替えて状態を表示し、LED3 を合わせる）、CSV を 1 行
4. 終わったら、補償の設定を消し、LED3 を消し、`DisableLegs()`。行数、時間、切り替えた回数を表示する

LED3 は `rabcl_esp32::DebugLed`（`board::DEBUG_LED3_PIN`、吸い込み）を `app_main` で起動して使う。

- [ ] **Step 3: `Dispatch` と `PrintHelp`**

`c` の引数は `sscanf` の `%f %f %f %f %ld`。`fc` が無ければ使い方を表示する。

- [ ] **Step 4: README**

「脚の摩擦の試験モード」の表に `c` の行を足す。

- [ ] **Step 5: ビルド**

Run（PowerShell、1 つずつ）: `pio run -e leg_friction_test`、`pio run -e stamp_p4`、`pio run -e st3215_test`
Expected: 3 つとも `[SUCCESS]`、警告 0

---

### Task 2: 台上で確かめる

- [ ] **Step 1: 焼く**（24V を入れてから USB-C。`pio run -e leg_friction_test --target upload --upload-port <ポート>`）

- [ ] **Step 2: 重さの分だけ**

`c 0`。脚を手で上下に動かす。
Expected: 手を離した位置にほぼ止まる。勝手に動かない

- [ ] **Step 3: 補償の入 / 切**

`c 0.08`。キーで入 / 切を切り替えながら、手で動かす。
Expected: 入のとき軽くなる。手を離しても動き続けない。震えない。LED3 が入 / 切に合っている

- [ ] **Step 4: 値を変えて試す**

感触に応じて `fc`、`dead`、`full` を変える。試した値と感触を控える。

- [ ] **Step 5: 記録**

`docs/2026-10-25-control-bringup-checklist.md` の末尾に追記として、試した値、感触、手で動かしたときの CSV から読める摩擦の変化を書く。

- [ ] **Step 6: 差分と追記をユーザーに見せ、OK をもらってからコミット**

メッセージ: `試験モードに、摩擦の補償を手で確かめるコマンドを追加`
