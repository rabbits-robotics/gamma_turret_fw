# 脚の摩擦を測る試験モード Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** USB のコンソールから 1 行のコマンドで、空中の脚をゆっくり三角波で上下させ、4 脚の角度とトルクを 100 Hz の CSV で出す試験アプリを作り、脚の摩擦を測って記録する。

**Architecture:** ST3215 の試験モードと同じ形。環境 `leg_friction_test`（`-DGAMMA_LEG_FRICTION_TEST`）のときだけ、`src/leg_friction_test.cpp` の `app_main` が動く。通常の fw の `Controller`、`Comm`、`CanScheduler` は使わず、CAN2 と脚の DM4310 4 台だけを、このファイルの中で直接動かす。rabcl は `Can`（MIT 指令とフィードバックの解釈）と `LegLinkage`（てこ比）だけを使う。

**Tech Stack:** pioarduino（`pio run -e leg_friction_test`）、ESP32-P4、rabcl / rabcl_esp32（submodule、変更なし）

**Spec:** `docs/superpowers/specs/2026-12-06-leg-friction-test-design.md`

## Global Constraints

- 通常のビルド（`stamp_p4`）と `st3215_test` の動きを変えない。`main.cpp` の変更は、通常の `app_main` を外す条件に `GAMMA_LEG_FRICTION_TEST` を足すだけ
- 脚は急に動かさない。kp を入れる最初の目標角は、その時点の現在角にする
- どの終わり方（完了、キーで中止、保護で中止、エラー）でも、最後に 4 本ともディセーブルする
- 保護の値は `robot.hpp` の定数を使う: `LEG_TORQUE_LIMIT`、`LEG_TEMP_LIMIT`、`FEEDBACK_TIMEOUT_MS`
- 目標角は 0.05〜1.50 rad に丸める。`period_s` は 2 以上、`cycles` は 1〜20、kp は 0〜20、kd は 0〜2、荷重は 0〜40 N
- 定数は UPPER_SNAKE_CASE、関数は PascalCase。include は外部 `<>`、自リポジトリ `""`。名前空間の別名は使わない
- `pio run` は PowerShell から。2 つのビルドを同時に走らせない
- USB-C を挿したまま 24V を切らない（DAMIAO がラッチする）
- コミットはユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し。コミットの前に、ステージした差分の個人情報の検査を行う

## Review Focus

- イネーブルした直後に脚が跳ねない: イネーブルの直後は kp = kd = tff = 0 の MIT 指令（力を出さない）を流し、現在角を読んでから、目標角 = 現在角で kp を入れる
- 脚ごとに始めの角度が違う: lo へ寄せるときも、始めの角度へ戻すときも、脚ごとに自分の角度から同じ速さで動かす
- mask で選ばなかった脚は、力を出さない指令のままにする（勝手に固めない）
- 中止の経路: キー、トルク超過、温度超過、モータの異常コード、フィードバックの途絶のどれでも、ディセーブルのフレームを 200 ms 送り続けてから止める
- フィードバックの解釈: `ParseDMMotorFeedback` の引数（PMAX / VMAX / TMAX / GR）を、通常の fw が脚に使っている値と同じにする（`can_sched.cpp` の `HandleFrame` を見て合わせる）
- 送信の周期: 1 ms ごとに 1 脚（各 250 Hz）。コンソールや CSV の出力が遅れても、送信は止まらない（送信は esp_timer、出力は別のタスク）

---

### Task 1: 試験アプリ

**Files:**
- Modify: `platformio.ini`（`[env:st3215_test]` の次に環境を足す）
- Modify: `src/main.cpp`（通常の `app_main` を囲む `#ifndef GAMMA_ST3215_TEST` と、対応する `#endif` のコメント）
- Create: `src/leg_friction_test.cpp`
- Modify: `src/CMakeLists.txt`（ソースの一覧に足す）
- Modify: `README.md`（「ST3215 の試験モード」の節の次に「脚の摩擦の試験モード」の節）

**Interfaces:**
- Produces: 環境 `leg_friction_test`、コンソールのコマンド `g` / `k` / `f` / `p` / `h`、CSV の行 `D,<t_ms>,<段階>,<目標角,現在角,速度,トルク> × 4（FR, FL, BR, BL）`。段階は 0 寄せる、1 往復、2 戻す

- [ ] **Step 1: 環境と `main.cpp` の条件**

`platformio.ini` に `[env:leg_friction_test]`（`extends = env:stamp_p4`、`-DGAMMA_LEG_FRICTION_TEST`）。`main.cpp` は `#if !defined(GAMMA_ST3215_TEST) && !defined(GAMMA_LEG_FRICTION_TEST)`。

- [ ] **Step 2: `src/leg_friction_test.cpp` の骨組み**

ファイル全体を `#ifdef GAMMA_LEG_FRICTION_TEST` で囲む。USB コンソールの初期化と 1 行読みは `st3215_test.cpp` と同じ（`usb_serial_jtag_driver_install`、`fgets`、キーの確認は `usb_serial_jtag_read_bytes`）。数値の引数は `sscanf` の `%f`。

- [ ] **Step 3: CAN と脚の状態**

- `CanBus`（`board::CAN2_TX_PIN` / `CAN2_RX_PIN`、`board::CAN_BITRATE`、受信キュー 64）を 1 つ起動する
- 脚 4 本の状態を配列で持つ: 送るもの（何も送らない / イネーブル / MIT 指令 / ディセーブル）、MIT 指令の中身（目標角、kp、kd、tff）、フィードバック（`rabcl::MotorInfo`、エラーコード、最後に受けた時刻、受けた数）。送信と受信とコンソールの 3 か所から触るので、`portMUX_TYPE` のクリティカルセクションで守る
- 送信: `esp_timer` の周期タイマ（1000 µs）で、1 回に 1 脚ずつ順に送る。フレームは `rabcl::Can::PrepareDMMotorEnable` / `PrepareDMMotorDisable` / `PrepareDMMotorMITCmd`（DM4310 の PMAX / VMAX / TMAX）で作り、ID は `board::LEG_CAN_ID`
- 受信: タスクを 1 つ作り、`board::LEG_MST_ID` に合うフレームを `ParseDMMotorFeedback` と `DMFeedbackError` で読む

- [ ] **Step 4: イネーブルとディセーブル**

- `bool EnableLegs()`: 4 本にイネーブルを送り続け、エラーコードが 1（イネーブル済み）になった脚から、力を出さない MIT 指令（kp = kd = tff = 0）に切り替える。1 秒以内に 4 本とも揃わなければ、応答の無い脚を表示して `DisableLegs()` を呼び、false
- `void DisableLegs()`: 4 本にディセーブルを 200 ms 送り続けてから、何も送らない状態にする

- [ ] **Step 5: `g` の動き**

`void CmdRun(float lo, float hi, float period_s, int cycles, unsigned mask)`:

1. 引数を Global Constraints の範囲に丸め、lo < hi でなければ使い方を表示して戻る
2. `EnableLegs()`。選んだ脚の始めの角度を控え、目標角 = 現在角で kp / kd を入れる
3. 速さ v = 2 ×（hi − lo）÷ period_s [rad/s]。10 ms ごとに次を回す
   - 寄せる: 選んだ脚の目標角を、それぞれ v で lo へ動かす。全部が lo に着いたら次へ
   - 往復: 目標角を lo → hi → lo の三角波で cycles 回
   - 戻す: 選んだ脚の目標角を、それぞれ v で始めの角度へ動かす
4. 毎回、選んだ脚の tff を `荷重 × LegLinkage::DropJacobian(現在角)` にし、CSV を 1 行出し、保護とキーを確かめる
5. キーが押されたら「戻す」へ飛ぶ。保護に掛かったら、理由を表示してすぐ `DisableLegs()`
6. 終わったら `DisableLegs()`。行数、かかった時間、脚ごとのトルクの最大を 1 行で表示する

- [ ] **Step 6: `k` / `f` / `p` / `h`**

- `k <kp> <kd>`、`f <N>`: 範囲に丸めて設定を変え、変えた後の値を表示する。既定は `robot::LEG_KP`、`robot::LEG_KD`、荷重 0
- `p`: `EnableLegs()` → 100 ms 待つ → 4 脚の角度、速度、トルク、ロータ温度、エラーコード、受けた数を表示 → `DisableLegs()`
- `h`: コマンドの一覧と、いまの kp / kd / 荷重

- [ ] **Step 7: README**

「ST3215 の試験モード」の節の次に、節「脚の摩擦の試験モード」を足す。中身は、何をするビルドか、書き込みのコマンド（`pio run -e leg_friction_test --target upload --upload-port <ポート>`）、コマンドの表、24V と USB-C の順番の注意、空中で使うこと。

- [ ] **Step 8: ビルド**

Run（PowerShell、1 つずつ）: `pio run -e leg_friction_test`、`pio run -e stamp_p4`、`pio run -e st3215_test`
Expected: 3 つとも `[SUCCESS]`、警告 0

- [ ] **Step 9: 差分をユーザーに見せ、OK をもらってからコミット**

設計書、計画、コード、README を 1 つのコミットにする。メッセージ: `脚の摩擦を測る試験モードを追加`

---

### Task 2: 台上で確かめて、測って、記録する

**Files:**
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（末尾に追記）
- Create: `docs/data/` の下に、区間ごとにまとめた表（CSV）と、トルクと角度の輪の図（SVG）

- [ ] **Step 1: 焼く**

機体を台に載せ、脚を浮かせる。24V を入れてから USB-C を挿す。Run: `pio run -e leg_friction_test --target upload --upload-port <ポート>`

- [ ] **Step 2: 動作の確認（設計書の「確認」の順）**

`p` → `g 0.5 0.9 10 1 1`（右前だけ）→ `g 0.5 0.9 10 1`（4 本）→ 動いている間にキーで中止。
Expected: 脚が跳ねない。選んだ脚だけが動く。終わりと中止のあとに 4 本ともディセーブルされる。CSV が 10 ms ごとに出る

- [ ] **Step 3: 測定**

kp / kd と荷重は既定のまま（荷重 0）。`g 0.3 1.3 <period> 3` を、period = 40、20、10、5 の順に流し、コンソールの出力を PC でファイルに取る。続けて、mask = 1、2、4、8 で 1 本ずつ、period = 20 を流す。生の CSV は git の外に置く。

- [ ] **Step 4: 値を出す**

測定ごとに、往復の区間だけを取り出し、角度を 0.02 rad の幅で区切って、脚ごと・向きごとのトルクの平均を出す。摩擦 =（上り − 下り）÷ 2、重さを支える分 =（上り + 下り）÷ 2。速さごとの摩擦から、速さに比例する分を分ける。

Expected: 4 脚それぞれについて、摩擦の値（角度による幅つき）と、速さによる増え方が出る

- [ ] **Step 5: 記録**

`docs/2026-10-25-control-bringup-checklist.md` の末尾に追記として、fw のコミット、測定の条件、脚ごとの摩擦、速さによる違い、脚ごとの差、摩擦の補償の量の出発点を書く。区間ごとの表と輪の図を `docs/data/` に置く。

- [ ] **Step 6: 追記と図をユーザーに見せ、OK をもらってからコミット**

メッセージ: `台上の結果: 空中で脚の摩擦を測定`
