# 接地初日の bag から: 首のゲイン調整と起動・旋回の修正 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 復電で全関節が同時に動き出し、Space で胴体が左回りになり、Yaw / Pitch の静止残差が小さくなる fw を 1 本作る。

**Architecture:** 変更は gamma_turret_fw の定数（`src/robot.hpp`）と 2 か所のコード（`src/can_sched.cpp` のイネーブル枠の判定、`src/control.cpp` `BuildWheel` のミキサへ渡す wz の符号）だけ。rabcl と偽ファームは触らない。機体ファームには PC 上の単体テストが無いので、各タスクの確認は `pio run` と、焼いた後の bag 解析。

**Tech Stack:** pioarduino（`pio run -e stamp_p4`）、ESP32-P4、rabcl（submodule、変更なし）

**Spec:** `docs/superpowers/specs/2026-12-02-ground-day-gains-design.md`

## Global Constraints

- 機体全体の電流制限 10 A。`YAW_OUTPUT_MAX` 400 は据え置き（KP / KD で足りなければ上げる方針）
- rabcl（OmniDrive、PdGravityFf）と rabbits_sim の偽ファームは触らない
- 定数は UPPER_SNAKE_CASE。include は外部 `<>`、自リポジトリ `""`
- コミットはユーザーのレビューと OK の後。メッセージは 1 行の日本語、Co-Authored-By 無し。`git -c core.safecrlf=false commit`
- ハード未検証の値（ゲイン）は「初期値、焼いて確認」とコメントに書く

## Review Focus

- 復電直後（`rx == 0`）の関節へ毎周回イネーブルを送る変更で、モータが無い / 外れている関節のスロットが毎周回イネーブル送信になる → その関節の指令スロットが使われるだけで他関節に影響しないこと（Task 1 のコードレビューで確認）
- `CHASSIS_ROT_SIGN` をミキサだけに掛け、`ChassisWz()` を使う胴体姿勢の積分には掛けないこと（Task 2）
- Yaw の KP を上げると `YAW_OUTPUT_MAX` 400 で飽和する誤差が 0.2 → 0.13 rad に下がる。マウスの飛び（1 フレーム最大 0.4 rad）での行き過ぎは機体で見る（検証 Task 5）
- Pitch の KP 8 と KD 0.4 の組で静止時の細かい振動が出ないか（検証 Task 5。出たら KP 6）
- 台の上で Space を押すと胴体が回らないので旋回の符号の確認にならない。符号の確認は接地で（Task 5）

---

### Task 1: CAN スケジューラのイネーブル枠（済み。確認とコミット）

**Files:**
- Modify: `src/can_sched.cpp:69-80`（済み）

**Interfaces:**
- Consumes: `Controller::GetStatus(robot::Joint).rx`（既存）
- Produces: なし

- [ ] **Step 1: 差分を読む**

`git diff src/can_sched.cpp`。`const uint32_t round = round_;` が `++next_` の前にあり、`enable_slot` が `round`（退避した値）と `controller_.GetStatus(joint).rx == 0` の OR になっていること。

- [ ] **Step 2: ビルド**

Run: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e stamp_p4`（PowerShell、fw_ws/gamma_turret_fw で）
Expected: `[SUCCESS]`

- [ ] **Step 3: コミット（ユーザー OK 後）**

```bash
git -c core.safecrlf=false commit -m "復電直後に並びの最後の関節のイネーブルが 1 s 遅れるのを直し、初回フィードバックまでは毎周回送る" -- src/can_sched.cpp
```

### Task 2: 旋回の符号

**Files:**
- Modify: `src/robot.hpp:174`（`WHEEL_SIGN` の隣）
- Modify: `src/control.cpp:196`（`BuildWheel` の `omni_.CalcVel`）
- Modify: `README.md:178`（`WHEEL_D / BODY_D`、`WHEEL_SIGN` の行）

**Interfaces:**
- Produces: `constexpr float CHASSIS_ROT_SIGN = -1.0f;`（robot.hpp）

- [ ] **Step 1: `robot.hpp` に定数を足す**

`WHEEL_SIGN` の直後に:
```cpp
constexpr float CHASSIS_ROT_SIGN = -1.0f;  // ミキサ（rabcl OmniDrive）へ渡す旋回 wz の符号。2026-12-01 の接地 bag で wz +2.0 のとき首が +1.9 rad/s で視点を保った = 胴体は右回りだったので反転（REP-103: 正 = 左回り）。並進は正しいので WHEEL_SIGN は触らない。ChassisWz()（胴体姿勢の積分）には掛けない
```

- [ ] **Step 2: `BuildWheel` でミキサに渡す wz だけ反転**

`src/control.cpp` の `omni_.CalcVel(vx, vy, wz, ...)` を `omni_.CalcVel(vx, vy, robot::CHASSIS_ROT_SIGN * wz, ...)` に。`ChassisWz()` と `Tick` の `UpdateFromChassisRate(ChassisWz(cmd), dt)` は触らない。

- [ ] **Step 3: ビルド**

Run: `pio run -e stamp_p4`
Expected: `[SUCCESS]`

- [ ] **Step 4: README の行に追記**

178 行目の `WHEEL_SIGN` の行の末尾に「`CHASSIS_ROT_SIGN` −1: 旋回だけ逆だった（2026-12-01 の接地 bag。wz +2.0 で胴体が右回り）。ミキサに渡す wz だけ反転、胴体姿勢の積分は REP-103 のまま」。

- [ ] **Step 5: コミット（ユーザー OK 後）**

```bash
git -c core.safecrlf=false commit -m "旋回の符号を反転（CHASSIS_ROT_SIGN）。wz 正で左回りに" -- src/robot.hpp src/control.cpp README.md
```

### Task 3: Yaw のゲイン

**Files:**
- Modify: `src/robot.hpp:149-155`（`YAW_KP` / `YAW_KD` と直前のコメント）
- Modify: `README.md:174`（`YAW_KP / KD / OUTPUT_MAX` の行）

- [ ] **Step 1: 値とコメント**

`YAW_KP` 2000 → 3000、`YAW_KD` 300 → 450。直前のコメントブロックに 1 行足す:
```cpp
// 2026-12-02: 接地 bag（追記 16）で静止残差 0.02〜0.03 rad、マウスの飛びで上限 400 に 40 % 張り付き。方針は「まず KP / KD を上げ、足りなければ上限」。3000 / 450（比 0.15）を初期値として焼いて確認。発振・行き過ぎが無ければ次は beta の 5000 / 600、その次に上限 600
```

- [ ] **Step 2: ビルド**

Run: `pio run -e stamp_p4`
Expected: `[SUCCESS]`

- [ ] **Step 3: README の行を更新**

値の列を「3000 / 450 / 400（2026-12-02、接地 bag から。焼いて確認）」にし、備考の末尾に「2000 / 300 は接地で残差 0.02〜0.03 rad・Space 中の遅れ 0.29 rad（KD × 1.9 ÷ KP。速度 FF は後回し）。KP / KD を先に上げ、足りなければ上限 600」。

- [ ] **Step 4: コミット（ユーザー OK 後）**

```bash
git -c core.safecrlf=false commit -m "Yaw のゲインを 3000 / 450 に（接地 bag の残差。上限 400 は据え置き）" -- src/robot.hpp README.md
```

### Task 4: Pitch のゲイン

**Files:**
- Modify: `src/robot.hpp:165`（`PITCH_KP`）
- Modify: `README.md:176`（`PITCH_KP / KD / GRAVITY_FF` の行）、`README.md:169`（`LEG_KP / KD` の行。接地で確定した 5.0 / 0.3、`LEG_LOAD_FORCE` 17 N を反映）

- [ ] **Step 1: 値とコメント**

`PITCH_KP` 4.0 → 8.0。コメント:
```cpp
constexpr float PITCH_KP = 8.0f;    // [Nm/rad] MIT の剛性（0〜500。LSB 約 0.12）。beta の 4.0 では接地で静止残差 0.026 rad（1.5°。保持トルクは角度で +0.08〜−0.01 Nm、追記 16）→ 8.0 を初期値として焼いて確認。細かい振動が出たら 6.0、残差が残れば積分項
```

- [ ] **Step 2: ビルド**

Run: `pio run -e stamp_p4`
Expected: `[SUCCESS]`

- [ ] **Step 3: README の 2 行を更新**

176 行目: 値を「8 / 0.4 / 0」にし、備考に「2026-12-02: 接地で残差 0.026 rad（保持 +0.08 Nm、角度で変わる）→ kp 8 を焼いて確認」。169 行目: `LEG_KP / KD` を「5.0 / 0.3（接地で確定、2026-12-01）」にし、`LEG_LOAD_FORCE` 17 N の行が無ければ足す（表の既存行の形に合わせる）。

- [ ] **Step 4: コミット（ユーザー OK 後）**

```bash
git -c core.safecrlf=false commit -m "Pitch の kp を 8 に（接地の残差 1.5°）、README の脚のゲインを接地の値に" -- src/robot.hpp README.md
```

### Task 5: TODO と、焼いてからの検証

**Files:**
- Modify: `TODO.md`（2 節。リポジトリ直下、untracked）
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（焼いて確認した後に追記 17）

- [ ] **Step 1: TODO.md 2 節を更新**

「Yaw の速度 FF」「Pitch の重力 FF」「Yaw のマウス追従」「左後の脚（復電の遅れ）」の 4 項目を、設計書の決定に合わせて書き直す: 復電の遅れは fw 済み（焼いて確認）、旋回の符号反転（fw 済み。接地で左回り・L2 で左を確認）、Yaw 3000 / 450（焼いて確認。だめなら 5000 / 600 → 上限 600）、Pitch kp 8（焼いて確認。だめなら 6 か積分項）。後回し: Yaw の速度 FF（Space 中の 0.29 rad）、Pitch の積分項、gamma_record の NTP 待ち、脚別の摩擦 FF。

- [ ] **Step 2: 焼く（次に機体を触るとき）**

24V あり、USB-C を挿して COM3 を確認 → `pio run -e stamp_p4 -t upload --upload-port COM3` → USB-C を抜く。

- [ ] **Step 3: 接地して bag を取る**

Pi の `gamma_record.service` が記録中であること（`systemctl is-active gamma_record`）。操作: HP 0 → 復電を 1 回、Space を 2〜3 秒、パッドなら L2、マウスを振る、Pitch を上下して止める。終わったら `sudo systemctl stop gamma_record` で bag を閉じ、`scp -r` で PC の `Rabbits/bags/` へ。

- [ ] **Step 4: 解析（PC の Docker ws_dev）**

`docker cp` で `/tmp/bag/` に置き、別の `ROS_DOMAIN_ID` で `ros2 bag play <bag> --rate 20 --start-offset <実データ直前の秒>` を流し、`ros2 topic echo --csv /joint_states sensor_msgs/msg/JointState | grep '^[0-9]'`（型を明示）で CSV にして awk。見るもの:
- 復電: 最初の `joint_states` から 0.5 s 以内に 4 脚とも 1.08 rad 超。最初の 1 s に 7 関節だけの行（31 列）が無い
- Space: Yaw 速度の平均が −1.9 rad/s 付近（左回り）。IMU yaw の「前 / 中 / 後」の差（速度 FF は後回しなので 0.29 rad の遅れは残る。符号だけ見る）
- Yaw 静止: `motor_commands` − `joint_states` の Yaw 残差の平均が 0.02 rad 未満。発振（残差の標準偏差が 0.01 rad を超えて周期的）が無い
- Pitch 静止: 残差の平均が 0.013 rad 以下。細かい振動が無い

- [ ] **Step 5: 追記 17 とコミット（ユーザー OK 後）**

結果を `docs/2026-10-25-control-bringup-checklist.md` に追記 17 として残す。ゲインを変えたら `robot.hpp` と README を同じコミットで。
