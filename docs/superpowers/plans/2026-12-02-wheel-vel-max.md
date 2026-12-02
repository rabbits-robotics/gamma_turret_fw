# 車輪速度の上限と無限回転 4.0 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** どんな指令の組み合わせでも車輪の指令が 24 rad/s を超えず、超えるときは並進だけが縮む fw を 1 本作り、無限回転を 4.0 rad/s にする。launch の走りを 0.6 m/s / 1.0 rad/s に。

**Architecture:** 変更は gamma_turret_fw の定数 2 つ（`src/robot.hpp`）と `src/control.cpp` `BuildWheel` の 10 行（OmniDrive の結果を旋回分と並進分に分けて並進分だけ縮める）。rabcl と偽ファームは触らない。単体テストが無いので確認は `pio run` と、焼いて台上の `joint_states`。

**Tech Stack:** pioarduino（`pio run -e stamp_p4`）、ESP32-P4、rabcl（submodule、変更なし）

**Spec:** `docs/superpowers/specs/2026-12-02-wheel-vel-max-design.md`

## Global Constraints

- 機体全体の電流制限 10 A。Yaw 上限 800 と重なる
- rabcl OmniDrive と rabbits_sim の偽ファームは触らない
- 定数は UPPER_SNAKE_CASE。include は外部 `<>`、自リポジトリ `""`
- コミットはユーザーのレビューと OK の後。1 行の日本語、Co-Authored-By 無し。`git -c core.safecrlf=false commit`
- fw_ws のファイルは CRLF

## Review Focus

- 旋回分 `rot` は `CHASSIS_ROT_SIGN × wz × BODY_D / WHEEL_D` で、OmniDrive が 4 輪に足す値と一致すること（`WHEEL_SIGN` を掛ける前の値で引く）
- `max|t|` が 0（並進無し）のとき 0 除算しない
- `|rot|` 単独で 24 を超えるとき（SPIN 4.0 + 手動 3.0）: 並進 0、rot は ±24 に止める
- 縮めた後の 4 輪が全部 |24| 以下（`max|t| + |rot|` の保守的な上界で保証）
- 途絶（`cmd.lost`）は従来どおり vx = vy = wz = 0 で、クランプを通っても 0 のまま

---

### Task 1: WHEEL_VEL_MAX のクランプと SPIN_SPEED 4.0

**Files:**
- Modify: `src/robot.hpp:178-179`（`CHASSIS_ROT_MAX` の直後に `WHEEL_VEL_MAX`、`SPIN_SPEED` を 4.0 に）
- Modify: `src/control.cpp:195-197`（`BuildWheel` の `omni_.CalcVel` と `v` の間）
- Modify: `README.md:179-180`（`CHASSIS_VEL_MAX / ROT_MAX` の次に `WHEEL_VEL_MAX` の行、`SPIN_SPEED` の行を 4.0 に）

**Interfaces:**
- Produces: `constexpr float WHEEL_VEL_MAX = 24.0f;`（robot.hpp）

- [ ] **Step 1: 定数**

`CHASSIS_ROT_MAX` の直後に:
```cpp
constexpr float WHEEL_VEL_MAX = 24.0f;  // [rad/s] 車輪 1 つの指令の上限。DM2325（1:25）の定格 380 rpm = 39.8 rad/s の 60 %（2026-12-02、販売店の仕様。公式は未確認）。超えるときは並進分だけ縮める（旋回は視点保持の前提なので保つ）
```
`SPIN_SPEED` を `4.0f` にし、コメントを「無限回転の旋回（一定）。2026-12-02 に 2.0 → 4.0（旋回分の車輪 17.5 rad/s、残りで前進 0.34 m/s）。Yaw の速度 FF が無いので回転中の視点は 0.15 × 4.0 = 0.6 rad ずれる（後回し）」に。

- [ ] **Step 2: BuildWheel のクランプ**

`omni_.CalcVel(...)` の直後、`const float v = ...` の前に。`rot` は double で `robot::CHASSIS_ROT_SIGN * wz * robot::BODY_D / robot::WHEEL_D`。
```cpp
// 旋回分は 4 輪共通（OmniDrive の式）。上限を超えるときは並進分だけ縮めて旋回を保つ
const double rot = std::clamp(static_cast<double>(robot::CHASSIS_ROT_SIGN * wz) * robot::BODY_D / robot::WHEEL_D,
                              -static_cast<double>(robot::WHEEL_VEL_MAX), static_cast<double>(robot::WHEEL_VEL_MAX));
double trans_max = 0.0;
for (double & w : wheel) { w -= robot::CHASSIS_ROT_SIGN * wz * robot::BODY_D / robot::WHEEL_D; trans_max = std::max(trans_max, std::fabs(w)); }
const double budget = robot::WHEEL_VEL_MAX - std::fabs(rot);
const double scale = (trans_max > budget && trans_max > 0.0) ? budget / trans_max : 1.0;
for (double & w : wheel) { w = rot + scale * w; }
```
（`w -=` で引くのはクランプ前の旋回分。rot 単独で超えるときは budget 0 → scale 0 で並進 0、車輪は ±24）

- [ ] **Step 3: ビルド**

Run: `& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -e stamp_p4`（PowerShell、fw_ws/gamma_turret_fw で）
Expected: `[SUCCESS]`

- [ ] **Step 4: README**

`CHASSIS_VEL_MAX / ROT_MAX` の行の次に `| \`WHEEL_VEL_MAX\` | 24 rad/s | 車輪 1 つの指令の上限（DM2325 定格 39.8 rad/s の 60 %）。超えるときは並進分だけ縮めて旋回（手動 wz + SPIN）を保つ。SPIN 4.0 中の前進は 0.34 m/s まで、手動旋回 1.0 を重ねると 0.11 m/s |`。`SPIN_SPEED` の行を「4.0 rad/s」にし、備考を「無限回転の旋回（一定）。2026-12-02 に 2.0 → 4.0（車輪 17.5 rad/s = 定格の 44 %）。Yaw の速度 FF が無いので回転中の視点は 0.6 rad（34°）ずれる。接地初日は 2.0 で視点保持 OK だった」に。

- [ ] **Step 5: コミット（ユーザー OK 後）**

```bash
git -c core.safecrlf=false commit -m "車輪の指令に上限 24 rad/s（定格の 60 %、並進だけ縮める）、無限回転を 4.0 に" -- src/robot.hpp src/control.cpp README.md docs/superpowers/specs/2026-12-02-wheel-vel-max-design.md docs/superpowers/plans/2026-12-02-wheel-vel-max.md
```

### Task 2: launch の走り 0.6 m/s / 1.0 rad/s

**Files:**
- Modify: `robot_ws/gamma/pi/gamma_launch.sh:9-12`

- [ ] **Step 1: 値とコメント**

`MAX_OMNI_VEL` の既定 0.2 → `0.6`、`MAX_OMNI_ROT_VEL` 0.5 → `1.0`。直前のコメント「接地初日（2026-12-01）は遅く始めた。慣れたら上げる」を「接地初日（2026-12-01）は 0.2 / 0.5。2026-12-02 に 0.6 / 1.0（車輪 11.3 / 4.4 rad/s。fw の WHEEL_VEL_MAX 24 で無限回転と重なっても収まる）」に。

- [ ] **Step 2: 構文**

Run: `bash -n pi/gamma_launch.sh`
Expected: 出力なし

- [ ] **Step 3: コミット（ユーザー OK 後）**

```bash
git commit -m "走りを 0.6 m/s / 1.0 rad/s に" -- pi/gamma_launch.sh
```

### Task 3: 焼いて台上で確認

**Files:**
- Modify: `docs/2026-10-25-control-bringup-checklist.md`（追記 18）
- Modify: `TODO.md`（リポジトリ直下、untracked。2 節の SPIN_SPEED の項）

- [ ] **Step 1: 焼く**

24V あり、USB-C を挿して COM3 → `pio run -e stamp_p4 -t upload --upload-port COM3` → USB-C を抜く。Pi の `gamma_launch.service` は Task 2 の launch を反映するため `scp pi/gamma_launch.sh` → `sudo systemctl restart gamma_launch`（robot_ws/gamma README の手順）。

- [ ] **Step 2: 台上の操作と記録**

Pi で `ros2 topic echo --csv /joint_states sensor_msgs/msg/JointState | grep '^[0-9]'` を `/tmp/cap3/js.csv` に流し、`/motor_commands` も同様に。操作: Space 2 s → Space + W 2 s → W だけ 2 s → Space + D 2 s。関節数が変わるので列は名前で引く。

- [ ] **Step 3: 判定**

- Space: 4 輪とも −17.5 ± 0.3 rad/s
- Space + W: 4 輪の最大 |v| ≤ 24.0、4 輪の平均 = −17.5 ± 0.3（旋回分が保たれる）
- W だけ: √(Σ v_i² / 2) = 16.0 ± 0.4 rad/s（並進は視点基準で首の角度だけ回るので 4 輪の配分は首の向きで変わる。首が胴体の軸に揃っていれば 4 輪とも |11.3|、45° なら 2 輪が 16.0 で 2 輪が 0）
- Space + D（手動旋回 1.0 を重ねる）: 4 輪の平均 = −21.9 ± 0.3、最大 |v| ≤ 24.0

- [ ] **Step 4: 追記 18 と TODO**

結果を追記 18 に。TODO.md 2 節「SPIN_SPEED を戻す判断」を「4.0 にした（追記 18）。速度 FF は後回し、接地で視点ずれ 34° と Space 突入の電流を見る」に。コミットはユーザー OK 後。
