# 首 Yaw / Pitch の追従を調整する（計画）

2026-12-21。設計は `../specs/2026-12-20-gimbal-tune-design.md`。

順番は、共通ライブラリ → ファームウェア → bridge の設定 → ノード。どの段も、テストを先に書いて、落ちるのを見てから実装する。

## 1. rabcl

| もの | ファイル | テスト |
|---|---|---|
| `AnglePid::SetConfig` / `config()` | `controller/angle_pid` | `test_angle_pid.cpp` に追加 |
| `AngleRate` | `controller/angle_rate` | `test_angle_rate.cpp` |
| `MotionSequence` | `controller/motion_sequence` | `test_motion_sequence.cpp` |
| `ResponseMeter` | `utils/response_meter` | `test_response_meter.cpp` |

- `CMakeLists.txt` のソースの一覧とテストに足す。README の「構成」の表の文に足す
- 確認: `colcon build` → `colcon test`（rabcl と、rabcl に依存する全部）

## 2. gamma_turret_fw

- `robot.hpp`: モード `YAW_FF`、`IMU_LEAD` を並びの最後に足す。定数 `YAW_VEL_FF`（0）、`YAW_VEL_FF_TAU`（0.03）、`IMU_LEAD_MS`（0）、受ける範囲の上限（`YAW_KP_MAX` 6000、`YAW_KD_MAX` 900、`PITCH_KP_MAX` 16、`PITCH_KD_MAX` 1.0、`YAW_FF_MAX` 100、`IMU_LEAD_MAX_MS` 100）、`TUNE_DEFAULT`（255）
- `comm`: `ClearMode(id)`（そのモードを「受けていない」に戻す）
- `control`:
  - `CommandSnapshot` に、その周期の `yaw_kp` / `yaw_kd` / `pitch_kp` / `pitch_kd`、`yaw_ff_rate`（効きを掛けたあとの、視点の動く速さ）を足す
  - `Tick`: ゲインと効きを決める（途絶中は既定、調整用のモードは `ClearMode`）。視点の Yaw の指令を `AngleRate` に入れる。IMU の向きを、角速度 × 進める時間 だけ進めてから `AnchorImu` / `UpdateFromImu` に渡す
  - `BuildYaw`: ゲインが変わったら `SetConfig`。速度の目標 = 無限回転の分 + `yaw_ff_rate`
  - `BuildPitch`: MIT 指令の kp / kd を、スナップショットの値にする
- 確認: `stamp_p4` のビルド。調整用の値を受けていないときに、式がいまと同じになることを、コードで確かめる
- 設計書、この計画、`README.md`（モードの表があれば）を直す

## 3. rabbits_bridge

- `config/gamma.yaml` のモードの並びに `yaw_ff`、`imu_lead` を足す

## 4. rabbits_interface

- `include/rabbits_interface/sequence.hpp` / `src/sequence.cpp`: 並びの読み取り（`ParseStep`）、チャンネル、`limit` の検査、指令への書き込み、角度のつなぎ（`Unwrap`）、まとめ（中央値と最大）。ROS のノードに依らない部分
- `include/rabbits_interface/sequence_node.hpp` / `src/sequence_node.cpp`: パラメータ、`reference_command` の配信、`motor_commands` / `joint_states` / `imu/data` の購読、段ごとの数字の出力、終わるときの送信
- `config/sequence/gamma_gimbal_yaw.yaml`、`gamma_gimbal_pitch.yaml`
- `test/test_sequence.cpp`（ノードに依らない部分）、`test/test_sequence_node.cpp`（ノード）
- `CMakeLists.txt`、`README.md`
- 確認: `colcon build` → `colcon test`

## 5. 機体での確認（12-25）

設計書の「確認」のとおり。台の上 → 接地。
