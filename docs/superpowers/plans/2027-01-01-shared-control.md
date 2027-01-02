# 制御のコードの共有（計画）

> **エージェントで進める場合:** superpowers:executing-plans か superpowers:subagent-driven-development に沿って、タスクを順に進める。

**目的:** いまの制御の出力を PC で「基準」として記録し、rabcl に共通のクラスをテストとセットで足す。

**進め方:** 第 1 部は、いまのソースをそのまま PC でビルドし、外に出るもの（CAN、UART、ESC のパルス幅、サーボのバイト列）を記録する。第 2 部は、rabcl にクラスを足す。まだどこからも使わない。第 3 部は gamma_turret_fw の置き換えで、段階 1 の試験のあとに、別の計画に分ける。

**使うもの:** C++17、gtest 1.15.2、cmake / ninja（PlatformIO 付属）と PC の g++（第 1 部）、ROS 2 の Dev Container（第 2 部）

**設計書:** `docs/superpowers/specs/2027-01-01-shared-control-design.md`

## 全体の決まり

- 段階 1 の試験が終わるまで、gamma_turret_fw の `src/`、`components/`、`platformio.ini`、`sdkconfig.defaults` を変えない。第 1 部で触るのは `test/`、`.gitignore`、README だけ
- 計算する順番、タイミング、周期、式を変えない。float の式は、いまの `control.cpp` と同じ順番で書く（順番が変わると、最後の桁が変わる）
- rabcl のクラスは、FreeRTOS にも時計にも触らず、排他も持たない。時刻は int64 の µs で受け取る
- 首のクラスに、IMU、車輪の電源、無限回転のことを渡さない。クラスには、使う値だけを渡す
- 機体の値（CAN ID、ゲイン、上限）は rabcl に入れない。テストの中だけで使う
- テストを先に書き、失敗を見てから実装する。関数は PascalCase、定数は UPPER_SNAKE_CASE、メンバの末尾は `_`
- rabcl は LF。gamma_turret_fw の `src/` は CRLF、`test/` と `docs/` は LF
- コミットは、タスクごとに差分を見せて、承認を得てから行う

## 見落としやすい所

タスクのテストに入れて押さえる。

1. 24V を入れた直後の、角度が当てにならない最初の 2 枚で、首の Yaw がトルクを出さないこと（タスク 5）
2. 脚が異常で止まったあと、電源が戻っても、起こされず、動き出さないこと（タスク 4、7）
3. 起動から 1 時間以上たっても、1 ms の経過時間が狂わないこと（タスク 5）
4. 送らない枠をはさんだあとに、車輪の速度や脚の目標が跳ばないこと（タスク 6、7）
5. 装填のサーボが途中で応答しなくなり、戻ったときに、溜まった分の弾を出さないこと（タスク 8）

## ファイル

| リポジトリ | ファイル | 役割 |
|---|---|---|
| gamma_turret_fw | `test/CMakeLists.txt` | PC のビルド。いまの `src/` と submodule のソースを使う |
| | `test/fakes/` | 偽の FreeRTOS、esp_timer、CAN、UART、半二重 UART、モータ、サーボ |
| | `test/firmware_rig.hpp` / `.cpp` | ファームウェアを組み立て、時刻を進め、入力を入れる。**置き換えのときに書き換えるのは、ここの組み立てだけ** |
| | `test/trace.hpp` / `.cpp` | 出力の記録、ハッシュ、基準との比較 |
| | `test/scenarios.cpp`、`test/test_baseline.cpp`、`test/test_rig.cpp` | 入力の並び、基準との比較、仕掛けそのもののテスト |
| | `test/baseline/*.txt` | 基準 |
| rabcl | `include/rabcl/utils/joint.hpp` | 指示、状態、制御の出力の型 |
| | `component/can_motor_base`、`damiao_motor`、`lk_motor` | バイト列と関節の値の変換 |
| | `monitor/joint_monitor` | 関節 1 つの途絶、枚数、切 → 入、止めるかどうか |
| | `controller/neck_controller`、`omni_chassis`、`leg_suspension`、`sequence/feeder_sequence` | 首、オムニ 4 輪の足回り、4 本脚、装填。オムニと 4 本脚は gamma の形の機体と偽ファームだけが使い、倒立二輪の機体は使わない |

rabcl のフォルダは、役割で分ける（rabcl の `docs/superpowers/specs/2027-01-01-directory-roles-design.md`）。`.hpp` は `include/rabcl/`、`.cpp` は `src/`、テストは `test/test_<名前>.cpp` に置き、`CMakeLists.txt` の `RABCL_SRCS` と gtest の一覧に足す。

## 第 1 部: 移す前の基準

ビルドと実行（Git Bash。以下「PC のテスト」）:

```bash
export PATH="$HOME/.platformio/packages/tool-cmake/bin:$HOME/.platformio/packages/tool-ninja:/c/ProgramData/mingw64/mingw64/bin:$PATH"
cmake -S test -B build/host_test -G Ninja && cmake --build build/host_test && ctest --test-dir build/host_test --output-on-failure -j4
```

### タスク 1: いまのソースを PC で動かす

**ファイル:** 作成 `test/CMakeLists.txt`、`test/fakes/`、`test/firmware_rig.*`、`test/test_rig.cpp`。変更 `.gitignore`（`build/` を足す）

**このタスクが出すもの:**

```cpp
class FirmwareRig
{
public:
  FirmwareRig();                       // 時刻 0 で全部を組み立て、Start する
  void Run(int64_t duration_us);       // 500 µs ずつ進める
  void SendPc(const uint8_t * data, size_t len);   // 次の 10 ms の枠で届く
  void SetBody(const rabcl::Attitude & body, float yaw_rate);  // 胴体の本当の向き。yaw は yaw_rate で進む。呼ぶと IMU が有効になる
  void ClearImu();
  FakeMotor & GetMotor(robot::Joint joint);
  FakeServo & GetServo();
  int64_t GetNowUs() const;
  const Trace & GetTrace() const;
};
```

- ビルドするのは、本物の `control.cpp`、`can_sched.cpp`、`comm.cpp`、`feeder_task.cpp`、`servo_bus.cpp` と、`components/rabcl/src` の全部
- 偽物に替えるのは、FreeRTOS、esp_timer、`rabcl_esp32::CanBus`、`SerialPort`、`HalfDuplexSerial`。あとの 3 つは、本物のヘッダのまま、中身だけを `test/fakes/` の `.cpp` に替える。置いていないヘッダ（`driver/`、`esp_err.h` など）は `components/rabcl_esp32/test/fakes` を使う（include は `test/fakes` を先にする）
- タスクは std::thread で作り、同時には 1 つだけ動かす。待つ関数（`vTaskDelayUntil`、`vTaskDelay`、空の `Receive` と `Read`）で仕掛けに戻る。終わるときは、待っている関数から例外を投げてスレッドを抜け、全部 join する
- 1 回（500 µs）の順番は固定: 時刻を進める → モータの返事を届けて `can1_rx`、`can2_rx` → `can1_tx`、`can2_tx` のタイマー → 10 ms の枠なら `comm_rx` → IMU の値 → `Tick` と ESC のパルス幅、装填のモードの記録 → `feeder` → `comm_tx`
- `FakeMotor` は、届いた指令に、次の 500 µs の枠で生の CAN フレームを返す。物理の正しさは要らない。MIT は位置を指令へ 1 回に 5 % 寄せ、速度は指令をそのまま、トルク（LK）は速度に `指令 × 0.0005 − 速度 × 0.02` を足して積分する。DAMIAO はイネーブルを受けるまで状態 0、受けたら 1。LK は聞かれたときだけ返す。`SetPowered(bool)`、`SetError(uint8_t)`、`SetRawPosition(uint16_t)`、`SetTorque(float)`、`SetTemperature(uint8_t)` を持つ
- コンパイルは `-O2 -ffp-contract=off` に固定する
- IMU のタスク（`imu_task.cpp`）は入れない。10 ms ごとに、胴体の向き + いまの首の関節角を IMU の値として `ImuStore` に入れる（IMU は首の先にあるので、首の角度を足さないと、首が動くほど胴体の向きがずれていく）。IMU のタスクの基準は、それを移すときに足す
- ソースの場所は、cmake の変数 `FW_SRC_DIR` で替えられるようにする（既定は `src/`。タスク 2 の手順 4 で使う）

- [x] **手順 1:** `test_rig.cpp` に次を書く

```cpp
TEST(FirmwareRig, SendsNothingToSilentMotorsButWakeUp);   // 全モータの電源なし、100 ms。CAN2 は全部イネーブル、CAN1 は 0x141 に 0x9C と 0x001 にイネーブルだけ
TEST(FirmwareRig, WheelsRunAfterCommand);   // vx 0.5 を 1 s。WHEEL_FR の最後の指令が 0x243 で、0 でない
TEST(FirmwareRig, SlotsAlternate);          // 起動から 10 ms。CAN1 は YAW → PITCH、CAN2 は robot::CAN2_ORDER の順
TEST(FirmwareRig, ReportsStatesToPc);       // 1 s。UART を rabcl のパーサで読むと、JOINT_STATE に Roll を除く 10 関節、INFO が 1 回以上
TEST(FirmwareRig, FeederConnects);          // 2 s。サーボが MODE 3、トルク ON になる
TEST(FirmwareRig, SameInputSameOutput);     // 同じ入力を 2 回。記録が全部同じ
```

- [x] **手順 2:** `FirmwareRig` を空の実装にして PC のテスト。6 件とも、値が合わずに失敗するのを見る（`SameInputSameOutput` には「記録が空でない」も入れる）
- [x] **手順 3:** 偽物と仕掛けを実装する
- [x] **手順 4:** PC のテスト。全部合格。`git status` で `src/` と `components/` に変更が無いことを見る
- [x] **手順 5:** 差分を見せ、承認を得てコミット: `test: いまの制御を PC で動かす仕掛けを追加`

### タスク 2: 入力の並びと基準

**ファイル:** 作成 `test/trace.*`、`test/scenarios.cpp`、`test/test_baseline.cpp`、`test/baseline/*.txt`。変更 README（PC のテストの流し方。「ビルド」の中に置く）

**このタスクが出すもの:** `void RunScenario(const char * name, FirmwareRig & rig)` と、記録の列ごとのハッシュ

- 記録の列: 関節ごとの CAN（ID、DLC、データ、時刻）、UART の `MOTOR_COMMAND`、`JOINT_STATE`、`SYSTEM`、ESC のパルス幅、装填のモード、サーボへのバイト列
- 基準は、列ごと、100 ms ごとの FNV-1a（32 bit）を 1 行に書く: `<列> <100 ms の番号> <ハッシュ>`。中身の全部は大きいので、コミットしない。違ったときは、最初に違った列と時刻を出し、全部の記録を `build/host_test/trace/` に書く。移す前の値は、このタスクのコミットを別のフォルダに取り出して同じ並びを流せば、全部見られる
- `GAMMA_BASELINE_WRITE=1` のときだけ、基準を書く。ふだんは比べるだけで、基準のファイルが無ければ失敗にする
- 基準は、この PC のコンパイラで比べる。コンパイラを替えたら、先に、このタスクのコミットで基準が合うことを見る

並び（どれも、起動 → 全モータの電源あり → 指令あり、から始める。「確かめること」は、狙った所を本当に通っているかのテスト）:

| 名前 | 入力 | 確かめること |
|---|---|---|
| `boot` | PC の指令なし 1 s → 指令あり 2 s。Yaw の最初の 2 枚は raw 0 | 首の目標が来るまで、Yaw は 0x9C だけ、Pitch はゲイン 0 |
| `power_loss_all` | 途中で全モータの電源を 1 s 切る | SYSTEM のビット 6 が立ち、戻る |
| `power_loss_wheels` | 無限回転中に、車輪だけ 1 s 切る | ビット 6 は立たない。戻った最初の車輪の指令が 3 rad/s 以下（加速の上限 60 × 0.05 s） |
| `reenable_leg` | LEG_FR の状態を 1 → 0 → 1 | 戻った最初の目標が、そのときの関節角 |
| `leg_trip` | LEG_FR のトルク 4.5 Nm、LEG_FL の温度 81 ℃、LEG_BR の状態 0xA。そのあと電源を入れ直す | 3 本ともディセーブルを送り続け、イネーブルが出ない |
| `command_lost` | 指令を 1 s 止めて戻す。無限回転、射出、装填を入れた状態から | ESC 1000 µs、装填 0。首は目標を持ち続ける |
| `gains` | 首の kp / kd、YAW_FF、IMU_LEAD を途中で変え、上限を超える値も入れ、指令を途絶させる | 途絶のあと、調整用の値を送らない操作に戻っても、Pitch の kp が既定の 8.0 になる |
| `spin` | 無限回転を 3 s、切って 2 s。途中で並進 0.5 m/s | 回転中、Yaw の目標が動き続ける |
| `spin_no_imu` | 同じものを、IMU なしで | 同じ |
| `imu_switch` | IMU を有効 → 無効 → 有効（向きを 1 rad ずらす） | 切り替えで、Yaw の目標が 0.02 rad より跳ばない |
| `stabilize` | 安定化を入 → 切 → 入。切の間に、胴体の pitch を 0 → 0.1 rad | 切の間は Pitch の目標が動かず、入で 0.1 rad 動く |
| `view_late` | 首の目標が 2 s 来ず、その間に首を手で動かした形 | 最初の目標が、そのときの関節角 |
| `view_sweep` | Yaw を 2 rad/s で振り、±π をまたぐ。Pitch は上下の限界の外まで | Pitch の目標が −15° と 30° で止まる |
| `drive_limits` | 斜めの並進、上限を超える並進と旋回、急停止 | 車輪の指令が 30 rad/s を超えない |
| `pose` | 車高 0 → 1 → 0.5、傾き 0.15 rad のまま首を 1 周 | 4 本の目標が動く |
| `stall` | 車輪、脚、首が動き出した所で、処理が 60 ms 止まる | 車輪の指令が、50 ms ぶんだけ進む |
| `feed` | 正転を押し続ける、短く叩く、逆転、詰まり、応答なし 1 s | 詰まりから戻る。応答が戻ったあと、溜まった分を出さない |

- [x] **手順 1:** 表の「確かめること」を、並びごとに 1 つのテストにして書く。並びは空にしておき、失敗を見る
- [x] **手順 2:** 並びを書き、PC のテスト。「確かめること」は全部合格し、基準との比較は、ファイルが無いので失敗する
- [x] **手順 3:** `GAMMA_BASELINE_WRITE=1` で基準を書き、変数を外して 2 回流す。2 回とも合格
- [x] **手順 4:** 基準が違いを見つけることを確かめる。`src/` を `build/mutant/src` に写し、写しの方だけを次のように 1 つずつ変え、`-DFW_SRC_DIR` でそちらを使って流す。どれも失敗すること。失敗しないものがあれば、並びを足す
  - `YAW_SETTLE_FRAMES` 3 → 2
  - `MAX_DT_S` 0.05 → 0.04
  - `BuildYaw` の `yaw_pid_.Reset()` を 2 つとも消す（片方だけでは、もう片方が働くので動きが変わらない）
  - 車輪の `wheel_last_us_` を 4 輪で別々にする
  - `reanchor` を戻す行を消す
  - `SetFeedback` の脚の停止の条件を 1 つずつ消す（3 通り）
  - 最初のフィードバックまで毎周起こす条件（`GetStatus(joint).rx == 0`）を消す
  - 途絶で調整用の値を戻す 4 行を 1 つずつ消す
  - 視点の速さを足すのをやめる、IMU をつなぎ直すのをやめる
- [x] **手順 5:** 全体が 1 分以内に終わることを見る。超えたら、並びを ctest で並列に分ける（並びは減らさない）
- [x] **手順 6:** README を直す。差分を見せ、承認を得てコミット: `test: 制御を移す前の基準を追加`

## 第 2 部: rabcl のクラス

ビルドと実行（以下「rabcl のテスト」）:

```bash
MSYS_NO_PATHCONV=1 docker exec ws_dev bash -lc 'cd ~/rabbits_ws && colcon build --packages-select rabcl && colcon test --packages-select rabcl && colcon test-result --test-result-base build/rabcl --verbose'
```

どのタスクも、手順は同じ: テストを書く → 空の実装で失敗を見る → 実装 → rabcl のテストが全部合格（リンターも）→ README の構成の表の、そのフォルダの行に足す → 差分を見せ、承認を得てコミット。

### タスク 3: 型と、`CanMotorBase`、`DamiaoMotor`、`LkMotor`

**ファイル:** 作成 `utils/joint.hpp`、`component/can_motor_base`、`damiao_motor`、`lk_motor`、`test/test_motor.cpp`

指示と状態の型（`utils/joint.hpp`）:

```cpp
enum class ControlMode : uint8_t {MIT, VELOCITY, TORQUE};

struct JointCommand       // 制御からモータへの指示。関節の向きとゼロ点で書く
{
  float position = 0.0f;  // [rad]
  float velocity = 0.0f;  // [rad/s]
  float torque = 0.0f;    // DAMIAO は [Nm]、LK は指令値（0.01 A 単位）
  float kp = 0.0f;
  float kd = 0.0f;
};

struct MotorState         // フィードバック 1 つから読み取れるもの
{
  float position = 0.0f;
  float velocity = 0.0f;
  float effort = 0.0f;       // DAMIAO はトルク [Nm]、LK は電流 [A]
  float temperature = 0.0f;  // [℃] DAMIAO はロータ
  uint8_t error = 0;         // メーカーの状態コード。LK は 0
  bool enabled = false;
  bool fault = false;
};

struct JointStatus
{
  MotorState state;
  uint32_t rx_count = 0;
  uint32_t fresh_count = 0;  // 最初か、途絶からの復帰から数えた枚数
  bool stale = false;        // フィードバックの途絶
  bool tripped = false;      // 止めた
  bool enable_edge = false;  // イネーブルが切 → 入になった。制御が使ったら消す
};

enum class JointAction : uint8_t {SKIP, IDLE, DISABLE, COMMAND};

struct JointOutput
{
  JointAction action = JointAction::SKIP;
  JointCommand command;
  float target = 0.0f;            // 記録用。位置か、車輪は速度。トルクは command.torque
  bool used_enable_edge = false;
};
```

モータのクラス:

```cpp
struct CanMotorFrame {uint32_t id; uint8_t data[8];};

struct CanMotorConfig
{
  uint32_t command_id;
  uint32_t feedback_id;
  ControlMode mode;
  float sign = 1.0f;         // 関節 = sign × モータ + zero_offset
  float zero_offset = 0.0f;
  bool wrap_angle = false;   // 関節角を ±π に畳む
};

class CanMotorBase  // 公開する関数は設計書のとおり。加えて:
{
public:
  explicit CanMotorBase(const CanMotorConfig & config);
  virtual ~CanMotorBase() = default;
  bool IsValid() const;   // 起動時に見る。mode に対応し、送る ID（速度モードは 0x200 を足した値）が 11 bit 以内、sign が ±1
  const CanMotorConfig & GetConfig() const;
private:
  virtual bool Supports(ControlMode mode) const = 0;
};

enum class DamiaoModel : uint8_t {DM2325, DM3507, DM4310};
DamiaoMotor(const CanMotorConfig & config, DamiaoModel model);  // MIT と VELOCITY
LkMotor(const CanMotorConfig & config);                         // TORQUE
```

- 範囲の値とギア比は、いまの `Can` の定数を使う。`Can` を消すときに、`damiao_motor` へ移す
- 速度モードの指令の ID は `0x200 + command_id`。イネーブルとディセーブルは `command_id`
- `EncodeIdle` は、向きとゼロ点を通さない（モータ角 0、ゲイン 0）。`EncodeDisable` は、LK ではモータ OFF（0x80）。実機では未確認なので、LK の関節に止める条件を付ける前に、台上で確かめる。その返事は、角度として読まない
- LK のトルクは `static_cast<int16_t>` で切り捨てる（いまと同じ）。int16 の範囲を超える値は範囲で切り、数でない値は 0
- DAMIAO の `error` は、`command_id` のビット 4〜7 を落とした値。`enabled` は 1、`fault` は 8 以上。LK は `enabled` がいつも true
- `NeedsWakeUp`: DAMIAO は `!tripped`、LK は `!tripped && (rx_count == 0 || stale)`。どちらも、止めた関節は起こさない
- DAMIAO の ID は、下位 8 bit のビット 4 とビット 7 を 0 にする。1 だと、フィードバックの先頭バイトで状態と重なり、イネーブルか異常が読めない。`IsValid()` で弾く

```cpp
TEST(DamiaoMotor, MitMatchesCan);        // 3 型番 × 位置、速度、kp、kd、トルクを範囲の −1.2〜1.2 倍で 11 点ずつ。8 バイトとも Can と同じ
TEST(DamiaoMotor, VelocityMatchesCan);   // ID 0x243 と 8 バイト
TEST(DamiaoMotor, WakeDisableIdleMatchCan);  // ID も。Idle はゲイン 0 の MIT
TEST(DamiaoMotor, DecodeMatchesCan);     // 3 型番 × 位置、速度、トルクの生の値の両端と中央。DM2325 はギア比 25
TEST(DamiaoMotor, SignAndZero);          // sign −1、zero_offset −0.2618: 角度 0.3 の指示を送って読み戻すと 0.3 ± 0.001。速度とトルクの符号も戻る
TEST(DamiaoMotor, MasksCanIdFromError);  // command_id 0x43、先頭バイト 0x53 → error 1、enabled。0xC3 → error 8、fault
TEST(DamiaoMotor, RejectsTorqueMode);    // IsValid() が false、EncodeCommand も false
TEST(LkMotor, TorqueMatchesCan);         // 0、±1.9（→ ±1）、±800
TEST(LkMotor, DecodeWrapsAngle);         // zero_offset −1.856、wrap_angle: raw 0 → −1.856、raw 65535 → 2π − 1.856 を畳んだ値
TEST(LkMotor, WakeAndIdleReadState);     // どちらも 0x9C
TEST(CanMotorBase, TableOfMixedMotors);     // LK、DM3507、DM2325 × 4、DM4310 × 4 を CanMotorBase * の配列で同じように扱える。全部 IsValid()
TEST(CanMotorBase, NeedsWakeUp);            // DAMIAO と LK の条件を、rx_count、stale、tripped の組み合わせで
```

コミット: `feat: モータの基底クラスと DAMIAO、LK のクラスを追加`

### タスク 4: `JointMonitor`

**ファイル:** 作成 `monitor/joint_monitor`、`test/test_joint_monitor.cpp`

```cpp
struct JointMonitorConfig
{
  int64_t timeout_us;
  float trip_effort = 0.0f;       // 0 以下なら見ない
  float trip_temperature = 0.0f;  // 0 以下なら見ない
  bool trip_on_fault = false;
};

class JointMonitor
{
public:
  explicit JointMonitor(const JointMonitorConfig & config);
  void OnFeedback(const MotorState & state, int64_t now_us);
  void CheckTimeout(int64_t now_us);   // 100 Hz の中で 1 回
  void ClearEnableEdge();
  const JointStatus & GetStatus() const;
};
```

- 途絶は `now − 最後 > timeout_us`。途絶したら `state.enabled` も落とす（戻ったときに切 → 入になる）。一度も受けていない関節は、途絶にしない
- 止める条件は、トルクと温度がイネーブル中だけ、異常コードはいつでも。止めたら戻さない

```cpp
TEST(JointMonitor, TimeoutBoundary);           // 200 ms ちょうどは途絶でない。200.001 ms で途絶、enabled も落ちる
TEST(JointMonitor, FreshCountRestarts);        // 5 枚 → 途絶 → 2 枚で fresh_count 2、rx_count 7
TEST(JointMonitor, EnableEdgeStaysUntilCleared);
TEST(JointMonitor, EdgeAfterPowerReturns);
TEST(JointMonitor, TripsOnEffortTemperatureFault);  // 4.0 は止めない、4.01 で止める。負のトルクも。80 / 80.1 ℃。fault
TEST(JointMonitor, NoLimitsOnlyRecords);       // 条件なしなら、fault でも止めない
TEST(JointMonitor, StaysTrippedAfterPowerCycle);    // 見落としやすい所の 2
TEST(JointMonitor, NeverReceivedIsNotStale);
```

コミット: `feat: 関節の途絶と停止を判定する JointMonitor を追加`

### タスク 5: `NeckController`

**ファイル:** 作成 `controller/neck_controller`、`test/test_neck_controller.cpp`

```cpp
struct NeckConfig
{
  AnglePidConfig yaw_pid;
  float yaw_ramp_rate;         // [rad/s]
  uint32_t yaw_settle_count;   // この枚数のフィードバックが来るまで、トルクを出さない
  float pitch_min;
  float pitch_max;
  float pitch_gravity_ff;      // [Nm]
  float dt_max_s;
};
struct YawTarget {bool present; float angle; float rate; float kp; float kd;};  // rate は視点の指令が動く速さ
struct PitchTarget {bool present; float angle; float kp; float kd;};
struct BodyMotion {Attitude attitude; float yaw_rate;};

class NeckController
{
public:
  explicit NeckController(const NeckConfig & config);
  JointOutput UpdateYaw(const YawTarget & target, const BodyMotion & body, const JointStatus & yaw, int64_t now_us);
  JointOutput UpdatePitch(const PitchTarget & target, const Attitude & body, const JointStatus & pitch) const;
};
```

- 中身は `BuildYaw` / `BuildPitch` を順番どおりに移す。首の角度は、いまの `Gimbal`（引き算）を使う
- 止めた関節は、ほかの条件より先に `DISABLE`（車輪と脚も同じ）
- Yaw の D 項の速度の目標は `−body.yaw_rate + target.rate`
- Yaw の出力は `target` が、なだらかにしたあとの関節角の目標、`command.torque` が切り捨てる前のトルク

```cpp
TEST(NeckController, YawWaitsForSettle);        // 1、2 枚目は IDLE。3 枚目の最初の指示は、目標がいまの角度で、P 項のトルクが 0
TEST(NeckController, YawSkipsWhenStale);        // SKIP。積分を積んでから途絶し、戻ったあとの最初のトルクに積分が残らない
TEST(NeckController, YawIdlesWithoutTarget);    // IDLE。その間に角度が動いても、最初の目標は、そのときの角度
TEST(NeckController, YawRampsToGoal);           // 10 rad/s、1 ms で 0.01 rad ずつ。視点 0.5、胴体 0.2 で 0.3 に着く
TEST(NeckController, YawTakesShortWayAcrossPi);
TEST(NeckController, YawRateIsOppositeToBody);  // kp 0、kd 100、胴体 +2 rad/s → トルク −200。視点の速さ +2 を足すと 0
TEST(NeckController, YawClampsLongGap);         // 1 s 空いても、dt_max 0.05 で 0.5 rad まで
TEST(NeckController, YawKeepsStepAfterHours);   // 起動から 2 時間後でも、1 ms で 0.01 ± 1e-5 rad
TEST(NeckController, GainChangeKeepsIntegral);
TEST(NeckController, PitchClampsToRange);       // −1.0 → pitch_min、1.0 → pitch_max。胴体 0.1 のとき、視点 0.3 で 0.2
TEST(NeckController, PitchSkipsUntilEnabled);   // enabled が false、stale、rx_count 0 で SKIP
TEST(NeckController, PitchIdlesWithoutTarget);
```

コミット: `feat: 首の制御 NeckController を追加`

### タスク 6: `OmniChassis`

**ファイル:** 作成 `controller/omni_chassis`、`test/test_omni_chassis.cpp`

```cpp
struct OmniChassisConfig
{
  double wheel_d;
  double body_d;
  float rot_sign;            // OmniDrive に渡す旋回の符号
  float chassis_vel_max;     // [m/s] 合成の大きさ
  float chassis_rot_max;     // [rad/s]
  float spin_speed;          // [rad/s]
  float wheel_vel_max;       // [rad/s]
  float wheel_accel_max;     // [rad/s²]
  float dt_max_s;
};
struct ChassisCommand {float vx; float vy; float wz; bool spin;};  // 指令の途絶中は、全部 0 と false を渡す
struct WheelSpeeds {float value[4];};  // FR、FL、BR、BL

class OmniChassis
{
public:
  explicit OmniChassis(const OmniChassisConfig & config);
  WheelSpeeds Distribute(const ChassisCommand & command, float neck_yaw) const;  // 状態を持たない
  // ここから下は、呼ぶ側で排他する
  void SetMode(bool spin, bool powered);          // 100 Hz
  JointOutput Update(int wheel, const WheelSpeeds & goal, const JointStatus & status, int64_t now_us);  // 経過時間は 4 輪で共通
  bool IsTrackingYaw() const;
  float GetYawRate() const;                       // 向きを追っていなければ 0
};
```

```cpp
TEST(OmniChassis, SkipsWithoutFreshFeedback);
TEST(OmniChassis, TrippedAlwaysDisables);
TEST(OmniChassis, LimitsDiagonalByNorm);        // vx = vy = 1、上限 1 → 1 / √2 ずつと同じ
TEST(OmniChassis, KeepsRotationWhenSaturated);  // 無限回転 + 並進。4 輪の平均は旋回分のまま、最大が wheel_vel_max
TEST(OmniChassis, SpinAddsToTurn);              // wz は先に上限で切り、そのあとに spin_speed を足す
TEST(OmniChassis, FollowsView);                 // 首 90 度で、前進が車体の横になる
TEST(OmniChassis, SharesElapsedTimeOverWheels); // 4 輪を 1 ms ごとに順に呼ぶ。4 ms で進む量が accel × 4 ms
TEST(OmniChassis, FirstCallDoesNotJump);        // 最初の 1 回は 0
TEST(OmniChassis, GapDoesNotJump);              // 1 s 空いても dt_max の分まで
TEST(OmniChassis, TracksYawUntilSettled);       // 切ったあと、車輪が収まるまで true。収まったら false、yaw_rate は 0
TEST(OmniChassis, ResetsWhenUnpowered);
```

コミット: `feat: オムニ 4 輪の制御 OmniChassis を追加`

### タスク 7: `LegSuspension`

**ファイル:** 作成 `controller/leg_suspension`、`test/test_leg_suspension.cpp`

```cpp
struct LegSuspensionConfig {BodyPostureConfig posture; LegDamperConfig damper; float load_force; float dt_max_s;};
struct PoseCommand {bool present; float height; float roll; float pitch;};

class LegSuspension
{
public:
  explicit LegSuspension(const LegSuspensionConfig & config);
  JointOutput Update(int leg, const PoseCommand & pose, float neck_yaw, const JointStatus & status, int64_t now_us);
};
```

順番: 止めていれば `DISABLE` → イネーブルでない、未受信、途絶なら `SKIP` → 切 → 入なら、いまの角度から始め、`used_enable_edge` を立てる → 計算。経過時間は脚ごと。

```cpp
TEST(LegSuspension, TrippedAlwaysDisables);      // 途絶中でも、切 → 入の合図があっても DISABLE
TEST(LegSuspension, SkipsUntilEnabled);
TEST(LegSuspension, StartsFromCurrentAngle);     // 0.7 rad で切 → 入。最初の目標 0.7、used_enable_edge が true
TEST(LegSuspension, HoldsWithoutPose);
TEST(LegSuspension, RampsPerLeg);                // 4 rad/s、4 ms で 0.016 rad。ほかの脚を呼んでも進まない
TEST(LegSuspension, LoadTorqueFollowsLinkage);   // 速度 0 のとき、トルク = load_force × DropJacobian(角度)
TEST(LegSuspension, SkippedSlotsDoNotJump);      // 1 s SKIP のあとも dt_max の分まで
```

コミット: `feat: 脚の制御 LegSuspension を追加`

### タスク 8: `FeederSequence`

**ファイル:** 作成 `sequence/feeder_sequence`、`test/fakes/fake_st3215.hpp`、`test/test_feeder_sequence.cpp`

```cpp
struct FeederSequenceConfig
{
  uint8_t servo_id;
  uint32_t response_timeout_ms;
  FeederConfig feeder;
  JamRecoveryConfig recovery;
  float phase_offset;
  float align_tolerance;
  uint16_t step_speed;
  uint16_t recovery_speed;
  uint8_t acc;
  uint32_t status_period_ms;
  uint32_t connect_period_ms;
  uint32_t fail_limit;
};

class FeederSequence
{
public:
  FeederSequence(St3215Port & port, const FeederSequenceConfig & config);
  bool IsValid() const;  // 起動時に見る。使えない設定なら、Step はサーボに触らない
  void Step(Feeder::Mode mode, bool command_lost, int64_t now_us);  // 10 ms ごと
  const FeederSequenceStatus & GetStatus() const;  // 中身は、いまの FeederTask::Counters と同じ項目
};
```

- `Task` の 1 周、`Connect`、`Drive`、`Recover`、`SendRecoveryMove` を順番どおりに移す。ログは出さない。rabcl_esp32 のタスクが、`GetStatus()` の変化を見て出す
- `fake_st3215.hpp` は、レジスタを持ち、送られたバイト列に答える偽のサーボ。タスク 1 の `FakeServo` と同じ動きにする。置き換えのときに、gamma_turret_fw の側を消して、こちらを使う

```cpp
TEST(FeederSequence, ConnectsAndAligns);          // トルク OFF → MODE 0 → 読む → MODE 3 → トルク ON → 近い穴へ
TEST(FeederSequence, RetriesOncePerSecond);
TEST(FeederSequence, DropsPressBeforeReady);
TEST(FeederSequence, StepsAtPeriod);              // 押し続けて 1 s で 10 セル
TEST(FeederSequence, CancelsOnCommandLost);
TEST(FeederSequence, RecoversFromJam);            // 戻して進め直し、NORMAL に戻る
TEST(FeederSequence, ResendsFailedRecoveryMove);
TEST(FeederSequence, ReconnectsBackwardAfterOverload);  // 後ろの穴へ。再接続を試行に数える
TEST(FeederSequence, JammedClearsByReverse);
TEST(FeederSequence, NoBurstAfterServoReturns);   // 見落としやすい所の 5
```

コミット: `feat: 装填の手順 FeederSequence を追加`

止めた関節が止まり続けることは、モータ、`JointMonitor`、制御をつないだ `test_joint_stop.cpp` で、通して確かめる。

## 第 3 部: 置き換え（段階 1 の試験のあと。別の計画に書く）

ここでは順番と合格の条件だけを決める。1 つ移すたびに、タスク 2 の基準と全部同じになることを見て、コミットを分け、その部分の台上の並びを 3 回流す。

| 順 | 移すもの | 足す置き場所 |
|---|---|---|
| 1 | CAN の送受信、関節の状態、`MOTOR_COMMAND` と `JOINT_STATE` の受け渡し | rabcl_esp32（rabcl に依存させる） |
| 2 | 首 | gamma_turret_fw（`NeckController` につなぐ） |
| 3 | 装填 | rabcl_esp32（10 ms のタスク） |
| 4 | BNO055 のタスク。先に、このタスクの基準を足す | rabcl（値の型）、rabcl_esp32 |
| 5 | オムニ 4 輪の足回り、4 本脚 | gamma_turret_fw |
| 6 | 上位との通信 | rabcl、rabcl_esp32 |
| 7 | 試験モード、rabbits_fake。rabcl の `controller/` に残るクラスを、役割ごとのフォルダへ移す。同時に、`MotionSequence` の小文字の関数（`step`、`moving`、`offset` など）を `GetXxx` / `IsXxx` にする。使わなくなった `Can` を消す | 各リポジトリ |

呼ぶ側（gamma_turret_fw と rabcl_esp32）が守ること:

- モータと制御のクラスの `IsValid()` を、起動時に全部見る。`JointMonitor`、`NeckController`、`OmniChassis`、`LegSuspension`、`FeederSequence` にもある
- クラスは排他を持たない。関節の状態はロックの中で写す。`OmniChassis::Update` と、`IsTrackingYaw`・`GetYawRate` は、同じロックの中で呼ぶ
- `JointOutput` の `used_enable_edge` が true なら、`ClearEnableEdge` を呼ぶ
- `MOTOR_COMMAND` に記録するのは `COMMAND` のときだけ。車輪の effort は 0 にする
- `wheels_powered` は、フィードバックが 1 度でもあり途絶していない車輪が、1 つでもあれば true
- 上位の指令が途絶えている間は、足回りの指令をゼロと false にする
- 首の目標の NaN は、指令を受ける所で弾く
- どの枠でモータを起こすかは、送信の順番を決める側（`CanScheduler`）に残す

首の角度を回転の計算に替えるのは、このあとの段階 3 で、分けて行う。
