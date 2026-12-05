# gamma_turret_fw

gamma_turret 基板（M5Stack Stamp-P4 / ESP32-P4）のファームウェア。
上位 PC からの UART 指令を受け、CAN 2 系統で首・車輪・脚のモータを、PWM で射出 ESC を、半二重 UART で装填サーボを制御する。

## システム構成

```
[ 上位 PC ]
  │ UART
  ▼
[ gamma_turret（Stamp-P4 / ESP32-P4） ]  ← BNO055 IMU（UART）
  ├── CAN1 → MHF5005（首 Yaw）、DM3507（首 Pitch）
  ├── CAN2 → DM2325 × 4（オムニ 4 輪）、DM4310 × 4（脚）
  ├── PWM × 2 → ESC → 射出ローラー × 2
  └── UART（半二重） → ST3215 サーボ（装填）
```

## I/O

| 対象 | ペリフェラル | 内容 |
|---|---|---|
| 上位 PC | UART2、921600 bps | rabcl の共通プロトコル。PC 側は [rabbits_bridge](https://github.com/rabbits-robotics/rabbits_bridge) |
| 首 Yaw | CAN1 | MHF5005（LK）、トルク指令。IMU で視点を安定化 |
| 首 Pitch | CAN1 | DM3507（DAMIAO）、MIT モードの位置制御 |
| 車輪 × 4 | CAN2 | DM2325（DAMIAO）、速度制御。オムニ 4 輪 |
| 脚 × 4 | CAN2 | DM4310（DAMIAO）、MIT モード。車高と傾き、ダンパ |
| 射出 ESC × 2 | LEDC、50 Hz | 待機と射出の 2 段のパルス幅 |
| 装填サーボ | UART1（半二重）、1 Mbps | ST3215、ステップモード |
| IMU | UART3、115200 bps | BNO055、融合出力 |
| デバッグ LED × 2 | GPIO | |

ピンは `src/board.hpp`、関節とモードの番号、制御定数は `src/robot.hpp` が正。

### CAN ID 一覧

| 定数名 | TX ID | RX ID | 内容 |
|---|---|---|---|
| `YAW_ID` | `0x141` | `0x141` | CAN1、首 Yaw（MHF5005） |
| `PITCH_CAN_ID` / `PITCH_MST_ID` | `0x01` | `0x11` | CAN1、首 Pitch（DM3507、MIT） |
| `ROLL_CAN_ID` / `ROLL_MST_ID` | `0x02` | `0x12` | CAN1、予約。モータは無く、送らない |
| `CHASSIS_CAN_ID` / `CHASSIS_MST_ID` | `0x243`〜`0x246` | `0x53`〜`0x56` | CAN2、車輪（DM2325、速度）。前右、前左、後右、後左の順 |
| `LEG_CAN_ID` / `LEG_MST_ID` | `0x07`〜`0x0A` | `0x17`〜`0x1A` | CAN2、脚（DM4310、MIT）。同じ順 |

## 共通仕様

| 項目 | 値 |
|---|---|
| システムクロック | 360 MHz（シングルコアで使用） |
| CAN ビットレート | 1 Mbps（CAN1 / CAN2 とも） |
| 制御周期 | CAN1 は各関節 1000 Hz、CAN2 は各関節 250 Hz。PC 指令の取り込みと PC への送信、IMU の読み出しは 100 Hz |

## 依存ライブラリ

| ライブラリ | バージョン | 参照方法 |
|---|---|---|
| [rabcl](https://github.com/rabbits-robotics/rabcl) | - | git submodule |
| [rabcl_esp32](https://github.com/rabbits-robotics/rabcl_esp32) | - | git submodule |

```bash
git submodule update --init
```

## 開発環境

VS Code + PlatformIO IDE 拡張機能。platform とボードの定義は `platformio.ini` と `boards/`、ESP-IDF の設定は `sdkconfig.defaults` が正（生成される `sdkconfig.*` は追跡しない）。

- platform は [pioarduino](https://github.com/pioarduino/platform-espressif32) を使う。公式の espressif32 は ESP32-P4 に対応していない
- pioarduino は、依存として pioarduino 版の PlatformIO Core を入れ、公式の Core を置き換える。platform と Core の版は対で使う
- framework は ESP-IDF。ハード由来の制約を sdkconfig で決めるので、Arduino は使わない
- Windows では VS Code か PowerShell からビルドする。Git Bash（MSYS）からだと、ツールのインストーラが非対応として止まる
- チップのリビジョンは `sdkconfig.defaults` で選んでいる。この設定を変えたら `.pio/build` を消してクリーンビルドする
- TWAI のループバック自己試験は使わない（[esp-idf #18660](https://github.com/espressif/esp-idf/issues/18660)）

## ビルド・書き込み

Stamp-P4 の USB-C を PC につなぐ（USB-Serial-JTAG として見える）。24V を入れたままでも、USB だけでも書き込める。

```bash
pio run                                        # ビルド
pio run --target upload --upload-port <ポート>   # 書き込み
pio device monitor --port <ポート>              # コンソール
```

### ST3215 の試験モード

装填サーボを単体で動かすための別ビルド。制御本体は起動せず、USB コンソールから 1 行のコマンドでサーボを操作する。コマンドの一覧は `h`。

```bash
pio run -e st3215_test --target upload --upload-port <ポート>
```

サーボの電源（7.4V）だけあればよく、24V は要らない。ビルドの出力先が分かれるので、通常ビルドには影響しない。

## 運用上の注意

### 机上で動かすとき

- PC を止めても首の目標は残り、首はトルクを出し続ける。トルクを切りたいときは基板をリセットする
- 24V を切るときは USB-C も抜く。USB の 5V が基板の 24V 系へ回り込み、モータが低電圧エラーのまま戻らなくなる

### モータを交換したとき

DAMIAO のモータには、メーカーのツール（DM AC-Tools）で CAN ID を書き込む。

- 「USB模式」を UART にした状態で書かないと保存されない。CAN のままだと RAM に書くだけで、電源を切ると戻る
- 書き込んだら、実際に流れるフレームの ID をファームのログで確認する。ツールの表示と一致しないことがある

### 装填サーボを交換したとき

出荷時の ST3215 は角度制限が有効で、ステップモードでも 1 回転の端で止まる。試験モードで最初に 1 回、角度制限を 0 / 0 にしてステップモードにする（EEPROM に残る）。

```
w 55 0      # LOCK 解除
w 9 0       # MIN_ANGLE 下位
w 10 0      # MIN_ANGLE 上位
w 11 0      # MAX_ANGLE 下位
w 12 0      # MAX_ANGLE 上位
w 55 1      # LOCK
r 9 4       # 00 00 00 00 を確認
m 3         # ステップモード
```

EEPROM を書いた直後は応答が遅れて `FAILED` と出ることがある。値は書けているので、`r` で読み戻して確認する。

### メカを組み替えたとき

ゼロ点（`YAW_ZERO_OFFSET`、`PITCH_ZERO_OFFSET`）、向き（`WHEEL_SIGN`、`CHASSIS_ROT_SIGN`、`IMU_AXIS_MAP_*`）、装填の位相（`FEED_PHASE_OFFSET`）を測り直す。測り方は `robot.hpp` の各定数のコメントにある。

## 設計方針

現在の方針と、その理由。決めるまでの経緯は [docs/](./docs/) にある。

### 機体に依らないものは rabcl に置く

通信プロトコル、モータの CAN フレーム、制御器は rabcl、ESP-IDF のドライバは rabcl_esp32 に置く。このリポジトリに置くのは、機体の定義（`robot.hpp` / `board.hpp`）とタスクの組み立てだけ。新しく要る部品も、機体に依らないものは rabcl 側に足す。

定数の値と、その値にした根拠はコードのコメントに書く。

### 起動と復電で待たない、勝手に動かない

試合中にモータの電源（24V）が切られ、復電でコールドスタートすることを前提にしている。

- 起動シーケンスに待ちを入れない。IMU は無効の状態で始め、初期化できた時点から使う。IMU が無い間、胴体の向きは旋回速度の積分で代用する
- モータは、フィードバックが来るまで指令を送らない（未配線のモータでバスを埋めない）。来たら現在角を目標にして始め、ランプで指令の姿勢へ寄せる。目標との差が大きくても全力で動き出さない
- 首は PC から最初の目標が来るまでトルクを出さない。首 Yaw は、電源が入ってから最初のフィードバック 3 枚が来るまでもトルクを出さない（最初のフレームの角度が当てにならない）

### 指令が途絶えたら立ったまま止まる

PC からの指令が途絶えると、車輪は停止、無限回転は解除、射出と装填は停止、首と脚は最後の姿勢を保持する。指令が戻れば自動で復帰する。

### モータの電源だけが落ちたとき

マイコンが生きたまま 24V だけ切れた場合、フィードバックが止まった関節を電源断として扱い、指令を止める。復電でフィードバックが戻れば再びイネーブルし、起動時と同じく現在角からランプで戻る。

### CAN は等間隔に 1 台ずつ

指令をまとめて出さず、0.5 ms ごとに 1 台へ送り、送る直前にその関節の指令を計算する。どちらのバスも、指令とフィードバックを合わせて毎秒 4,000 フレーム、バス負荷は約 5 割になる。

### 視点基準で動かす

- 車体速度は視点（首の向き）基準で受け、首 Yaw の角度で車輪の座標へ回す
- 首は IMU で測った向きを目標に保つ。Yaw を地面に対して保つのは無限回転中だけで、普通の旋回では首は胴体と一緒に回る
- 車輪の速度が上限を超えるときは、並進だけを縮めて旋回を保つ。旋回は視点保持の前提なので削らない

### 脚は柔らかく支える

脚は MIT モードの弱い kp / kd に、荷重分と摩擦分のフィードフォワードを足して支える。位置で固めず、段差で動ける余裕を残す。

トルクかロータ温度が上限を超えた脚、モータ自身が異常を返した脚は、ディセーブルして再起動まで戻さない。

### 射出 ESC に校正パルスを出さない

BLHeli_S はスロットル範囲を EEPROM に保存するので、起動のたびに校正する必要がない。マイコンだけがリセットされることがあり、アーミング済みの ESC に校正用の高いパルスを出すとフルスロットルになる。通常ファームは、校正に入る高さのパルスを出せないようにしてある。校正が要るときは専用のビルドで行う。

### 装填の詰まりは自分で戻す

球が噛んだときは負荷と電流で検知し、整数セル戻して進め直す。決めた回数で直らなければ止め、逆転の操作で解除する。

## ライセンス

MIT。[LICENSE](./LICENSE) を参照。
