# EducarSpiconLib_v1

ESP32を使った差動二輪ロボットの制御演習用プログラム集です。車輪エンコーダの読み取り、速度PI制御、走行状態の計測、シリアル／Wi-Fi操作、手首・グリッパーサーボの出力、ライントレースセンサの読み取りの例を含みます。

変更履歴は[CHANGELOG.md](CHANGELOG.md)を参照してください。

## 動作環境

- Arduino IDE 2.x
- ESP32 Arduino（Espressif Systems）3.x系
- RotaryEncoderライブラリ
- `SampleCode_ROS2/`のプログラムには、micro_ros_arduinoライブラリも必要です。

セットアップ手順は`Document/Installation/`の環境構築手順（PDF・Word版）を参照してください。各プログラムは、それぞれのスケッチフォルダー内にある`.ino`ファイルをArduino IDEで開いて使用します。

## フォルダー構成

| フォルダー／ファイル | 内容 |
|---|---|
| `EducarSpiconLib_v1/` | ライブラリ（`EducarSpiconLib_v1.h`／`.cpp`）の最新版（マスター） |
| `SampleCode_C/` | Arduinoスケッチ集（以下の各フォルダー） |
| `SampleCode_C/ProgEx01_wheelRotatePwm_Code/` | 左右車輪へPWM指令を出す基本例 |
| `SampleCode_C/ProgEx02_servoRotateDuty_Code/` | 手首・グリッパーの2個のサーボを動かす動作確認例 |
| `SampleCode_C/ProgEx03_lineSenDetect_Code/` | ライントレースセンサの値と検出結果を表示する例 |
| `SampleCode_C/Prog05_contVfOmegaSerial_PI/` | シリアル入力による前進・旋回速度PI制御 |
| `SampleCode_C/Prog06_contVfOmegaWifi_PI/` | WebUIから操作する前進・旋回速度PI制御 |
| `SampleCode_C/ProgCheck_contHeadingSteeringVel/` | 前進・旋回速度と距離・角度の計測確認 |
| `SampleCode_ROS2/` | micro-ROS（ROS 2）のスケッチ集 |
| `SampleCode_ROS2/01_spiconhRos2Basic/` | micro-ROS（ROS 2）から操作する例（複数台のWi-Fi接続に対応） |
| `Document/Installation/` | Arduino IDE、ESP32環境、ライブラリの設定手順（PDF・Word版） |

各プログラムフォルダーには、使用する`EducarSpiconLib_v1.h`と`EducarSpiconLib_v1.cpp`のコピーが含まれます。ライブラリを修正するときは、まず`EducarSpiconLib_v1/`のマスターを修正し、各フォルダーへコピーしてください。`SampleCode_C/Prog06_contVfOmegaWifi_PI/`には、Wi-FiとWebUIを扱う`EducarUiWifi1.0.cpp`もあります。フォルダーごとにスケッチとして開き、別のプログラムの`.ino`やライブラリ実装と混在させないでください（Arduinoはフォルダー内の`.cpp`をすべてコンパイルするため、関数の二重定義でエラーになります）。

## 前バージョンからの主な変更点

旧バージョン（alpha.1.1）から、Arduino IDE 2.xおよびESP32 Arduino 3.x系に対応しました。

- LEDC初期化を`ledcSetup()`／`ledcAttachPin()`から`ledcAttachChannel()`へ移行。
- PWM出力を`ledcWrite()`から`ledcWriteChannel()`へ移行。左右車輪のチャンネル割り当て、周波数、分解能は維持。
- ライブラリのファイル名を`EducarSpiconLib_alpha.1.1.h/.cpp`から`EducarSpiconLib_v1.h/.cpp`へ変更。
- 手首・グリッパー用の`wrist_servoOutput()`と`gripper_servoOutput()`を追加。`Arm`構造体の位置指令duty（0～100）をパルス幅に変換して出力し、50を中立位置として扱います。
- ライントレースセンサ用の`sen_readLineSen()`と`sen_detectLine()`を追加。`LineSen`構造体は配列を使わず、`val1`～`val4`（アナログ値）、`thres1`～`thres4`（閾値）、`detect1`～`detect4`（検出結果）で値を持ちます。

## 各プログラム

### `SampleCode_C/ProgEx01_wheelRotatePwm_Code/`

左右の車輪へ正転・停止・逆転のPWM指令を順番に出す基本演習です。車輪モーター出力の確認に使います。

### `SampleCode_C/ProgEx02_servoRotateDuty_Code/`

手首とグリッパーのサーボの動作確認用の演習です。車輪は動かしません。2個のサーボを同時に、最小側 → 中立 → 最大側 → 中立の順に動かし、dutyとパルス幅をシリアルモニターに表示します。

### `SampleCode_C/ProgEx03_lineSenDetect_Code/`

ライントレースセンサ（sens_1～sens_4）のアナログ値と、閾値によるライン検出結果（1:検出、0:非検出）をシリアルモニターに表示する演習です。車輪は動かしません。閾値はスケッチ内の`lineTh`で設定します。

### `SampleCode_C/Prog05_contVfOmegaSerial_PI/`

シリアルモニターから前進速度`vf_d`と旋回速度`dphi_d`を入力し、左右車輪の速度PI制御で走行させる演習です。入力形式は`01 vf_d dphi_d`です。

### `SampleCode_C/Prog06_contVfOmegaWifi_PI/`

Wi-Fi経由のWebUIからロボットを操作し、前進・旋回速度を左右車輪の速度PI制御で実現する演習です。使用前に`EducarUiWifi1.0.cpp`のWi-Fi設定（SSID、パスワード）を変更してください。

### `SampleCode_C/ProgCheck_contHeadingSteeringVel/`

一定距離の前進と旋回を行い、前進速度・距離および旋回速度・角度の計測値をシリアルモニターに表示する確認用プログラムです。

### `SampleCode_ROS2/01_spiconhRos2Basic/`

micro-ROSを使い、PCのROS 2からロボットを操作する例です。スケッチは`Prog_spiconhRos2Basic/`フォルダーにあり、使い方は[README.md](SampleCode_ROS2/01_spiconhRos2Basic/README.md)にまとめてあります。接続方法（Wi-Fi／USBシリアル）は`ros2robocar.h`の`USE_WIFI_TRANSPORT`で選びます。Wi-Fiで使う場合は、`wifi_config.example.h`をコピーして`wifi_config.h`を作り、SSID、パスワード、micro-ROS AgentのIPアドレスを設定してください（`wifi_config.h`はリポジトリに含めません）。複数台の識別と使い方は[MULTI_ROBOT_WIFI.md](SampleCode_ROS2/01_spiconhRos2Basic/Prog_spiconhRos2Basic/MULTI_ROBOT_WIFI.md)を参照してください。

## 使用上の注意

- 各プログラムはロボット実機のピン配置やモーター・サーボに合わせて設定を確認してから使用してください。
- サーボのPWM出力ピンはGPIO4（手首）とGPIO2（グリッパー）です。GPIO2は起動モードを決めるストラッピングピンで、基板によってはオンボードLEDにもつながっています。書き込みや起動がうまくいかない場合は、サーボの信号線を外して確認してください。サーボには電流容量に余裕のある電源を使い、外部電源を使う場合はESP32と電源のGNDを共通にしてください。
- Wi-Fiの設定はソース内（`EducarUiWifi1.0.cpp`、`wifi_config.h`）で管理されています。共有・公開する場合は、個人や組織の認証情報を含めないようにしてください。
