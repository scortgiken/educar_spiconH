# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## 概要

ESP32を使った差動二輪ロボット（Educar）の制御演習用Arduinoスケッチ集。車輪エンコーダ読み取り、車輪速度PI制御、走行状態（速度・距離・角度）の計測、シリアル／Wi-Fi操作、手首・グリッパーサーボ出力の例を含む。コメントや文書はすべて日本語。

## ビルド・書き込み

- 環境: Arduino IDE 2.x、ESP32 Arduino（esp32 by Espressif Systems）**3.x系**、RotaryEncoderライブラリ（mathertel/RotaryEncoder、ZIPからインストール）。
- 各フォルダーが独立したスケッチ。フォルダー内の`.ino`をArduino IDEで開き、ボードとポートを選んで書き込む。シリアルモニターは115200bps。
- このリポジトリには自動テストやリンターはない。動作確認は実機で行う。
- コンパイルの確認は、Arduino IDEに同梱されているarduino-cliで行える（このPCにはesp32コア3.3.12とRotaryEncoderがインストール済み）:
  ```powershell
  & "C:\Program Files\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe" compile --fqbn esp32:esp32:esp32 .\Prog05_contVfOmegaSerial_PI
  ```
- Arduinoはスケッチフォルダー内の`.cpp`をすべてコンパイルする。旧版のライブラリファイル（例: `EducarSpiconLib_alpha.1.1.cpp`）や別のプログラムのファイルが同じフォルダーにあると、関数の二重定義でエラーになる。

## アーキテクチャ

### ライブラリはフォルダーごとのコピー

`EducarSpiconLib_v1.h`／`.cpp`は各スケッチフォルダーにコピーとして置かれている。最新版のマスターは`EducarSpiconLib_v1/`フォルダー（ライントレースセンサの要件書は`Document_origin/requirement_linesen.md`）。ライブラリはまずマスターを修正し、ユーザーの指示があったときに各スケッチフォルダーへ反映する。現在は全フォルダーが同じ版で、ライントレースセンサ関数（`sen_readLineSen()`、`sen_detectLine()`）が入っている。LineSen構造体は配列を使わず、`val1`〜`val4`、`thres1`〜`thres4`、`detect1`〜`detect4`のメンバーで持つ。サーボのピンは仕様書どおりGPIO16／17（PSRAM搭載モデルでは使用可否を要確認）。

### ライブラリの構成（`EducarSpiconLib_v1.cpp`）

- 内部状態は`.cpp`内の静的構造体（`Wheel lwh, rwh`、`DiffWheelRobot dwr`、`IMU imu`）で持つ。外部へは`wh_cal*()`で計算し、`wh_get*()`／`rb_get*()`で取得する、「計算関数＋getter」の形にしている。
- 接頭辞: `wh_`＝車輪、`rb_`＝ロボット本体（運動学・積分）、`sen_`＝MPU-6050 IMU、`*_servoOutput`＝サーボ。
- `robotSetup()`でLEDCの割り当て（車輪: ch0／ch1、2.5kHz・13bit。サーボ: ch2／ch3、50Hz・16bit）と、エンコーダ4ピンのCHANGE割り込み（`ISR()`→RotaryEncoderの`tick()`）を設定する。
- LEDCは3.x系のAPIを使う: `ledcAttachChannel()`と`ledcWriteChannel()`。3.x系の`ledcWrite()`は第1引数がピン番号なので、チャンネル指定の出力に使わないこと。
- 機構定数（`whR`、`bwh`）、モーターとエンコーダの回転方向（`moLdir`など）、ピン番号、`SAMP_TIMEms`（20ms）は`EducarSpiconLib_v1.h`の`#define`で定義する。積分（距離・角度）は`SAMP_TIMEms`を周期とみなして計算する。
- 単位に注意: 車輪の角度・角速度は**deg**、deg/s。ロボットの`phi`と`dphi`は**rad**、rad/s。`wh_getGoalAngVel*()`はrad/sを返すので、スケッチ側で`*Rad2Deg`してから`wh_piAngVel*()`に渡す。

### スケッチ（`.ino`）の共通パターン

1. `setup()`: `Wire.begin()`、`Serial.begin(115200)`、`robotSetup()`のあと、Tickerで`timerloop`（`SAMP_TIMEms`周期の制御）と`timerloop1`（`Disp_TIMEms`周期のシリアル表示）を起動する。
2. `timerloop()`: 計測（`wh_calAngle*`、`wh_calAngVel*`、`rb_cal*`）→取得（`*_get*`）→目標生成（`rb_calDiffWheelGoalAngularVelocity(vf_d, dphi_d)`）→PI制御（`wh_piAngVel*`）→出力（`wh_motorOutput*`）の順に処理する。
3. `loop()`: 操作入力のみ（シリアルコマンドの解析、`wifiLoop()`など）。`my_rb.vf_d`と`my_rb.dphi_d`を書き換えて目標を与える。

- 構造体`my_lw`、`my_rw`、`my_rb`、`my_IMU`は`.ino`側のグローバル変数。`EducarUiWifi1.0.cpp`は`extern DiffWheelRobot my_rb`で目標値を書き換える。
- `.cpp`は`extern Arm my_wrist; extern Arm my_gripper;`を参照するので、サーボ関数を使うスケッチでは`.ino`側にこの2つを定義する（`ProgEx02`、`Prog02`、`ProgCheck`は定義済み）。サーボ関数を呼ばないスケッチは、未定義のままでもリンク時に未使用関数が除去されるためビルドできる。
- IMU（`sen_*`）の呼び出しは、各スケッチでコメントアウトしてある。

### Prog06（Wi-Fi）

`EducarUiWifi1.0.cpp`はSoftAP（固定IP 192.168.0.3）を立ち上げ、`WiFiServer`でHTMLを返す。押されたボタンは、GETのクエリ（`?fo`、`?ba`、`?le`、`?ri`、`?st`、`?v005`など）で判定する。SSIDとパスワードはソースに直接書かれていて、利用者が変更する前提。外部へ共有する際は認証情報を含めないこと。

## ドキュメント

- `Document_origin/`: 元の文書。`requirement.md`（3.x移行の要件。**LEDC API以外の制御処理、ピン、チャンネル、`.ino`の動作は変えない**方針）、`changeLog/change.md`、`Iinstallation/installationSetupManual.md`（図付きの環境構築手順）。
- `Document/Installation/`: 環境構築手順のdocxとpdf。
- `Document_origin/servoOutput_spec.md`: サーボの仕様、配線と電源の注意点。
- `Document_origin/`はGitHubには載せない（`.gitignore`で除外）。`ROS2/01_spiconhRos2Basic/Prog_spiconhRos2Basic/wifi_config.h`も実際の認証情報を含むため除外している（パターンは`**/Prog_spiconhRos2Basic/wifi_config.h`）。

## GitHubへのプッシュ

リモートは2つある。

| リモート | リポジトリ | ブランチ | 役割 |
|---|---|---|---|
| `origin` | jeonghsrl/EducarSpiconLib | `main` | 開発用。変更はまずここにコミットする |
| `scort` | scortgiken/educar_spiconH | `EcucarSpiconLib_v1`（既定。つづりはこのまま） | 配布用。`origin/main`の内容を反映する。直接作業はしない |

- プッシュはユーザーの指示があったときだけ行う。順番は`origin`、`scort`の順。
- 強制プッシュはしない。`scort`の`EducarSpiconLib_alpha.1`ブランチ（旧版）は触らない。
- `Document_origin/`と`**/Prog_spiconhRos2Basic/wifi_config.h`は公開しない（`.gitignore`で除外）。プッシュ前に`git ls-files | grep wifi_config.h$`の結果が空であることを確かめる。
- コミットメッセージは日本語で書き、最後に`Co-Authored-By`の行を付ける。

### originへのプッシュ

```powershell
git push origin main
```

### scortへのプッシュ

2つのリポジトリの履歴は、2026-12-16のマージ（`580b238`）でつながっている。作業ブランチは毎回作り、終わったら消す。

```powershell
git fetch scort
git switch -c scort-merge scort/EcucarSpiconLib_v1
git merge main                     # 競合したら基本はmain側を採用する。scort側にだけあるファイル(LICENSEなど)は残す
git push scort scort-merge:EcucarSpiconLib_v1
git switch main
git branch -D scort-merge
```
