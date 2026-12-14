/* -----------------------------------------------------------------------------
 *  ProgEx02_servoRotateDuty_Code.ino:
 *  手首・グリッパーの2個のサーボの動作確認プログラム演習
 *  - duty(0～100%、50で中立)を与えて、各サーボを動かす
 *  - 手首 → グリッパーの順に、中立 → 最小側 → 中立 → 最大側 と1個ずつ動かす
 *  - duty とパルス幅(us)をシリアルモニターに表示する(115200bps)
 *  ※車輪は動かさない。サーボの電源・配線は Document_origin/servoOutput_spec.md を参照
 *                                            2026.12.14
--------------------------------------------------------------------------------*/
#include <Wire.h>
#include <Ticker.h>
#include "EducarSpiconLib_v1.h"    //ロボット制御用ヘッダファイル

Ticker timerLoop;
void timerloop();                  //タイマー割込み timerloop関数
Ticker timerLoopMonitor;
void timerloopMonitor();           //状態変数表示のためのtimerloop関数

//--Struct 宣言
Arm my_wrist;                      //手首サーボの構造体
Arm my_gripper;                    //グリッパーサーボの構造体

//--グローバル変数
int moveTime = 2000;               //1動作の時間(ms)

///////////SETUP///////////////////////////////
void setup(){
  Wire.begin();

  Serial.begin(115200);            //PCとの通信速度 115200 bpsに設定

  robotSetup();                    //ロボット制御用セットアップ関数 robotのGIO等の設定

  my_wrist.duty = 50;              //手首サーボを中立位置に設定
  my_gripper.duty = 50;            //グリッパーサーボを中立位置に設定

  Serial.println("----------------------------------------------------------------------");
  Serial.println(" Servo check : duty = 0-100% (50:neutral), pwm = pulse width(us)");
  Serial.println("----------------------------------------------------------------------");
  delay(1000);

  timerLoop.attach_ms(SAMP_TIMEms,timerloop);                 //timerloop関数をSAMP_TIMEmsで設定
  timerLoopMonitor.attach_ms(Disp_TIMEms,timerloopMonitor);   //timerloopMonitor関数をDisp_TIMEmsで設定
}


//////////ユーザプログラム/////////////////////////////
void loop() {

//------------------手首サーボを動かす(グリッパーは中立のまま)
  my_wrist.duty = 50;              //中立位置へ
  delay(moveTime);
  my_wrist.duty = 0;               //設定範囲の最小側へ
  delay(moveTime);
  my_wrist.duty = 50;              //中立位置へ
  delay(moveTime);
  my_wrist.duty = 100;             //設定範囲の最大側へ
  delay(moveTime);
  my_wrist.duty = 50;              //中立位置に戻す

//------------------グリッパーサーボを動かす(手首は中立のまま)
  my_gripper.duty = 50;            //中立位置へ
  delay(moveTime);
  my_gripper.duty = 0;             //設定範囲の最小側へ
  delay(moveTime);
  my_gripper.duty = 50;            //中立位置へ
  delay(moveTime);
  my_gripper.duty = 100;           //設定範囲の最大側へ
  delay(moveTime);
  my_gripper.duty = 50;            //中立位置に戻す
}  //loop()


///////////Timerloop //////////////////////////////////////////
//------一定時間に呼び出される関数。正確な時間間隔で実行する必要があるコードを書く
void timerloop(){

//------------------サーボへ出力
  wrist_servoOutput(my_wrist.duty);           //手首サーボへpwm出力
  gripper_servoOutput(my_gripper.duty);       //グリッパーサーボへpwm出力
}


///---serialで表示---
void timerloopMonitor(){
  Serial.print("  wristDuty:");    Serial.print(my_wrist.duty);     //手首サーボのduty(%)
  Serial.print("  wristPwm:");     Serial.print(my_wrist.pwm);      //手首サーボのパルス幅(us)
  Serial.print("  gripperDuty:");  Serial.print(my_gripper.duty);   //グリッパーサーボのduty(%)
  Serial.print("  gripperPwm:");   Serial.print(my_gripper.pwm);    //グリッパーサーボのパルス幅(us)
  Serial.println();
}
///-----
