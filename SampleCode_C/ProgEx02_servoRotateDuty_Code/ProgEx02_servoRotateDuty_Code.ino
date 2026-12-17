/* -----------------------------------------------------------------------------
 *  ProgEx02_servoRotateDuty_Code.ino:
 *  手首・グリッパーの2個のサーボを動かすプログラム演習
 *  - duty(0～100%、50で中立)を与えて、2個のサーボを同時に動かす
 *  - 最小側(3s) → 中立(1s) → 最大側(3s) → 中立(1s) を繰り返す
 *  - duty とパルス幅(us)をシリアルモニターに表示する(115200bps)
 *  ※車輪は動かさない
 *                                            2023.06.27  by jeong
 *  手首・グリッパーの2個のサーボを動かすコードを追加    2026.11.10
--------------------------------------------------------------------------------*/
#include <Wire.h>                       
#include <Ticker.h>
#include "EducarSpiconLib_v1.h"    //ロボット制御用ヘッダファイル

Ticker timerLoop;
void timerloop();                  //タイマー割込み timerloop関数
Ticker timerLoopMonitor;
void timerloopMonitor();                 //状態変数表示のためのtimerloop関数

//--Struct 宣言
Arm my_wrist;                     //手首サーボの構造体
Arm my_gripper;                   //グリッパーサーボの構造体

//--グローバル変数
int motionNum = 1;                //動作順番制御変数(case文の変数)

///////////SETUP///////////////////////////////
void setup(){
  Wire.begin();                  //(230712_OG)
  
  Serial.begin(115200);          //　Serial_1との通信速度(PCとの通信 115200 bpsに設定 
  
  robotSetup();                  //　ロボット制御用セットアップ関数 robotのGIO等の設定

  my_wrist.duty = 50;            //　手首サーボを中立位置に設定
  my_gripper.duty = 50;          //　グリッパーサーボを中立位置に設定

  delay(5000);                   // 5s後に制御開始
  
  timerLoop.attach_ms(SAMP_TIMEms,timerloop);  //timerloop関数をSAMP_TIMEmsで設定
  timerLoopMonitor.attach_ms(Disp_TIMEms,timerloopMonitor);  //timerloop関数をSAMP_TIMEmsで設定
                 
}


//////////ユーザプログラム/////////////////////////////
void loop() {
 
 my_wrist.duty = 0;               //手首サーボを設定範囲の最小側へ
 my_gripper.duty = 0;             //グリッパーサーボを設定範囲の最小側へ
 delay(3000);

 my_wrist.duty = 50;              //手首サーボを中立位置へ
 my_gripper.duty = 50;            //グリッパーサーボを中立位置へ
 delay(1000);

 my_wrist.duty = 100;             //手首サーボを設定範囲の最大側へ
 my_gripper.duty = 100;           //グリッパーサーボを設定範囲の最大側へ
 delay(3000);

 my_wrist.duty = 50;              //手首サーボを中立位置へ
 my_gripper.duty = 50;            //グリッパーサーボを中立位置へ
 delay(1000);
}  //loop()


///////////Timerloop //////////////////////////////////////////
void timerloop(){
  //------一定時間に呼び出される関数。正確な時間間隔で実行する必要があるコードを書く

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











 
