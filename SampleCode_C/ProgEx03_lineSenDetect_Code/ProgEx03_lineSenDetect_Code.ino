/* -----------------------------------------------------------------------------
 *  ProgEx03_lineSenDetect_Code.ino:
 *  ライントレースセンサ(sens_1～sens_4)の動作確認プログラム演習
 *  - 各センサのアナログ値(0～4095)をリードする
 *  - 閾値を設定して、各センサのライン検出結果(1:検出, 0:非検出)を求める
 *  - 結果をシリアルモニターに表示する(115200bps)
 *  ※車輪は動かさない。ロボットを手で持ち、センサをラインの上/外に動かして確認する
 *                                            2026.11.27
--------------------------------------------------------------------------------*/
#include <Wire.h>
#include <Ticker.h>
#include "EducarSpiconLib_v1.h"    //ロボット制御用ヘッダファイル

Ticker timerLoop;
void timerloop();                  //タイマー割込み timerloop関数
Ticker timerLoopMonitor;
void timerloopMonitor();           //状態変数表示のためのtimerloop関数

//--Struct 宣言
LineSen my_ls;                     //ライントレースセンサ構造体

//--グローバル変数
int lineTh = 100;                 //ライン検出用の閾値(0～4095) 表示されるアナログ値を見て調整する

///////////SETUP///////////////////////////////
void setup(){
  Wire.begin();

  Serial.begin(115200);            //PCとの通信速度 115200 bpsに設定

  robotSetup();                    //ロボット制御用セットアップ関数 robotのGIO等の設定

  Serial.println("----------------------------------------------------------------------");
  Serial.println(" Line sensor check : val = analog value(0-4095), det = 1:line 0:no line");
  Serial.println("----------------------------------------------------------------------");
  delay(1000);

  timerLoop.attach_ms(SAMP_TIMEms,timerloop);                 //timerloop関数をSAMP_TIMEmsで設定
  timerLoopMonitor.attach_ms(Disp_TIMEms,timerloopMonitor);   //timerloopMonitor関数をDisp_TIMEmsで設定
}


//////////ユーザプログラム/////////////////////////////
void loop() {
  delay(10);
}  //loop()


///////////Timerloop //////////////////////////////////////////
//------一定時間に呼び出される関数。正確な時間間隔で実行する必要があるコードを書く
void timerloop(){

//------------------ライントレースセンサのアナログ値をリード
  my_ls.val1 = sen_readLineSen(1);            //sens_1のアナログ値
  my_ls.val2 = sen_readLineSen(2);            //sens_2のアナログ値
  my_ls.val3 = sen_readLineSen(3);            //sens_3のアナログ値
  my_ls.val4 = sen_readLineSen(4);            //sens_4のアナログ値

//------------------閾値を設定してライン検出結果を取得
  my_ls.detect1 = sen_detectLine(1, lineTh);  //sens_1のライン検出結果
  my_ls.detect2 = sen_detectLine(2, lineTh);  //sens_2のライン検出結果
  my_ls.detect3 = sen_detectLine(3, lineTh);  //sens_3のライン検出結果
  my_ls.detect4 = sen_detectLine(4, lineTh);  //sens_4のライン検出結果
}


///---serialで表示---
void timerloopMonitor(){
  Serial.print("  val1:");  Serial.print(my_ls.val1);     //sens_1のアナログ値
  Serial.print("  val2:");  Serial.print(my_ls.val2);     //sens_2のアナログ値
  Serial.print("  val3:");  Serial.print(my_ls.val3);     //sens_3のアナログ値
  Serial.print("  val4:");  Serial.print(my_ls.val4);     //sens_4のアナログ値
  Serial.print("  det:");
  Serial.print(my_ls.detect1);                            //sens_1の検出結果
  Serial.print(my_ls.detect2);                            //sens_2の検出結果
  Serial.print(my_ls.detect3);                            //sens_3の検出結果
  Serial.print(my_ls.detect4);                            //sens_4の検出結果
  Serial.println();
}
///-----
