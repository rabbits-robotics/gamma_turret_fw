// 偽の FreeRTOS と esp_timer を、テストから動かす口。
// タスクは 1 つずつスレッドを持つが、同時には 1 つしか動かない。RunTask で動かし、待つ関数に来たら戻ってくる。
// 動く順番はテストが決めるので、同じ入力なら、いつも同じ結果になる
#ifndef FAKE_RTOS_HPP_
#define FAKE_RTOS_HPP_

#include <cstdint>

namespace fake_rtos
{

void Reset();  // 時刻を 0 に戻す。前のテストのタスクとタイマーは、持ち主が消してあること
void SetTime(int64_t now_us);

// name のタスクを、次に待つところまで動かす。無ければ false
bool RunTask(const char * name);
// name のタイマーを 1 回呼ぶ。動いていなければ false
bool FireTimer(const char * name);

// 偽の入出力から呼ぶ。待っているタスクを止めて、RunTask に戻る。次の RunTask で続きから動く
void Block();

}  // namespace fake_rtos

#endif  // FAKE_RTOS_HPP_
