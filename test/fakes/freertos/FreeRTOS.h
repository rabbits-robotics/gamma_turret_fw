// fake: freertos/FreeRTOS.h。タスクは同時に 1 つしか動かない（fake_rtos.hpp）ので、critical section は何もしない
#ifndef FAKES__FREERTOS__FREERTOS_H_
#define FAKES__FREERTOS__FREERTOS_H_

#include <cstdint>

typedef uint32_t TickType_t;
typedef int BaseType_t;
typedef unsigned int UBaseType_t;
typedef int portMUX_TYPE;

#define configTICK_RATE_HZ 100  // ファームウェアの CONFIG_FREERTOS_HZ と同じ
#define pdTRUE 1
#define pdFALSE 0
#define pdPASS 1
#define pdFAIL 0
#define portMAX_DELAY 0xFFFFFFFFu
#define pdMS_TO_TICKS(ms) ((TickType_t)(((uint64_t)(ms) * configTICK_RATE_HZ) / 1000))
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(lock) ((void)(lock))
#define portEXIT_CRITICAL(lock) ((void)(lock))
#define taskENTER_CRITICAL(lock) ((void)(lock))
#define taskEXIT_CRITICAL(lock) ((void)(lock))

#endif  // FAKES__FREERTOS__FREERTOS_H_
