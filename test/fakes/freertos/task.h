// fake: freertos/task.h（中身は fake_rtos.cpp）
#ifndef FAKES__FREERTOS__TASK_H_
#define FAKES__FREERTOS__TASK_H_

#include "freertos/FreeRTOS.h"

typedef void (* TaskFunction_t)(void * arg);
typedef struct FakeTask * TaskHandle_t;

BaseType_t xTaskCreate(
  TaskFunction_t entry, const char * name, uint32_t stack_bytes, void * arg, UBaseType_t priority,
  TaskHandle_t * handle);
void vTaskDelete(TaskHandle_t task);
TickType_t xTaskGetTickCount(void);
void vTaskDelayUntil(TickType_t * last_wake, TickType_t period);

#endif  // FAKES__FREERTOS__TASK_H_
