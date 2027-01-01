#include "fake_rtos.hpp"

#include <algorithm>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>

struct FakeTask
{
  TaskFunction_t entry;
  void * arg;
  std::string name;
  std::thread thread;
  bool stop = false;
  bool finished = false;
};

struct FakeTimer
{
  esp_timer_cb_t callback;
  void * arg;
  std::string name;
  bool running = false;
};

struct FakeMutex
{
};

namespace
{

// 待っているタスクを終わらせるために投げる
struct TaskStop
{
};

std::mutex g_mutex;
std::condition_variable g_turn_changed;
FakeTask * g_running = nullptr;  // 動く番のタスク。nullptr はテストの番（g_mutex で守る）
thread_local FakeTask * t_self = nullptr;

int64_t g_now_us = 0;
std::vector<FakeTask *> g_tasks;
std::vector<FakeTimer *> g_timers;

void WaitForTurn(FakeTask * self)
{
  std::unique_lock<std::mutex> lock(g_mutex);
  g_turn_changed.wait(lock, [self] {return g_running == self;});
}

void PassTurn(FakeTask * to)
{
  {
    std::lock_guard<std::mutex> lock(g_mutex);
    g_running = to;
  }
  g_turn_changed.notify_all();
}

void TaskMain(FakeTask * self)
{
  t_self = self;
  WaitForTurn(self);
  if (!self->stop) {
    try {
      self->entry(self->arg);
    } catch (const TaskStop &) {
    }
  }
  self->finished = true;
  PassTurn(nullptr);
}

// task に番を渡し、戻ってくるまで待つ
void Switch(FakeTask * task)
{
  PassTurn(task);
  WaitForTurn(nullptr);
}

}  // namespace

namespace fake_rtos
{

void Reset()
{
  g_now_us = 0;
}

void SetTime(int64_t now_us)
{
  g_now_us = now_us;
}

bool RunTask(const char * name)
{
  for (FakeTask * task : g_tasks) {
    if (task->name == name && !task->finished) {
      Switch(task);
      return true;
    }
  }
  return false;
}

bool FireTimer(const char * name)
{
  for (FakeTimer * timer : g_timers) {
    if (timer->name == name && timer->running) {
      timer->callback(timer->arg);
      return true;
    }
  }
  return false;
}

void Block()
{
  FakeTask * self = t_self;
  PassTurn(nullptr);
  WaitForTurn(self);
  if (self->stop) {
    throw TaskStop{};
  }
}

}  // namespace fake_rtos

// --- freertos/task.h ---

BaseType_t xTaskCreate(
  TaskFunction_t entry, const char * name, uint32_t, void * arg, UBaseType_t, TaskHandle_t * handle)
{
  auto * task = new FakeTask;
  task->entry = entry;
  task->arg = arg;
  task->name = name;
  task->thread = std::thread(TaskMain, task);
  g_tasks.push_back(task);
  if (handle != nullptr) {
    *handle = task;
  }
  return pdPASS;
}

void vTaskDelete(TaskHandle_t task)
{
  task->stop = true;
  if (!task->finished) {
    Switch(task);
  }
  task->thread.join();
  g_tasks.erase(std::remove(g_tasks.begin(), g_tasks.end(), task), g_tasks.end());
  delete task;
}

TickType_t xTaskGetTickCount(void)
{
  return static_cast<TickType_t>(g_now_us * configTICK_RATE_HZ / 1000000);
}

void vTaskDelayUntil(TickType_t * last_wake, TickType_t period)
{
  *last_wake += period;
  fake_rtos::Block();
}

// --- freertos/semphr.h（同時に 1 つしか動かないので、取り合いは起きない） ---

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
  return new FakeMutex;
}

void vSemaphoreDelete(SemaphoreHandle_t mutex)
{
  delete mutex;
}

BaseType_t xSemaphoreTake(SemaphoreHandle_t, TickType_t)
{
  return pdTRUE;
}

BaseType_t xSemaphoreGive(SemaphoreHandle_t)
{
  return pdTRUE;
}

// --- esp_timer.h ---

int64_t esp_timer_get_time(void)
{
  return g_now_us;
}

esp_err_t esp_timer_create(const esp_timer_create_args_t * args, esp_timer_handle_t * out)
{
  auto * timer = new FakeTimer;
  timer->callback = args->callback;
  timer->arg = args->arg;
  timer->name = args->name;
  g_timers.push_back(timer);
  *out = timer;
  return ESP_OK;
}

esp_err_t esp_timer_start_periodic(esp_timer_handle_t timer, uint64_t)
{
  timer->running = true;
  return ESP_OK;
}

esp_err_t esp_timer_stop(esp_timer_handle_t timer)
{
  timer->running = false;
  return ESP_OK;
}

esp_err_t esp_timer_delete(esp_timer_handle_t timer)
{
  g_timers.erase(std::remove(g_timers.begin(), g_timers.end(), timer), g_timers.end());
  delete timer;
  return ESP_OK;
}
