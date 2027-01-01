// fake: esp_log.h（何も出さない。引数は使ったことにする）
#ifndef FAKES__ESP_LOG_H_
#define FAKES__ESP_LOG_H_

#include "esp_err.h"

template<typename ... Args>
inline void FakeLog(const char *, const char *, Args && ...)
{
}

#define ESP_LOGE(tag, ...) FakeLog(tag, __VA_ARGS__)
#define ESP_LOGW(tag, ...) FakeLog(tag, __VA_ARGS__)
#define ESP_LOGI(tag, ...) FakeLog(tag, __VA_ARGS__)
#define ESP_LOGD(tag, ...) FakeLog(tag, __VA_ARGS__)

#endif  // FAKES__ESP_LOG_H_
