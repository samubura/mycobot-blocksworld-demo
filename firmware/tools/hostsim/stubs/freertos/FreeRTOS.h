#pragma once
#include <cstdint>
typedef void* SemaphoreHandle_t; typedef void* TaskHandle_t; typedef uint32_t TickType_t;
#define portMAX_DELAY 0xffffffff
#define pdMS_TO_TICKS(x) (x)
void vTaskDelay(TickType_t);
int xTaskCreatePinnedToCore(void (*)(void*), const char*, uint32_t, void*, int, TaskHandle_t*, int);
