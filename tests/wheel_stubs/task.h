#pragma once
#include "FreeRTOS.h"
inline TaskHandle_t xTaskCreateStatic(void (*)(void*), const char*, unsigned, void*, UBaseType_t,
                                     StackType_t*, StaticTask_t* task) { return task; }
inline TickType_t xTaskGetTickCount() { return 0; }
inline void vTaskDelayUntil(TickType_t*, TickType_t) {}
inline unsigned ulTaskNotifyTake(int, TickType_t) { return 0; }
inline void xTaskNotifyGive(TaskHandle_t) {}
