
#pragma once
#include "FreeRTOS.h"
#include <cstddef>
struct StaticTask_t {};
struct EndCycle {};
using StackType_t = std::uint32_t;
using TaskFunction_t = void (*)(void*);
inline TaskFunction_t consoleEntry = nullptr;
inline TickType_t tick = 0;
inline StaticTask_t* xTaskCreateStatic(TaskFunction_t task, const char*, std::size_t, void*,
                                      UBaseType_t, StackType_t*, StaticTask_t* control) {
    consoleEntry = task;
    return control;
}
inline TickType_t xTaskGetTickCount() { return tick; }
inline void vTaskDelayUntil(TickType_t* previous, TickType_t period) {
    tick = (*previous += period);
    throw EndCycle{};
}
