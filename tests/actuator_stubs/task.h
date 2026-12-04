#pragma once
#include "FreeRTOS.h"
#include "main.h"
#include <array>
#include <string_view>
struct EndCycle {};
struct TestTask { std::string_view name; void (*entry)(void*); };
inline std::array<TestTask, 8> testTasks;
inline unsigned taskCount;
inline TaskHandle_t xTaskCreateStatic(void (*entry)(void*), const char* name, unsigned, void*, UBaseType_t,
                                     StackType_t*, StaticTask_t* task) {
    assert(taskCount < testTasks.size()); testTasks[taskCount++] = {name, entry}; return task;
}
inline void runTask(std::string_view name) {
    for (unsigned i = 0; i < taskCount; ++i) if (testTasks[i].name == name) {
        try { testTasks[i].entry(nullptr); } catch (const EndCycle&) { assert(!criticalDepth); return; }
    }
    assert(false);
}
inline TickType_t xTaskGetTickCount() { return testNowMs; }
inline TickType_t xTaskGetTickCountFromISR() { return testNowMs; }
inline void vTaskDelayUntil(TickType_t*, TickType_t) { throw EndCycle{}; }
inline unsigned ulTaskNotifyTake(int, TickType_t) { throw EndCycle{}; }
inline void xTaskNotifyGive(TaskHandle_t) {}
inline unsigned uxTaskGetStackHighWaterMark(TaskHandle_t) { return 128; }
