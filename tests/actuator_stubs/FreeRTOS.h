#pragma once
#include <cassert>
#include <cstdint>
using TickType_t = std::uint32_t;
using UBaseType_t = unsigned;
using BaseType_t = int;
using StackType_t = std::uint32_t;
struct StaticTask_t {};
using TaskHandle_t = StaticTask_t*;
inline unsigned criticalDepth;
#define taskENTER_CRITICAL() (++criticalDepth)
#define taskEXIT_CRITICAL() do { assert(criticalDepth); --criticalDepth; } while (0)
#define pdMS_TO_TICKS(ms) (ms)
constexpr int pdTRUE = 1, pdFALSE = 0, pdPASS = 1;
constexpr TickType_t portMAX_DELAY = UINT32_MAX;
constexpr TickType_t portTICK_PERIOD_MS = 1;

inline constexpr unsigned configTICK_RATE_HZ = 1000;
#define portYIELD_FROM_ISR(taskWoken) ((void)(taskWoken))
