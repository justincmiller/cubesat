#pragma once
#include <cassert>
#include <cstdint>
using TickType_t = std::uint32_t;
using UBaseType_t = unsigned;
using StackType_t = std::uint32_t;
struct StaticTask_t {};
using TaskHandle_t = StaticTask_t*;
inline unsigned criticalDepth;
#define taskENTER_CRITICAL() (++criticalDepth)
#define taskEXIT_CRITICAL() do { assert(criticalDepth); --criticalDepth; } while (0)
#define pdMS_TO_TICKS(ms) (ms)
constexpr int pdTRUE = 1, pdPASS = 1;
constexpr TickType_t portMAX_DELAY = UINT32_MAX;
