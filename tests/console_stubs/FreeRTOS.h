
#pragma once
#include <cstdint>
using BaseType_t = int;
using UBaseType_t = unsigned;
using TickType_t = std::uint32_t;
inline constexpr BaseType_t pdFALSE = 0;
inline constexpr BaseType_t pdTRUE = 1;
inline constexpr TickType_t portTICK_PERIOD_MS = 1;
#define pdMS_TO_TICKS(ms) (ms)
#define portYIELD_FROM_ISR(woken) (void)(woken)
