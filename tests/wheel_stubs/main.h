#pragma once
#include <cstdint>
#include <cstdlib>
inline std::uint32_t test_now_ms;
inline std::uint32_t HAL_GetTick() { return test_now_ms; }
[[noreturn]] inline void Error_Handler() { std::abort(); }
