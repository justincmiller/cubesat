#pragma once
#include <cstdint>
#include <cstdlib>
inline std::uint32_t testNowMs;
inline std::uint32_t HAL_GetTick() { return testNowMs; }
[[noreturn]] inline void Error_Handler() { std::abort(); }
struct UART_HandleTypeDef {};
inline UART_HandleTypeDef huart1;
