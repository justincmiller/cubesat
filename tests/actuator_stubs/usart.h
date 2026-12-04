#pragma once
#include <cstdint>

struct UART_HandleTypeDef {};
inline UART_HandleTypeDef huart1;
inline UART_HandleTypeDef huart6;
inline int HAL_UART_Transmit(UART_HandleTypeDef*, const std::uint8_t*, std::uint16_t, std::uint32_t) { return 0; }
