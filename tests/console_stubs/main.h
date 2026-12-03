
#pragma once
#include <cassert>
#include <cstdint>
#include <cstdlib>
#include <string>
inline constexpr int HAL_OK = 0;
inline constexpr int HAL_BUSY = 2;
inline constexpr auto HAL_UART_STATE_READY = 0x20U;
inline constexpr auto HAL_UART_STATE_BUSY_RX = 0x22U;
inline constexpr auto HAL_UART_ERROR_NONE = 0U;
inline constexpr auto HAL_UART_ERROR_ORE = 8U;
struct UART_HandleTypeDef {
    std::uint32_t RxState = HAL_UART_STATE_READY;
    std::uint32_t ErrorCode = HAL_UART_ERROR_NONE;
    std::uint8_t* rxTarget = nullptr;
};
inline std::string consoleTx;
inline void (*duringConsoleTx)() = nullptr;
inline unsigned rxArms = 0;
inline int HAL_UART_Receive_IT(UART_HandleTypeDef* uart, std::uint8_t* bytes, std::uint16_t count) {
    assert(count == 1U);
    if (uart->RxState != HAL_UART_STATE_READY) return HAL_BUSY;
    ++rxArms;
    uart->RxState = HAL_UART_STATE_BUSY_RX;
    uart->ErrorCode = HAL_UART_ERROR_NONE;
    uart->rxTarget = bytes;
    return HAL_OK;
}
inline int HAL_UART_Transmit(UART_HandleTypeDef*, const std::uint8_t* data, std::uint16_t count,
                             std::uint32_t) {
    if (duringConsoleTx) {
        const auto hook = duringConsoleTx;
        duringConsoleTx = nullptr;
        hook();
    }
    consoleTx.append(reinterpret_cast<const char*>(data), count);
    return HAL_OK;
}
inline std::uint32_t HAL_UART_GetError(const UART_HandleTypeDef* uart) { return uart->ErrorCode; }
#define __HAL_UART_CLEAR_OREFLAG(uart) (void)(uart)
#define LD2_GPIO_Port 0
#define LD2_Pin 0
inline void HAL_GPIO_TogglePin(int, int) {}
[[noreturn]] inline void Error_Handler() { std::abort(); }
