#pragma once
#include <cstdint>

enum HAL_StatusTypeDef { HAL_OK };
inline constexpr auto HAL_MAX_DELAY = UINT32_MAX;
inline constexpr unsigned HAL_UART_STATE_READY = 0;
struct UART_HandleTypeDef {
    void* Instance;
    unsigned RxState{};
};
inline int uartInstance;
inline UART_HandleTypeDef huart1{&uartInstance};
inline std::uint8_t* uartRxTarget{};
inline HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef*, std::uint8_t* target, unsigned) {
    uartRxTarget = target;
    return HAL_OK;
}
inline HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef*, std::uint8_t*, unsigned, std::uint32_t) {
    return HAL_OK;
}
inline void __HAL_UART_CLEAR_OREFLAG(UART_HandleTypeDef*) {}
