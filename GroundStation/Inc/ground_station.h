/**
 * @file ground_station.h
 * @brief FreeRTOS Ground Station CLI task interface (runs over ST-LINK VCP UART2).
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the Ground Station CLI task.
 * @note Call once after osKernelInitialize() and before osKernelStart().
 */
void GroundStation_Init(void);

/**
 * @brief Forwards HAL USART2 RX complete interrupts to the console input queue.
 */
void GroundStation_OnConsoleRxCplt(void);

/**
 * @brief Forwards HAL USART2 error interrupts so console RX is cleared and re-armed.
 */
void GroundStation_OnConsoleError(void);

#ifdef __cplusplus
}
#endif

