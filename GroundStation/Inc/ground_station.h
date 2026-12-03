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

/* Forward USART2 receive completion and error callbacks from the HAL ISR. */
void GroundStation_OnConsoleRxCplt(void);
void GroundStation_OnConsoleError(void);

#ifdef __cplusplus
}
#endif
