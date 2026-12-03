/**
 * @file gs_comms_task.h
 * @brief FreeRTOS UART communications task interface for the Ground Station Nucleo.
 */
#pragma once

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the Ground Station communications task, queues, and USART1 link.
 * @note Call once after osKernelInitialize() and before osKernelStart().
 */
void GsCommsTask_Init(void);

/**
 * @brief Forwards HAL UART RX complete interrupts to the Ground Station link driver.
 * @param huart UART handle passed from HAL_UART_RxCpltCallback().
 */
void GsCommsTask_OnUartRxCplt(UART_HandleTypeDef* huart);

/**
 * @brief Forwards HAL UART error interrupts so RX is cleared and re-armed.
 * @param huart UART handle passed from HAL_UART_ErrorCallback().
 */
void GsCommsTask_OnUartError(UART_HandleTypeDef* huart);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"

#include <cstdint>
#include <optional>

namespace GsCommsTask {

/**
 * @brief Runtime diagnostics snapshot for the Ground Station USART1 link.
 */
struct Stats {
    std::uint32_t rx_telem{0U};               ///< Total valid Telemetry packets received.
    std::uint32_t rx_acks{0U};                ///< Total valid Ack packets received.
    std::uint32_t rx_dropped{0U};             ///< Received packets dropped due to full queues.
    std::uint32_t rx_ignored_pkts{0U};        ///< Packets ignored due to unexpected type or length.
    std::uint32_t tx_cmds{0U};                ///< Commands transmitted successfully.
    std::uint32_t tx_failed{0U};              ///< Commands that failed to transmit.
    std::uint32_t uart_errors{0U};            ///< HAL UART RX error interrupts observed.
    std::uint32_t stack_high_water_words{0U}; ///< Minimum remaining comms task stack (words).
};

/**
 * @brief Enqueues a CommandPayload to be transmitted over USART1 to the CubeSat.
 * @param cmd Command payload to send.
 * @return true if queued, false if the TX queue is full or not initialized.
 */
[[nodiscard]] bool send_command(const CubeSatLink::CommandPayload& cmd) noexcept;

/**
 * @brief Pops the next received TelemetryPayload from the RX telemetry queue.
 * @param timeout_ticks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<CubeSatLink::TelemetryPayload> receive_telemetry(
    TickType_t timeout_ticks = 0U
) noexcept;

/**
 * @brief Pops the next received Ack payload from the RX ack queue.
 * @param timeout_ticks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<CubeSatLink::CommandPayload> receive_ack(
    TickType_t timeout_ticks = 0U
) noexcept;

/**
 * @brief Returns a thread-safe snapshot of link health and stack usage statistics.
 */
[[nodiscard]] Stats get_stats() noexcept;

} // namespace GsCommsTask

#endif
