/**
 * @file comms_task.h
 * @brief FreeRTOS UART communications task interface for CubeSat telemetry and commands.
 */
#pragma once

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Initializes the communications task, queues, and UART link.
 * @note Call once after osKernelInitialize() and before osKernelStart() (e.g., in MX_FREERTOS_Init).
 */
void CommsTask_Init(void);

/**
 * @brief Forwards HAL UART RX complete interrupts to the link driver.
 * @param huart UART handle passed from HAL_UART_RxCpltCallback().
 */
void CommsTask_OnUartRxCplt(UART_HandleTypeDef* huart);

/**
 * @brief Forwards HAL UART error interrupts so RX is cleared and re-armed.
 * @param huart UART handle passed from HAL_UART_ErrorCallback().
 */
void CommsTask_OnUartError(UART_HandleTypeDef* huart);

#ifdef __cplusplus
}
#endif

#ifdef __cplusplus

#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"

#include <cstdint>
#include <optional>

namespace CommsTask {

struct ReceivedCommand {
    CubeSatLink::CommandPayload payload;
    std::uint32_t decoded_at_ms;
};

/**
 * @brief Runtime diagnostics snapshot for the communications task and UART link.
 */
struct Stats {
    std::uint32_t rx_cmds{0U};                ///< Total valid Command packets received.
    std::uint32_t rx_dropped_cmds{0U};        ///< Commands dropped because the RX queue was full.
    std::uint32_t rx_ignored_pkts{0U};        ///< Packets ignored due to unexpected type or length.
    std::uint32_t tx_ok{0U};                  ///< Packets transmitted successfully.
    std::uint32_t tx_failed{0U};              ///< Packets that failed to transmit.
    // UART diagnostics only: these do not observe ESP32 RF activity or current.
    std::uint32_t uart_tx_attempts{0U};
    std::uint32_t uart_tx_requested_bytes{0U};
    std::uint32_t uart_tx_total_ms{0U};
    std::uint32_t uart_tx_max_ms{0U};
    bool uart_tx_busy{false};
    std::uint32_t uart_errors{0U};            ///< HAL UART RX error interrupts observed.
    std::uint32_t stack_high_water_words{0U}; ///< Minimum remaining comms task stack (words).
};

/**
 * @brief Pops the next incoming command from the RX command queue.
 * @param timeout_ticks Maximum FreeRTOS ticks to wait if the queue is empty (0 = non-blocking).
 * @return The next CommandPayload, or std::nullopt if none was available before timeout.
 */
[[nodiscard]] std::optional<ReceivedCommand> receive_command(
    TickType_t timeout_ticks = 0U
) noexcept;

/**
 * @brief Publishes the latest telemetry snapshot for periodic downlink transmission.
 * @param telem Telemetry struct to store in the 1-slot overwrite mailbox.
 * @return true if published, false if CommsTask_Init() has not been called.
 */
[[nodiscard]] bool publish_telemetry(const CubeSatLink::TelemetryPayload& telem) noexcept;

/**
 * @brief Returns a thread-safe snapshot of link health and stack usage statistics.
 */
[[nodiscard]] Stats get_stats() noexcept;

} // namespace CommsTask

#endif
