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
#include "ActuatorDiagnostics.hpp"
#include "FreeRTOS.h"

#include <cstdint>
#include <optional>

namespace commsTask {

struct ReceivedCommand {
    cubeSatLink::CommandPayload payload;
    std::uint32_t decodedAtMs;
};

/**
 * @brief Runtime diagnostics snapshot for the communications task and UART link.
 */
struct Stats {
    std::uint32_t rxCmds{0U};                ///< Total valid Command packets received.
    std::uint32_t rxDroppedCmds{0U};        ///< Commands dropped because the RX queue was full.
    std::uint32_t rxIgnoredPkts{0U};        ///< Packets ignored due to unexpected type or length.
    std::uint32_t txOk{0U};                  ///< Packets transmitted successfully.
    std::uint32_t txFailed{0U};              ///< Packets that failed to transmit.
    // UART diagnostics only: these do not observe ESP32 RF activity or current.
    std::uint32_t uartTxAttempts{0U};
    std::uint32_t uartTxRequestedBytes{0U};
    std::uint32_t uartTxTotalMs{0U};
    std::uint32_t uartTxMaxMs{0U};
    bool uartTxBusy{false};
    std::uint32_t uartErrors{0U};            ///< HAL UART RX error interrupts observed.
    std::uint32_t stackHighWaterWords{0U}; ///< Minimum remaining comms task stack (words).
};

/**
 * @brief Pops the next incoming command from the RX command queue.
 * @param timeoutTicks Maximum FreeRTOS ticks to wait if the queue is empty (0 = non-blocking).
 * @return The next CommandPayload, or std::nullopt if none was available before timeout.
 */
[[nodiscard]] std::optional<ReceivedCommand> receiveCommand(
    TickType_t timeoutTicks = 0U
) noexcept;

/**
 * @brief Publishes the latest telemetry snapshot for periodic downlink transmission.
 * @param telem Telemetry struct to store in the 1-slot overwrite mailbox.
 * @return true if published, false if CommsTask_Init() has not been called.
 */
[[nodiscard]] bool publishTelemetry(const cubeSatLink::TelemetryPayload& telem) noexcept;
// Bounded nonblocking reply queue. False means no reply queued; never means applied.
[[nodiscard]] bool publishActuatorStatus(const cubeSatLink::ActuatorStatusPayload& status) noexcept;
[[nodiscard]] bool publishCommandResult(std::uint8_t commandId, bool accepted) noexcept;

/**
 * @brief Returns a thread-safe snapshot of link health and stack usage statistics.
 */
[[nodiscard]] Stats getStats() noexcept;

} // namespace commsTask

#endif
