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
 * @brief Initializes the Ground Station communications task, queues, and USART6 link.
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

#include "ActuatorDiagnostics.hpp"
#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"

#include <cstdint>
#include <optional>

namespace gsCommsTask {

/**
 * @brief Runtime diagnostics snapshot for the Ground Station USART6 link.
 */
struct Stats {
    std::uint32_t rxTelem{0U};             ///< Total valid Telemetry packets received.
    std::uint32_t rxAcks{0U};              ///< Total valid Ack packets received.
    std::uint32_t rxDropped{0U};           ///< Received packets dropped due to full queues.
    std::uint32_t rxIgnoredPkts{0U};       ///< Packets ignored due to unexpected type or length.
    std::uint32_t txCmds{0U};              ///< Commands transmitted successfully.
    std::uint32_t txFailed{0U};            ///< Commands that failed to transmit.
    std::uint32_t uartErrors{0U};          ///< HAL UART RX error interrupts observed.
    std::uint32_t stackHighWaterWords{0U}; ///< Minimum remaining comms task stack (words).
};

/**
 * @brief Enqueues a CommandPayload to be transmitted over USART6 to the CubeSat.
 * @param cmd Command payload to send.
 * @return true if queued, false if the TX queue is full or not initialized.
 */
[[nodiscard]] bool sendCommand(const cubeSatLink::CommandPayload& cmd) noexcept;

/**
 * @brief Sends a frame with an inverted CRC byte. Used for testing.
 * @return true if the comms task is initialized and the request was latched.
 */
[[nodiscard]] bool sendCorruptedFrame() noexcept;

/**
 * @brief Pops the latest decoded ActuatorDiagnostics snapshot, if available.
 * @param timeoutTicks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<cubeSatLink::ActuatorDiagnostics> receiveActuatorStatus(
    TickType_t timeoutTicks = 0U
) noexcept;

/**
 * @brief Pops the next received CommandResultPayload from the result queue.
 * @param timeoutTicks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<cubeSatLink::CommandResultPayload> receiveCommandResult(
    TickType_t timeoutTicks = 0U
) noexcept;

/**
 * @brief Pops the next received TelemetryPayload from the RX telemetry queue.
 * @param timeoutTicks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<cubeSatLink::TelemetryPayload> receiveTelemetry(
    TickType_t timeoutTicks = 0U
) noexcept;

/**
 * @brief Pops the next received Ack payload from the RX ack queue.
 * @param timeoutTicks Maximum FreeRTOS ticks to wait (0 = non-blocking).
 */
[[nodiscard]] std::optional<cubeSatLink::CommandPayload> receiveAck(
    TickType_t timeoutTicks = 0U
) noexcept;

/**
 * @brief Returns a thread-safe snapshot of link health and stack usage statistics.
 */
[[nodiscard]] Stats getStats() noexcept;

} // namespace gsCommsTask

#endif // __cplusplus

