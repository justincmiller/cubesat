/**
 * @file gs_comms_task.cpp
 * @brief FreeRTOS task managing Ground Station cubeSatLink USART1 command TX and telemetry/ack RX.
 */
#include "gs_comms_task.h"

#include "CubeSatLink.h"
#include "Telemetry.hpp"
#include "CubeSatLink_uart.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace {

static_assert(
    std::is_trivially_copyable_v<cubeSatLink::CommandPayload>,
    "CommandPayload must be trivially copyable for wire serialization"
);
static_assert(
    std::is_trivially_copyable_v<cubeSatLink::TelemetryPayload>,
    "TelemetryPayload must be trivially copyable for queue storage"
);

constexpr std::size_t commsStackWords     = 512U;
constexpr UBaseType_t commsPriority       = static_cast<UBaseType_t>(osPriorityNormal);
constexpr UBaseType_t txCmdQueueLength    = 16U;
constexpr UBaseType_t rxTelemQueueLength  = 8U;
constexpr UBaseType_t rxAckQueueLength    = 8U;
constexpr std::size_t maxPacketsPerCycle  = 8U;
constexpr std::size_t maxTxPerCycle       = 4U;
constexpr TickType_t rxWaitTicks          = pdMS_TO_TICKS(10U);
constexpr TickType_t txTimeoutTicks       = pdMS_TO_TICKS(50U);
constexpr std::uint32_t frameTimeoutTicks = pdMS_TO_TICKS(25U);

// gsCommsTask is the sole transmitter on gLink (USART6), so no internal TX mutex is needed.
cubeSatLink::UartLink gLink{huart6, /*useTxMutex=*/false};

bool gInitialized = false;
TaskHandle_t gCommsTaskHandle = nullptr;
QueueHandle_t gTxCmdQueue = nullptr;
QueueHandle_t gRxTelemQueue = nullptr;
QueueHandle_t gRxAckQueue = nullptr;

StaticTask_t gCommsTaskCb{};
StackType_t gCommsTaskStack[commsStackWords]{};

StaticQueue_t gTxCmdQueueCb{};
alignas(cubeSatLink::CommandPayload)
    std::uint8_t gTxCmdQueueStorage[txCmdQueueLength * sizeof(cubeSatLink::CommandPayload)]{};

StaticQueue_t gRxTelemQueueCb{};
alignas(cubeSatLink::TelemetryPayload)
    std::uint8_t gRxTelemQueueStorage[rxTelemQueueLength * sizeof(cubeSatLink::TelemetryPayload)]{};

StaticQueue_t gRxAckQueueCb{};
alignas(cubeSatLink::CommandPayload)
    std::uint8_t gRxAckQueueStorage[rxAckQueueLength * sizeof(cubeSatLink::CommandPayload)]{};

struct AtomicStats {
    std::atomic<std::uint32_t> rxTelem{0U};
    std::atomic<std::uint32_t> rxAcks{0U};
    std::atomic<std::uint32_t> rxDropped{0U};
    std::atomic<std::uint32_t> rxIgnoredPkts{0U};
    std::atomic<std::uint32_t> txCmds{0U};
    std::atomic<std::uint32_t> txFailed{0U};
};

AtomicStats gStats{};
std::atomic<bool> gSendBadCrc{false};

StaticQueue_t statusQueueControl{}, resultQueueControl{};
std::uint8_t statusQueueStorage[sizeof(cubeSatLink::ActuatorDiagnostics)]{};
std::uint8_t resultQueueStorage[8 * sizeof(cubeSatLink::CommandResultPayload)]{};
QueueHandle_t statusQueue{}, resultQueue{};

void handleDecodedPacket(const cubeSatLink::DecodedPacket& pkt) {
    if (pkt.type == cubeSatLink::MsgType::ActuatorStatus) {
        const auto decoded = cubeSatLink::decodeActuatorStatus(std::span<const std::byte>(pkt.payload.data(), pkt.len));
        if (decoded) { (void)xQueueOverwrite(statusQueue, &*decoded); return; }
    }
    if (pkt.type == cubeSatLink::MsgType::CommandResult && pkt.len == 2 &&
        std::to_integer<unsigned>(pkt.payload[1]) <= static_cast<unsigned>(cubeSatLink::Result::Rejected)) {
        cubeSatLink::CommandResultPayload result{std::to_integer<std::uint8_t>(pkt.payload[0]), std::to_integer<std::uint8_t>(pkt.payload[1])};
        if (xQueueSend(resultQueue, &result, 0) != pdTRUE) gStats.rxDropped.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    if (pkt.type == cubeSatLink::MsgType::Telemetry) {
        const auto telemetry = cubeSatLink::decodeTelemetry({pkt.payload.data(), pkt.len});
        if (telemetry) {
            if (xQueueSend(gRxTelemQueue, &*telemetry, 0U) == pdTRUE) {
                gStats.rxTelem.fetch_add(1U, std::memory_order_relaxed);
            } else {
                gStats.rxDropped.fetch_add(1U, std::memory_order_relaxed);
            }
            return;
        }
    }

    if (pkt.type == cubeSatLink::MsgType::Ack &&
        pkt.len == sizeof(cubeSatLink::CommandPayload)) {
        cubeSatLink::CommandPayload ack{};
        std::memcpy(&ack, pkt.payload.data(), sizeof(ack));
        if (xQueueSend(gRxAckQueue, &ack, 0U) == pdTRUE) {
            gStats.rxAcks.fetch_add(1U, std::memory_order_relaxed);
        } else {
            gStats.rxDropped.fetch_add(1U, std::memory_order_relaxed);
        }
        return;
    }

    gStats.rxIgnoredPkts.fetch_add(1U, std::memory_order_relaxed);
}

void waitAndDrainIncoming(TickType_t waitTicks) {
    auto pkt = gLink.waitRx(waitTicks, frameTimeoutTicks);
    if (!pkt.has_value()) {
        return;
    }

    handleDecodedPacket(*pkt);

    for (std::size_t i = 1U; i < maxPacketsPerCycle; ++i) {
        pkt = gLink.pollRx(frameTimeoutTicks);
        if (!pkt.has_value()) {
            break;
        }
        handleDecodedPacket(*pkt);
    }
}

void drainOutgoingCommands() {
    cubeSatLink::CommandPayload cmd{};
    for (std::size_t i = 0U; i < maxTxPerCycle; ++i) {
        if (xQueueReceive(gTxCmdQueue, &cmd, 0U) != pdTRUE) {
            break;
        }

        if (gLink.sendStruct(cubeSatLink::MsgType::Command, cmd, txTimeoutTicks)) {
            gStats.txCmds.fetch_add(1U, std::memory_order_relaxed);
        } else {
            gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
        }
    }
    if (gSendBadCrc.exchange(false, std::memory_order_acq_rel)) {
        std::array<std::byte, cubeSatLink::maxFrameLen> frame{};
        const cubeSatLink::CommandPayload pingCmd{
            static_cast<std::uint8_t>(cubeSatLink::CmdId::Ping), 1U, 0};
        const std::size_t len =
            cubeSatLink::encodeStruct(cubeSatLink::MsgType::Command, pingCmd, frame);
        if (len > 0U) {
            frame[len - 1U] ^= std::byte{0xFFU};
            (void)HAL_UART_Transmit(&huart6, reinterpret_cast<const std::uint8_t*>(frame.data()),
                                    static_cast<std::uint16_t>(len), txTimeoutTicks);
        }
    }
}

void runGsCommsTask(void*) {
    if (!gLink.startRx()) {
        Error_Handler();
    }

    for (;;) {
        const TickType_t waitTicks =
            (uxQueueMessagesWaiting(gTxCmdQueue) > 0U) ? 0U : rxWaitTicks;

        waitAndDrainIncoming(waitTicks);
        drainOutgoingCommands();
    }
}

} // namespace

namespace gsCommsTask {

std::optional<cubeSatLink::ActuatorDiagnostics> receiveActuatorStatus(TickType_t timeout) noexcept {
    cubeSatLink::ActuatorDiagnostics status{};
    if (statusQueue && xQueueReceive(statusQueue, &status, timeout) == pdTRUE) return status;
    return std::nullopt;
}
std::optional<cubeSatLink::CommandResultPayload> receiveCommandResult(TickType_t timeout) noexcept {
    cubeSatLink::CommandResultPayload result{};
    if (resultQueue && xQueueReceive(resultQueue, &result, timeout) == pdTRUE) return result;
    return std::nullopt;
}

bool sendCommand(const cubeSatLink::CommandPayload& cmd) noexcept {
    if (gTxCmdQueue == nullptr) {
        return false;
    }
    return xQueueSend(gTxCmdQueue, &cmd, 0U) == pdTRUE;
}

bool sendCorruptedFrame() noexcept {
    if (!gInitialized) {
        return false;
    }
    gSendBadCrc.store(true, std::memory_order_release);
    return true;
}

std::optional<cubeSatLink::TelemetryPayload> receiveTelemetry(TickType_t timeoutTicks) noexcept {
    if (gRxTelemQueue == nullptr) {
        return std::nullopt;
    }

    cubeSatLink::TelemetryPayload telem{};
    if (xQueueReceive(gRxTelemQueue, &telem, timeoutTicks) == pdTRUE) {
        return telem;
    }
    return std::nullopt;
}

std::optional<cubeSatLink::CommandPayload> receiveAck(TickType_t timeoutTicks) noexcept {
    if (gRxAckQueue == nullptr) {
        return std::nullopt;
    }

    cubeSatLink::CommandPayload ack{};
    if (xQueueReceive(gRxAckQueue, &ack, timeoutTicks) == pdTRUE) {
        return ack;
    }
    return std::nullopt;
}

Stats getStats() noexcept {
    Stats out{};
    out.rxTelem        = gStats.rxTelem.load(std::memory_order_relaxed);
    out.rxAcks         = gStats.rxAcks.load(std::memory_order_relaxed);
    out.rxDropped      = gStats.rxDropped.load(std::memory_order_relaxed);
    out.rxIgnoredPkts = gStats.rxIgnoredPkts.load(std::memory_order_relaxed);
    out.txCmds         = gStats.txCmds.load(std::memory_order_relaxed);
    out.txFailed       = gStats.txFailed.load(std::memory_order_relaxed);
    out.uartErrors     = gLink.rxErrorCount();
    if (gCommsTaskHandle != nullptr) {
        out.stackHighWaterWords =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(gCommsTaskHandle));
    }
    return out;
}

} // namespace gsCommsTask

extern "C" void GsCommsTask_Init(void) {
    if (gInitialized) {
        return;
    }

    statusQueue = xQueueCreateStatic(1, sizeof(cubeSatLink::ActuatorDiagnostics), statusQueueStorage, &statusQueueControl);
    resultQueue = xQueueCreateStatic(8, sizeof(cubeSatLink::CommandResultPayload), resultQueueStorage, &resultQueueControl);

    gTxCmdQueue = xQueueCreateStatic(
        txCmdQueueLength,
        sizeof(cubeSatLink::CommandPayload),
        gTxCmdQueueStorage,
        &gTxCmdQueueCb
    );

    gRxTelemQueue = xQueueCreateStatic(
        rxTelemQueueLength,
        sizeof(cubeSatLink::TelemetryPayload),
        gRxTelemQueueStorage,
        &gRxTelemQueueCb
    );

    gRxAckQueue = xQueueCreateStatic(
        rxAckQueueLength,
        sizeof(cubeSatLink::CommandPayload),
        gRxAckQueueStorage,
        &gRxAckQueueCb
    );

    if (gTxCmdQueue == nullptr || gRxTelemQueue == nullptr || gRxAckQueue == nullptr || !statusQueue || !resultQueue) {
        Error_Handler();
    }

    if (!gLink.init()) {
        Error_Handler();
    }

    gCommsTaskHandle = xTaskCreateStatic(
        runGsCommsTask,
        "gs_comms",
        commsStackWords,
        nullptr,
        commsPriority,
        gCommsTaskStack,
        &gCommsTaskCb
    );

    if (gCommsTaskHandle == nullptr) {
        Error_Handler();
    }

    gInitialized = true;
}

extern "C" void GsCommsTask_OnUartRxCplt(UART_HandleTypeDef* huart) {
    gLink.onRxIsr(huart);
}

extern "C" void GsCommsTask_OnUartError(UART_HandleTypeDef* huart) {
    gLink.onErrorIsr(huart);
}
