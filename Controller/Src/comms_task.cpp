/**
 * @file comms_task.cpp
 * @brief FreeRTOS task managing cubeSatLink UART command reception and periodic telemetry TX.
 */
#include "comms_task.h"

#include "CubeSatLink.h"
#include "CubeSatLink_uart.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace {

/* ensure payloads can be safely copied */
static_assert(
    std::is_trivially_copyable_v<cubeSatLink::CommandPayload>,
    "CommandPayload must be trivially copyable for wire deserialization"
);
static_assert(
    std::is_trivially_copyable_v<cubeSatLink::TelemetryPayload>,
    "TelemetryPayload must be trivially copyable for mailbox storage"
);
static_assert(std::is_trivially_copyable_v<commsTask::ReceivedCommand>);

/* Communication Parameters */
constexpr std::size_t commsStackWords     = 512U; // Number of words for the Communications Stack
constexpr UBaseType_t commsPriority       = static_cast<UBaseType_t>(osPriorityNormal); // Priority of the Communications Task
constexpr UBaseType_t cmdQueueLength      = 16U; // Length of the Command Queue
constexpr std::size_t maxPacketsPerCycle  = 8U; // Maximum number of packets to process per cycle
constexpr TickType_t activeTelemetryPeriodTicks = pdMS_TO_TICKS(200U);
constexpr TickType_t standbyTelemetryPeriodTicks = pdMS_TO_TICKS(1000U);
constexpr TickType_t txTimeoutTicks       = pdMS_TO_TICKS(50U); // Timeout for Transmit operations
constexpr std::uint32_t frameTimeoutTicks = pdMS_TO_TICKS(25U); // Timeout for Frame operations


// commsTask is the sole transmitter on gLink, so no internal TX mutex is needed.
cubeSatLink::UartLink gLink{huart1, /*useTxMutex=*/false};

bool gInitialized = false;
TaskHandle_t gCommsTaskHandle = nullptr;
QueueHandle_t gCmdQueue = nullptr;
QueueHandle_t gTelemMailbox = nullptr;

StaticTask_t gCommsTaskCb{};
StackType_t gCommsTaskStack[commsStackWords]{};

StaticQueue_t gCmdQueueCb{};
alignas(commsTask::ReceivedCommand)
    std::uint8_t gCmdQueueStorage[cmdQueueLength * sizeof(commsTask::ReceivedCommand)]{};

StaticQueue_t gTelemMailboxCb{};
alignas(cubeSatLink::TelemetryPayload)
    std::uint8_t gTelemMailboxStorage[sizeof(cubeSatLink::TelemetryPayload)]{};

struct Reply {
    cubeSatLink::MsgType type{};
    std::array<std::uint8_t, cubeSatLink::actuatorStatusLength> bytes{};
};
constexpr unsigned replyQueueLength = 8;
StaticQueue_t replyQueueControl{};
std::uint8_t replyQueueStorage[replyQueueLength * sizeof(Reply)]{};
QueueHandle_t replyQueue{};

/**
 * @brief Atomic backing counters exposed via commsTask::getStats().
 */
struct AtomicStats {
    std::atomic<std::uint32_t> rxCmds{0U};
    std::atomic<std::uint32_t> rxDroppedCmds{0U};
    std::atomic<std::uint32_t> rxIgnoredPkts{0U};
    std::atomic<std::uint32_t> txOk{0U};
    std::atomic<std::uint32_t> txFailed{0U};
    std::atomic<std::uint32_t> uartTxAttempts{0U};
    std::atomic<std::uint32_t> uartTxRequestedBytes{0U};
    std::atomic<std::uint32_t> uartTxTotalMs{0U};
    std::atomic<std::uint32_t> uartTxMaxMs{0U};
    std::atomic<bool> uartTxBusy{false};
};

AtomicStats gStats{};

// Sole-writer diagnostics cover telemetry and acknowledgements, including failed sends.
// Keep RX/wake communication available irrespective of the actuator power budget.
template<typename Payload>
bool sendTracked(cubeSatLink::MsgType type, const Payload& payload) {
    gStats.uartTxAttempts.fetch_add(1U, std::memory_order_relaxed);
    gStats.uartTxRequestedBytes.fetch_add(sizeof(Payload) + cubeSatLink::headerLen + cubeSatLink::crcLen,
                                             std::memory_order_relaxed);
    gStats.uartTxBusy.store(true, std::memory_order_relaxed);
    const std::uint32_t started = HAL_GetTick();
    const bool sent = gLink.sendStruct(type, payload, txTimeoutTicks);
    const std::uint32_t elapsed = HAL_GetTick() - started;
    gStats.uartTxTotalMs.fetch_add(elapsed, std::memory_order_relaxed);
    if (elapsed > gStats.uartTxMaxMs.load(std::memory_order_relaxed))
        gStats.uartTxMaxMs.store(elapsed, std::memory_order_relaxed);
    gStats.uartTxBusy.store(false, std::memory_order_relaxed);
    return sent;
}

/**
 * @brief Validates and dispatches a single decoded packet.
 *
 * Transport-level Ping commands are answered directly with an Ack; all other
 * valid commands are queued for application tasks.
 *
 * @param pkt Decoded frame from cubeSatLink::UartLink.
 */
void handleDecodedPacket(const cubeSatLink::DecodedPacket& pkt) {
    if (pkt.type != cubeSatLink::MsgType::Command ||
        pkt.len != sizeof(cubeSatLink::CommandPayload)) {
        gStats.rxIgnoredPkts.fetch_add(1U, std::memory_order_relaxed);
        return;
    }

    cubeSatLink::CommandPayload cmd{};
    std::memcpy(&cmd, pkt.payload.data(), sizeof(cmd));

    // Answer transport-level Ping directly with an Ack echoing the command payload.
    if (cmd.cmdId == static_cast<std::uint8_t>(cubeSatLink::CmdId::Ping)) {
        if (sendTracked(cubeSatLink::MsgType::Ack, cmd)) {
            gStats.txOk.fetch_add(1U, std::memory_order_relaxed);
        } else {
            gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
        }
        gStats.rxCmds.fetch_add(1U, std::memory_order_relaxed);
        return;
    }

    // Non-blocking send so a slow consumer never stalls RX/TX comms.
    const commsTask::ReceivedCommand received{cmd, HAL_GetTick()};
    if (xQueueSend(gCmdQueue, &received, 0U) == pdTRUE) {
        gStats.rxCmds.fetch_add(1U, std::memory_order_relaxed);
    } else {
        gStats.rxDroppedCmds.fetch_add(1U, std::memory_order_relaxed);
    }
}

/**
 * @brief Blocks for incoming RX bytes up to waitTicks, then drains queued packets.
 * @param waitTicks Maximum ticks to sleep waiting for the first complete packet.
 */
void waitAndDrainIncoming(TickType_t waitTicks) {
    if (gCmdQueue == nullptr) {
        return;
    }

    auto pkt = gLink.waitRx(waitTicks, frameTimeoutTicks);
    if (!pkt.has_value()) {
        return;
    }

    handleDecodedPacket(*pkt);

    // Drain additional already-buffered packets, bounded so RX floods cannot starve TX.
    for (std::size_t i = 1U; i < maxPacketsPerCycle; ++i) {
        const auto nowTicks = static_cast<std::uint32_t>(xTaskGetTickCount());
        pkt = gLink.pollRx(nowTicks, frameTimeoutTicks);
        if (!pkt.has_value()) {
            break;
        }
        handleDecodedPacket(*pkt);
    }
}

void serviceReplies() {
    Reply reply{};
    for (unsigned i = 0; i < 4 && xQueueReceive(replyQueue, &reply, 0) == pdTRUE; ++i) {
        bool sent = false;
        if (reply.type == cubeSatLink::MsgType::ActuatorStatus) {
            cubeSatLink::ActuatorStatusPayload payload{};
            std::copy_n(reply.bytes.begin(), payload.size(), payload.begin());
            sent = sendTracked(reply.type, payload);
        } else {
            cubeSatLink::CommandResultPayload payload{reply.bytes[0], reply.bytes[1]};
            sent = sendTracked(reply.type, payload);
        }
        if (sent) gStats.txOk.fetch_add(1U, std::memory_order_relaxed);
        else gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
    }
}

// Publish a new mode promptly and keep listening for wake commands between standby reports.
TickType_t serviceTelemetry(TickType_t& lastTxTicks, std::optional<std::uint8_t>& lastMode) {
    cubeSatLink::TelemetryPayload snapshot{};
    if (xQueuePeek(gTelemMailbox, &snapshot, 0U) != pdTRUE) {
        return activeTelemetryPeriodTicks;
    }

    const auto mode = static_cast<cubeSatLink::SatMode>(snapshot.mode);
    const bool active = mode == cubeSatLink::SatMode::Auto || mode == cubeSatLink::SatMode::Manual;
    const TickType_t period = active ? activeTelemetryPeriodTicks : standbyTelemetryPeriodTicks;
    const TickType_t now = xTaskGetTickCount();
    const TickType_t elapsed = now - lastTxTicks;
    const bool modeChanged = lastMode != snapshot.mode;
    if (modeChanged || elapsed >= period) {
        // Keep the schedule across ordinary jitter and restart it on mode changes or long stalls.
        lastTxTicks = (modeChanged || elapsed >= 2U * period) ? now : lastTxTicks + period;
        lastMode = snapshot.mode;
        if (sendTracked(cubeSatLink::MsgType::Telemetry, snapshot)) {
            gStats.txOk.fetch_add(1U, std::memory_order_relaxed);
        } else {
            gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    const TickType_t sinceTx = xTaskGetTickCount() - lastTxTicks;
    // Recheck the mailbox at least every 200 ms while the UART wait can wake on any RX byte.
    return sinceTx >= period ? 0U : std::min(period - sinceTx, activeTelemetryPeriodTicks);
}

/**
 * @brief FreeRTOS entry point for the communications task.
 */
void runCommsTask(void*) {
    // Arm UART RX only after the FreeRTOS scheduler is active.
    if (!gLink.startRx()) {
        Error_Handler();
    }

    TickType_t lastTx = xTaskGetTickCount();
    std::optional<std::uint8_t> lastMode;

    for (;;) {
        serviceReplies();
        waitAndDrainIncoming(serviceTelemetry(lastTx, lastMode));
    }
}

} // namespace

namespace commsTask {

std::optional<ReceivedCommand> receiveCommand(TickType_t timeoutTicks) noexcept {
    if (gCmdQueue == nullptr) {
        return std::nullopt;
    }

    ReceivedCommand cmd{};
    if (xQueueReceive(gCmdQueue, &cmd, timeoutTicks) == pdTRUE) {
        return cmd;
    }
    return std::nullopt;
}

bool publishTelemetry(const cubeSatLink::TelemetryPayload& telem) noexcept {
    if (gTelemMailbox == nullptr) {
        return false;
    }
    // xQueueOverwrite always succeeds on a length-1 queue and never blocks.
    return xQueueOverwrite(gTelemMailbox, &telem) == pdPASS;
}

bool publishActuatorStatus(const cubeSatLink::ActuatorStatusPayload& status) noexcept {
    if (!replyQueue) return false;
    Reply reply{cubeSatLink::MsgType::ActuatorStatus, status};
    const bool queued = xQueueSend(replyQueue, &reply, 0) == pdTRUE;
    if (!queued) gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
    return queued;
}
bool publishCommandResult(std::uint8_t commandId, bool accepted) noexcept {
    if (!replyQueue) return false;
    Reply reply{}; reply.type = cubeSatLink::MsgType::CommandResult;
    reply.bytes[0] = commandId;
    reply.bytes[1] = static_cast<std::uint8_t>(accepted ? cubeSatLink::Result::Accepted : cubeSatLink::Result::Rejected);
    const bool queued = xQueueSend(replyQueue, &reply, 0) == pdTRUE;
    if (!queued) gStats.txFailed.fetch_add(1U, std::memory_order_relaxed);
    return queued;
}

Stats getStats() noexcept {
    Stats out{};
    out.rxCmds         = gStats.rxCmds.load(std::memory_order_relaxed);
    out.rxDroppedCmds = gStats.rxDroppedCmds.load(std::memory_order_relaxed);
    out.rxIgnoredPkts = gStats.rxIgnoredPkts.load(std::memory_order_relaxed);
    out.txOk           = gStats.txOk.load(std::memory_order_relaxed);
    out.txFailed       = gStats.txFailed.load(std::memory_order_relaxed);
    out.uartTxAttempts = gStats.uartTxAttempts.load(std::memory_order_relaxed);
    out.uartTxRequestedBytes = gStats.uartTxRequestedBytes.load(std::memory_order_relaxed);
    out.uartTxTotalMs = gStats.uartTxTotalMs.load(std::memory_order_relaxed);
    out.uartTxMaxMs = gStats.uartTxMaxMs.load(std::memory_order_relaxed);
    out.uartTxBusy = gStats.uartTxBusy.load(std::memory_order_relaxed);
    out.uartErrors     = gLink.rxErrorCount();
    if (gCommsTaskHandle != nullptr) {
        out.stackHighWaterWords =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(gCommsTaskHandle));
    }
    return out;
}

} // namespace commsTask

extern "C" void CommsTask_Init(void) {
    if (gInitialized) {
        return;
    }

    gCmdQueue = xQueueCreateStatic(
        cmdQueueLength,
        sizeof(commsTask::ReceivedCommand),
        gCmdQueueStorage,
        &gCmdQueueCb
    );

    replyQueue = xQueueCreateStatic(replyQueueLength, sizeof(Reply), replyQueueStorage, &replyQueueControl);

    gTelemMailbox = xQueueCreateStatic(
        1U,
        sizeof(cubeSatLink::TelemetryPayload),
        gTelemMailboxStorage,
        &gTelemMailboxCb
    );

    if (gCmdQueue == nullptr || gTelemMailbox == nullptr || replyQueue == nullptr) {
        Error_Handler();
    }

    if (!gLink.init()) {
        Error_Handler();
    }

    gCommsTaskHandle = xTaskCreateStatic(
        runCommsTask,
        "comms",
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

extern "C" void CommsTask_OnUartRxCplt(UART_HandleTypeDef* huart) {
    gLink.onRxIsr(huart);
}

extern "C" void CommsTask_OnUartError(UART_HandleTypeDef* huart) {
    gLink.onErrorIsr(huart);
}
