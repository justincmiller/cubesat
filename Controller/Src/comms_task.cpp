/**
 * @file comms_task.cpp
 * @brief FreeRTOS task managing CubeSatLink UART command reception and periodic telemetry TX.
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
    std::is_trivially_copyable_v<CubeSatLink::CommandPayload>,
    "CommandPayload must be trivially copyable for wire deserialization"
);
static_assert(
    std::is_trivially_copyable_v<CubeSatLink::TelemetryPayload>,
    "TelemetryPayload must be trivially copyable for mailbox storage"
);
static_assert(std::is_trivially_copyable_v<CommsTask::ReceivedCommand>);

/* Communication Parameters */
constexpr std::size_t kCommsStackWords     = 512U; // Number of words for the Communications Stack
constexpr UBaseType_t kCommsPriority       = static_cast<UBaseType_t>(osPriorityNormal); // Priority of the Communications Task
constexpr UBaseType_t kCmdQueueLength      = 16U; // Length of the Command Queue
constexpr std::size_t kMaxPacketsPerCycle  = 8U; // Maximum number of packets to process per cycle
constexpr TickType_t kActiveTelemetryPeriodTicks = pdMS_TO_TICKS(200U);
constexpr TickType_t kStandbyTelemetryPeriodTicks = pdMS_TO_TICKS(1000U);
constexpr TickType_t kTxTimeoutTicks       = pdMS_TO_TICKS(50U); // Timeout for Transmit operations
constexpr std::uint32_t kFrameTimeoutTicks = pdMS_TO_TICKS(25U); // Timeout for Frame operations


// CommsTask is the sole transmitter on g_link, so no internal TX mutex is needed.
CubeSatLink::UartLink g_link{huart1, /*use_tx_mutex=*/false};

bool g_initialized = false;
TaskHandle_t g_comms_task_handle = nullptr;
QueueHandle_t g_cmd_queue = nullptr;
QueueHandle_t g_telem_mailbox = nullptr;

StaticTask_t g_comms_task_cb{};
StackType_t g_comms_task_stack[kCommsStackWords]{};

StaticQueue_t g_cmd_queue_cb{};
alignas(CommsTask::ReceivedCommand)
    std::uint8_t g_cmd_queue_storage[kCmdQueueLength * sizeof(CommsTask::ReceivedCommand)]{};

StaticQueue_t g_telem_mailbox_cb{};
alignas(CubeSatLink::TelemetryPayload)
    std::uint8_t g_telem_mailbox_storage[sizeof(CubeSatLink::TelemetryPayload)]{};

/**
 * @brief Atomic backing counters exposed via CommsTask::get_stats().
 */
struct AtomicStats {
    std::atomic<std::uint32_t> rx_cmds{0U};
    std::atomic<std::uint32_t> rx_dropped_cmds{0U};
    std::atomic<std::uint32_t> rx_ignored_pkts{0U};
    std::atomic<std::uint32_t> tx_ok{0U};
    std::atomic<std::uint32_t> tx_failed{0U};
    std::atomic<std::uint32_t> uart_tx_attempts{0U};
    std::atomic<std::uint32_t> uart_tx_requested_bytes{0U};
    std::atomic<std::uint32_t> uart_tx_total_ms{0U};
    std::atomic<std::uint32_t> uart_tx_max_ms{0U};
    std::atomic<bool> uart_tx_busy{false};
};

AtomicStats g_stats{};

// Sole-writer diagnostics cover telemetry and acknowledgements, including failed sends.
// Keep RX/wake communication available irrespective of the actuator power budget.
template<typename Payload>
bool SendTracked(CubeSatLink::MsgType type, const Payload& payload) {
    g_stats.uart_tx_attempts.fetch_add(1U, std::memory_order_relaxed);
    g_stats.uart_tx_requested_bytes.fetch_add(sizeof(Payload) + CubeSatLink::headerLen + CubeSatLink::CRCLen,
                                             std::memory_order_relaxed);
    g_stats.uart_tx_busy.store(true, std::memory_order_relaxed);
    const std::uint32_t started = HAL_GetTick();
    const bool sent = g_link.send_struct(type, payload, kTxTimeoutTicks);
    const std::uint32_t elapsed = HAL_GetTick() - started;
    g_stats.uart_tx_total_ms.fetch_add(elapsed, std::memory_order_relaxed);
    if (elapsed > g_stats.uart_tx_max_ms.load(std::memory_order_relaxed))
        g_stats.uart_tx_max_ms.store(elapsed, std::memory_order_relaxed);
    g_stats.uart_tx_busy.store(false, std::memory_order_relaxed);
    return sent;
}

/**
 * @brief Validates and dispatches a single decoded packet.
 *
 * Transport-level Ping commands are answered directly with an Ack; all other
 * valid commands are queued for application tasks.
 *
 * @param pkt Decoded frame from CubeSatLink::UartLink.
 */
void HandleDecodedPacket(const CubeSatLink::DecodedPacket& pkt) {
    if (pkt.type != CubeSatLink::MsgType::Command ||
        pkt.len != sizeof(CubeSatLink::CommandPayload)) {
        g_stats.rx_ignored_pkts.fetch_add(1U, std::memory_order_relaxed);
        return;
    }

    CubeSatLink::CommandPayload cmd{};
    std::memcpy(&cmd, pkt.payload.data(), sizeof(cmd));

    // Answer transport-level Ping directly with an Ack echoing the command payload.
    if (cmd.cmd_id == static_cast<std::uint8_t>(CubeSatLink::CmdId::Ping)) {
        if (SendTracked(CubeSatLink::MsgType::Ack, cmd)) {
            g_stats.tx_ok.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_stats.tx_failed.fetch_add(1U, std::memory_order_relaxed);
        }
        g_stats.rx_cmds.fetch_add(1U, std::memory_order_relaxed);
        return;
    }

    // Non-blocking send so a slow consumer never stalls RX/TX comms.
    const CommsTask::ReceivedCommand received{cmd, HAL_GetTick()};
    if (xQueueSend(g_cmd_queue, &received, 0U) == pdTRUE) {
        g_stats.rx_cmds.fetch_add(1U, std::memory_order_relaxed);
    } else {
        g_stats.rx_dropped_cmds.fetch_add(1U, std::memory_order_relaxed);
    }
}

/**
 * @brief Blocks for incoming RX bytes up to wait_ticks, then drains queued packets.
 * @param wait_ticks Maximum ticks to sleep waiting for the first complete packet.
 */
void WaitAndDrainIncoming(TickType_t wait_ticks) {
    if (g_cmd_queue == nullptr) {
        return;
    }

    auto pkt = g_link.wait_rx(wait_ticks, kFrameTimeoutTicks);
    if (!pkt.has_value()) {
        return;
    }

    HandleDecodedPacket(*pkt);

    // Drain additional already-buffered packets, bounded so RX floods cannot starve TX.
    for (std::size_t i = 1U; i < kMaxPacketsPerCycle; ++i) {
        const auto now_ticks = static_cast<std::uint32_t>(xTaskGetTickCount());
        pkt = g_link.poll_rx(now_ticks, kFrameTimeoutTicks);
        if (!pkt.has_value()) {
            break;
        }
        HandleDecodedPacket(*pkt);
    }
}

// Publish a new mode promptly and keep listening for wake commands between standby reports.
TickType_t ServiceTelemetry(TickType_t& last_tx_ticks, std::optional<std::uint8_t>& last_mode) {
    CubeSatLink::TelemetryPayload snapshot{};
    if (xQueuePeek(g_telem_mailbox, &snapshot, 0U) != pdTRUE) {
        return kActiveTelemetryPeriodTicks;
    }

    const auto mode = static_cast<CubeSatLink::SatMode>(snapshot.mode);
    const bool active = mode == CubeSatLink::SatMode::Auto || mode == CubeSatLink::SatMode::Manual;
    const TickType_t period = active ? kActiveTelemetryPeriodTicks : kStandbyTelemetryPeriodTicks;
    const TickType_t now = xTaskGetTickCount();
    const TickType_t elapsed = now - last_tx_ticks;
    const bool mode_changed = last_mode != snapshot.mode;
    if (mode_changed || elapsed >= period) {
        // Keep the schedule across ordinary jitter and restart it on mode changes or long stalls.
        last_tx_ticks = (mode_changed || elapsed >= 2U * period) ? now : last_tx_ticks + period;
        last_mode = snapshot.mode;
        if (SendTracked(CubeSatLink::MsgType::Telemetry, snapshot)) {
            g_stats.tx_ok.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_stats.tx_failed.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    const TickType_t since_tx = xTaskGetTickCount() - last_tx_ticks;
    // Recheck the mailbox at least every 200 ms while the UART wait can wake on any RX byte.
    return since_tx >= period ? 0U : std::min(period - since_tx, kActiveTelemetryPeriodTicks);
}

/**
 * @brief FreeRTOS entry point for the communications task.
 */
void RunCommsTask(void*) {
    // Arm UART RX only after the FreeRTOS scheduler is active.
    if (!g_link.start_rx()) {
        Error_Handler();
    }

    TickType_t last_tx = xTaskGetTickCount();
    std::optional<std::uint8_t> last_mode;

    for (;;) {
        WaitAndDrainIncoming(ServiceTelemetry(last_tx, last_mode));
    }
}

} // namespace

namespace CommsTask {

std::optional<ReceivedCommand> receive_command(TickType_t timeout_ticks) noexcept {
    if (g_cmd_queue == nullptr) {
        return std::nullopt;
    }

    ReceivedCommand cmd{};
    if (xQueueReceive(g_cmd_queue, &cmd, timeout_ticks) == pdTRUE) {
        return cmd;
    }
    return std::nullopt;
}

bool publish_telemetry(const CubeSatLink::TelemetryPayload& telem) noexcept {
    if (g_telem_mailbox == nullptr) {
        return false;
    }
    // xQueueOverwrite always succeeds on a length-1 queue and never blocks.
    return xQueueOverwrite(g_telem_mailbox, &telem) == pdPASS;
}

Stats get_stats() noexcept {
    Stats out{};
    out.rx_cmds         = g_stats.rx_cmds.load(std::memory_order_relaxed);
    out.rx_dropped_cmds = g_stats.rx_dropped_cmds.load(std::memory_order_relaxed);
    out.rx_ignored_pkts = g_stats.rx_ignored_pkts.load(std::memory_order_relaxed);
    out.tx_ok           = g_stats.tx_ok.load(std::memory_order_relaxed);
    out.tx_failed       = g_stats.tx_failed.load(std::memory_order_relaxed);
    out.uart_tx_attempts = g_stats.uart_tx_attempts.load(std::memory_order_relaxed);
    out.uart_tx_requested_bytes = g_stats.uart_tx_requested_bytes.load(std::memory_order_relaxed);
    out.uart_tx_total_ms = g_stats.uart_tx_total_ms.load(std::memory_order_relaxed);
    out.uart_tx_max_ms = g_stats.uart_tx_max_ms.load(std::memory_order_relaxed);
    out.uart_tx_busy = g_stats.uart_tx_busy.load(std::memory_order_relaxed);
    out.uart_errors     = g_link.rx_error_count();
    if (g_comms_task_handle != nullptr) {
        out.stack_high_water_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(g_comms_task_handle));
    }
    return out;
}

} // namespace CommsTask

extern "C" void CommsTask_Init(void) {
    if (g_initialized) {
        return;
    }

    g_cmd_queue = xQueueCreateStatic(
        kCmdQueueLength,
        sizeof(CommsTask::ReceivedCommand),
        g_cmd_queue_storage,
        &g_cmd_queue_cb
    );

    g_telem_mailbox = xQueueCreateStatic(
        1U,
        sizeof(CubeSatLink::TelemetryPayload),
        g_telem_mailbox_storage,
        &g_telem_mailbox_cb
    );

    if (g_cmd_queue == nullptr || g_telem_mailbox == nullptr) {
        Error_Handler();
    }

    if (!g_link.init()) {
        Error_Handler();
    }

    g_comms_task_handle = xTaskCreateStatic(
        RunCommsTask,
        "comms",
        kCommsStackWords,
        nullptr,
        kCommsPriority,
        g_comms_task_stack,
        &g_comms_task_cb
    );

    if (g_comms_task_handle == nullptr) {
        Error_Handler();
    }

    g_initialized = true;
}

extern "C" void CommsTask_OnUartRxCplt(UART_HandleTypeDef* huart) {
    g_link.on_rx_isr(huart);
}

extern "C" void CommsTask_OnUartError(UART_HandleTypeDef* huart) {
    g_link.on_error_isr(huart);
}
