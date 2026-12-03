/**
 * @file gs_comms_task.cpp
 * @brief FreeRTOS task managing Ground Station CubeSatLink USART1 command TX and telemetry/ack RX.
 */
#include "gs_comms_task.h"

#include "CubeSatLink.h"
#include "CubeSatLink_uart.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "queue.h"
#include "task.h"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <type_traits>

namespace {

static_assert(
    std::is_trivially_copyable_v<CubeSatLink::CommandPayload>,
    "CommandPayload must be trivially copyable for wire serialization"
);
static_assert(
    std::is_trivially_copyable_v<CubeSatLink::TelemetryPayload>,
    "TelemetryPayload must be trivially copyable for wire deserialization"
);

constexpr std::size_t kCommsStackWords     = 512U;
constexpr UBaseType_t kCommsPriority       = static_cast<UBaseType_t>(osPriorityNormal);
constexpr UBaseType_t kTxCmdQueueLength    = 16U;
constexpr UBaseType_t kRxTelemQueueLength  = 8U;
constexpr UBaseType_t kRxAckQueueLength    = 8U;
constexpr std::size_t kMaxPacketsPerCycle  = 8U;
constexpr std::size_t kMaxTxPerCycle       = 4U;
constexpr TickType_t kRxWaitTicks          = pdMS_TO_TICKS(10U);
constexpr TickType_t kTxTimeoutTicks       = pdMS_TO_TICKS(50U);
constexpr std::uint32_t kFrameTimeoutTicks = pdMS_TO_TICKS(25U);

// GsCommsTask is the sole transmitter on g_link, so no internal TX mutex is needed.
CubeSatLink::UartLink g_link{huart1, /*use_tx_mutex=*/false};

bool g_initialized = false;
TaskHandle_t g_comms_task_handle = nullptr;
QueueHandle_t g_tx_cmd_queue = nullptr;
QueueHandle_t g_rx_telem_queue = nullptr;
QueueHandle_t g_rx_ack_queue = nullptr;

StaticTask_t g_comms_task_cb{};
StackType_t g_comms_task_stack[kCommsStackWords]{};

StaticQueue_t g_tx_cmd_queue_cb{};
alignas(CubeSatLink::CommandPayload)
    std::uint8_t g_tx_cmd_queue_storage[kTxCmdQueueLength * sizeof(CubeSatLink::CommandPayload)]{};

StaticQueue_t g_rx_telem_queue_cb{};
alignas(CubeSatLink::TelemetryPayload)
    std::uint8_t g_rx_telem_queue_storage[kRxTelemQueueLength * sizeof(CubeSatLink::TelemetryPayload)]{};

StaticQueue_t g_rx_ack_queue_cb{};
alignas(CubeSatLink::CommandPayload)
    std::uint8_t g_rx_ack_queue_storage[kRxAckQueueLength * sizeof(CubeSatLink::CommandPayload)]{};

struct AtomicStats {
    std::atomic<std::uint32_t> rx_telem{0U};
    std::atomic<std::uint32_t> rx_acks{0U};
    std::atomic<std::uint32_t> rx_dropped{0U};
    std::atomic<std::uint32_t> rx_ignored_pkts{0U};
    std::atomic<std::uint32_t> tx_cmds{0U};
    std::atomic<std::uint32_t> tx_failed{0U};
};

AtomicStats g_stats{};

void HandleDecodedPacket(const CubeSatLink::DecodedPacket& pkt) {
    if (pkt.type == CubeSatLink::MsgType::Telemetry &&
        pkt.len == sizeof(CubeSatLink::TelemetryPayload)) {
        CubeSatLink::TelemetryPayload telem{};
        std::memcpy(&telem, pkt.payload.data(), sizeof(telem));
        if (xQueueSend(g_rx_telem_queue, &telem, 0U) == pdTRUE) {
            g_stats.rx_telem.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_stats.rx_dropped.fetch_add(1U, std::memory_order_relaxed);
        }
        return;
    }

    if (pkt.type == CubeSatLink::MsgType::Ack &&
        pkt.len == sizeof(CubeSatLink::CommandPayload)) {
        CubeSatLink::CommandPayload ack{};
        std::memcpy(&ack, pkt.payload.data(), sizeof(ack));
        if (xQueueSend(g_rx_ack_queue, &ack, 0U) == pdTRUE) {
            g_stats.rx_acks.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_stats.rx_dropped.fetch_add(1U, std::memory_order_relaxed);
        }
        return;
    }

    g_stats.rx_ignored_pkts.fetch_add(1U, std::memory_order_relaxed);
}

void WaitAndDrainIncoming(TickType_t wait_ticks) {
    auto pkt = g_link.wait_rx(wait_ticks, kFrameTimeoutTicks);
    if (!pkt.has_value()) {
        return;
    }

    HandleDecodedPacket(*pkt);

    for (std::size_t i = 1U; i < kMaxPacketsPerCycle; ++i) {
        const auto now_ticks = static_cast<std::uint32_t>(xTaskGetTickCount());
        pkt = g_link.poll_rx(now_ticks, kFrameTimeoutTicks);
        if (!pkt.has_value()) {
            break;
        }
        HandleDecodedPacket(*pkt);
    }
}

void DrainOutgoingCommands() {
    CubeSatLink::CommandPayload cmd{};
    for (std::size_t i = 0U; i < kMaxTxPerCycle; ++i) {
        if (xQueueReceive(g_tx_cmd_queue, &cmd, 0U) != pdTRUE) {
            break;
        }

        if (g_link.send_struct(CubeSatLink::MsgType::Command, cmd, kTxTimeoutTicks)) {
            g_stats.tx_cmds.fetch_add(1U, std::memory_order_relaxed);
        } else {
            g_stats.tx_failed.fetch_add(1U, std::memory_order_relaxed);
        }
    }
}

void RunGsCommsTask(void*) {
    if (!g_link.start_rx()) {
        Error_Handler();
    }

    for (;;) {
        const TickType_t wait_ticks =
            (uxQueueMessagesWaiting(g_tx_cmd_queue) > 0U) ? 0U : kRxWaitTicks;

        WaitAndDrainIncoming(wait_ticks);
        DrainOutgoingCommands();
    }
}

} // namespace

namespace GsCommsTask {

bool send_command(const CubeSatLink::CommandPayload& cmd) noexcept {
    if (g_tx_cmd_queue == nullptr) {
        return false;
    }
    return xQueueSend(g_tx_cmd_queue, &cmd, 0U) == pdTRUE;
}

std::optional<CubeSatLink::TelemetryPayload> receive_telemetry(TickType_t timeout_ticks) noexcept {
    if (g_rx_telem_queue == nullptr) {
        return std::nullopt;
    }

    CubeSatLink::TelemetryPayload telem{};
    if (xQueueReceive(g_rx_telem_queue, &telem, timeout_ticks) == pdTRUE) {
        return telem;
    }
    return std::nullopt;
}

std::optional<CubeSatLink::CommandPayload> receive_ack(TickType_t timeout_ticks) noexcept {
    if (g_rx_ack_queue == nullptr) {
        return std::nullopt;
    }

    CubeSatLink::CommandPayload ack{};
    if (xQueueReceive(g_rx_ack_queue, &ack, timeout_ticks) == pdTRUE) {
        return ack;
    }
    return std::nullopt;
}

Stats get_stats() noexcept {
    Stats out{};
    out.rx_telem        = g_stats.rx_telem.load(std::memory_order_relaxed);
    out.rx_acks         = g_stats.rx_acks.load(std::memory_order_relaxed);
    out.rx_dropped      = g_stats.rx_dropped.load(std::memory_order_relaxed);
    out.rx_ignored_pkts = g_stats.rx_ignored_pkts.load(std::memory_order_relaxed);
    out.tx_cmds         = g_stats.tx_cmds.load(std::memory_order_relaxed);
    out.tx_failed       = g_stats.tx_failed.load(std::memory_order_relaxed);
    out.uart_errors     = g_link.rx_error_count();
    if (g_comms_task_handle != nullptr) {
        out.stack_high_water_words =
            static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(g_comms_task_handle));
    }
    return out;
}

} // namespace GsCommsTask

extern "C" void GsCommsTask_Init(void) {
    if (g_initialized) {
        return;
    }

    g_tx_cmd_queue = xQueueCreateStatic(
        kTxCmdQueueLength,
        sizeof(CubeSatLink::CommandPayload),
        g_tx_cmd_queue_storage,
        &g_tx_cmd_queue_cb
    );

    g_rx_telem_queue = xQueueCreateStatic(
        kRxTelemQueueLength,
        sizeof(CubeSatLink::TelemetryPayload),
        g_rx_telem_queue_storage,
        &g_rx_telem_queue_cb
    );

    g_rx_ack_queue = xQueueCreateStatic(
        kRxAckQueueLength,
        sizeof(CubeSatLink::CommandPayload),
        g_rx_ack_queue_storage,
        &g_rx_ack_queue_cb
    );

    if (g_tx_cmd_queue == nullptr || g_rx_telem_queue == nullptr || g_rx_ack_queue == nullptr) {
        Error_Handler();
    }

    if (!g_link.init()) {
        Error_Handler();
    }

    g_comms_task_handle = xTaskCreateStatic(
        RunGsCommsTask,
        "gs_comms",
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

extern "C" void GsCommsTask_OnUartRxCplt(UART_HandleTypeDef* huart) {
    g_link.on_rx_isr(huart);
}

extern "C" void GsCommsTask_OnUartError(UART_HandleTypeDef* huart) {
    g_link.on_error_isr(huart);
}
