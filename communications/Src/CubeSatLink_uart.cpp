#include "CubeSatLink_uart.h"
#include "task.h"

namespace CubeSatLink {

UartLink::UartLink(UART_HandleTypeDef& huart, bool use_tx_mutex) noexcept
    : huart_(huart), use_tx_mutex_(use_tx_mutex) {}

bool UartLink::init(std::size_t rx_stream_bytes, std::size_t rx_trigger_bytes) noexcept {
    if (rx_stream_bytes == 0U || rx_trigger_bytes == 0U || rx_trigger_bytes > rx_stream_bytes) {
        return false;
    }

    if (rx_stream_ == nullptr) {
        rx_stream_ = xStreamBufferCreate(rx_stream_bytes, rx_trigger_bytes);
        if (rx_stream_ == nullptr) {
            return false;
        }
    } else {
        xStreamBufferReset(rx_stream_);
    }

    if (use_tx_mutex_ && (tx_mutex_ == nullptr)) {
        tx_mutex_ = xSemaphoreCreateMutex();
        if (tx_mutex_ == nullptr) {
            return false;
        }
    }

    parser_.reset();
    return true;
}

bool UartLink::start_rx() noexcept {
    return HAL_UART_Receive_IT(
               &huart_,
               reinterpret_cast<std::uint8_t*>(&rx_byte_),
               1U
           ) == HAL_OK;
}

void UartLink::on_rx_isr(UART_HandleTypeDef* huart) noexcept {
    if ((huart == nullptr) || (huart->Instance != huart_.Instance) || (rx_stream_ == nullptr)) {
        return;
    }

    BaseType_t higher_priority_task_woken = pdFALSE;
    (void)xStreamBufferSendFromISR(
        rx_stream_,
        &rx_byte_,
        sizeof(rx_byte_),
        &higher_priority_task_woken
    );

    // Re-arm immediately for the next incoming byte on this UART peripheral.
    (void)HAL_UART_Receive_IT(&huart_, reinterpret_cast<std::uint8_t*>(&rx_byte_), 1U);

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

void UartLink::on_error_isr(UART_HandleTypeDef* huart) noexcept {
    if ((huart == nullptr) || (huart->Instance != huart_.Instance)) {
        return;
    }

    rx_error_count_.fetch_add(1U, std::memory_order_relaxed);

    // Reading SR then DR clears ORE/FE/NE/PE on STM32F4 before re-arming RX.
    __HAL_UART_CLEAR_OREFLAG(&huart_);

    if (huart_.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&huart_, reinterpret_cast<std::uint8_t*>(&rx_byte_), 1U);
    }
}

bool UartLink::lock_tx(TickType_t timeout_ticks) noexcept {
    if (!use_tx_mutex_ || (tx_mutex_ == nullptr)) {
        return true;
    }
    return xSemaphoreTake(tx_mutex_, timeout_ticks) == pdTRUE;
}

void UartLink::unlock_tx() noexcept {
    if (use_tx_mutex_ && (tx_mutex_ != nullptr)) {
        (void)xSemaphoreGive(tx_mutex_);
    }
}

bool UartLink::send_packet(
    MsgType type,
    std::span<const std::byte> payload,
    TickType_t timeout_ticks
) noexcept {
    std::array<std::byte, maxFrameLen> frame_buf{};
    const std::size_t frame_len = encode_packet(type, payload, frame_buf);
    if (frame_len == 0U) {
        return false;
    }

    if (!lock_tx(timeout_ticks)) {
        return false;
    }

    // Convert TickType_t to millisecond timeout for HAL_UART_Transmit.
    const std::uint32_t hal_timeout_ms =
        (timeout_ticks == portMAX_DELAY)
            ? HAL_MAX_DELAY
            : static_cast<std::uint32_t>(
                  (static_cast<std::uint64_t>(timeout_ticks) * 1000ULL) /
                  static_cast<std::uint64_t>(configTICK_RATE_HZ)
              );

    const HAL_StatusTypeDef status = HAL_UART_Transmit(
        &huart_,
        reinterpret_cast<std::uint8_t*>(frame_buf.data()),
        static_cast<std::uint16_t>(frame_len),
        hal_timeout_ms
    );

    unlock_tx();
    return status == HAL_OK;
}

std::optional<DecodedPacket> UartLink::poll_rx(
    std::uint32_t now_ticks,
    std::uint32_t timeout_ticks
) noexcept {
    if (rx_stream_ == nullptr) {
        return std::nullopt;
    }

    std::byte byte{};
    while (xStreamBufferReceive(rx_stream_, &byte, sizeof(byte), 0U) == sizeof(byte)) {
        if (auto pkt = parser_.feed(byte, now_ticks, timeout_ticks); pkt.has_value()) {
            return pkt;
        }
    }

    return std::nullopt;
}

std::optional<DecodedPacket> UartLink::wait_rx(
    TickType_t wait_ticks,
    std::uint32_t frame_timeout_ticks
) noexcept {
    if (rx_stream_ == nullptr) {
        return std::nullopt;
    }

    std::byte byte{};
    if (xStreamBufferReceive(rx_stream_, &byte, sizeof(byte), wait_ticks) != sizeof(byte)) {
        return std::nullopt;
    }

    // Read tick count after waking so inter-byte timeout isn't skewed by wait_ticks.
    auto now_ticks = static_cast<std::uint32_t>(xTaskGetTickCount());
    if (auto pkt = parser_.feed(byte, now_ticks, frame_timeout_ticks); pkt.has_value()) {
        return pkt;
    }

    while (xStreamBufferReceive(rx_stream_, &byte, sizeof(byte), 0U) == sizeof(byte)) {
        now_ticks = static_cast<std::uint32_t>(xTaskGetTickCount());
        if (auto pkt = parser_.feed(byte, now_ticks, frame_timeout_ticks); pkt.has_value()) {
            return pkt;
        }
    }

    return std::nullopt;
}

std::uint32_t UartLink::rx_error_count() const noexcept {
    return rx_error_count_.load(std::memory_order_relaxed);
}

} // namespace CubeSatLink