#pragma once

#include "CubeSatLink.h"
#include "CubeSatLink_defs.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "usart.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace CubeSatLink {

/**
 * @brief UART transport wrapper for STM32 HAL + FreeRTOS.
 *
 * Receives incoming bytes via HAL UART interrupt into a FreeRTOS StreamBuffer,
 * feeds a FrameParser state machine on poll_rx(), and transmits framed packets
 * with optional mutex protection for concurrent callers.
 */
class UartLink {
public:
    static constexpr std::size_t kDefaultRxStreamBytes = 256U;
    static constexpr std::size_t kDefaultRxTrigger     = 1U;

    /**
     * @param huart        HAL UART handle (defaults to USART1 handle `huart1`).
     * @param use_tx_mutex Create a FreeRTOS mutex if multiple tasks may transmit.
     */
    explicit UartLink(UART_HandleTypeDef& huart = huart1, bool use_tx_mutex = true) noexcept;

    // Non-copyable and non-movable because FreeRTOS handles and HAL RX target
    // address are tied to this instance.
    UartLink(const UartLink&) = delete;
    UartLink& operator=(const UartLink&) = delete;
    UartLink(UartLink&&) = delete;
    UartLink& operator=(UartLink&&) = delete;

    /**
     * @brief Allocates the RX stream buffer, optional TX mutex, and resets the parser.
     * @return true if all required FreeRTOS primitives were created.
     */
    [[nodiscard]] bool init(
        std::size_t rx_stream_bytes = kDefaultRxStreamBytes,
        std::size_t rx_trigger_bytes = kDefaultRxTrigger
    ) noexcept;

    /**
     * @brief Arms a single-byte non-blocking interrupt receive on the UART peripheral.
     * @return true if HAL_UART_Receive_IT succeeded.
     */
    [[nodiscard]] bool start_rx() noexcept;

    /**
     * @brief Call from HAL_UART_RxCpltCallback(huart) to push the received byte
     *        into the stream buffer and re-arm interrupt reception.
     */
    void on_rx_isr(UART_HandleTypeDef* huart) noexcept;

    /**
     * @brief Call from HAL_UART_ErrorCallback(huart) to clear UART error flags
     *        and re-arm interrupt reception.
     */
    void on_error_isr(UART_HandleTypeDef* huart) noexcept;

    /**
     * @brief Encodes and transmits a raw byte payload frame over UART.
     * @return true if encoded and transmitted with HAL_OK.
     */
    [[nodiscard]] bool send_packet(
        MsgType type,
        std::span<const std::byte> payload,
        TickType_t timeout_ticks = pdMS_TO_TICKS(50U)
    ) noexcept;

    /**
     * @brief Encodes a trivially copyable payload struct and transmits it over UART.
     */
    template <typename T>
    [[nodiscard]] bool send_struct(
        MsgType type,
        const T& payload_obj,
        TickType_t timeout_ticks = pdMS_TO_TICKS(50U)
    ) noexcept {
        static_assert(sizeof(T) <= maxPayloadLen, "Payload struct exceeds maxPayloadLen");
        const auto* raw_bytes = reinterpret_cast<const std::byte*>(&payload_obj);
        return send_packet(type, std::span<const std::byte>{raw_bytes, sizeof(T)}, timeout_ticks);
    }

    /**
     * @brief Drains queued RX bytes from the stream buffer and advances FrameParser.
     * @return A complete DecodedPacket if a valid CRC frame finishes during this poll.
     */
    [[nodiscard]] std::optional<DecodedPacket> poll_rx(
        std::uint32_t now_ticks,
        std::uint32_t timeout_ticks
    ) noexcept;

    /**
     * @brief Blocks up to wait_ticks for incoming RX bytes, then drains and parses
     *        until a complete DecodedPacket is ready or the buffer is empty.
     */
    [[nodiscard]] std::optional<DecodedPacket> wait_rx(
        TickType_t wait_ticks,
        std::uint32_t frame_timeout_ticks
    ) noexcept;

    [[nodiscard]] std::uint32_t rx_error_count() const noexcept;

private:
    [[nodiscard]] bool lock_tx(TickType_t timeout_ticks) noexcept;
    void unlock_tx() noexcept;

    UART_HandleTypeDef& huart_;
    bool use_tx_mutex_{true};
    std::byte rx_byte_{};

    StreamBufferHandle_t rx_stream_{nullptr};
    SemaphoreHandle_t tx_mutex_{nullptr};
    FrameParser parser_{};
    std::atomic<std::uint32_t> rx_error_count_{0U};
};

} // namespace CubeSatLink