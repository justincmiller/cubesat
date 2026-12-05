/**
 * @file CubeSatLink_uart.h
 * @brief FreeRTOS + STM32 HAL UART transport wrapper for CubeSatLink frames.
 */
#pragma once

#include "CubeSatLink.h"
#include "CubeSatLink_defs.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "queue.h"
#include "usart.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

namespace cubeSatLink {

/**
 * @brief UART wrapper for STM32 HAL + FreeRTOS.
 *
 * Queues incoming bytes with their ISR arrival ticks,
 * feeds a state machine on pollRx(), and transmits framed packets
 * with mutex protection for concurrent callers.
 */
class UartLink {
public:
    static constexpr std::size_t rxQueueCapacity = 256U;

    /**
     * @param huart      HAL UART handle
     * @param useTxMutex Create a FreeRTOS mutex if multiple tasks may transmit.
     */
    explicit UartLink(UART_HandleTypeDef& huart = huart1, bool useTxMutex = true) noexcept;

    // Non-copyable and non-movable because FreeRTOS handles and HAL RX target
    // address are tied to this instance.
    UartLink(const UartLink&) = delete;
    UartLink& operator=(const UartLink&) = delete;
    UartLink(UartLink&&) = delete;
    UartLink& operator=(UartLink&&) = delete;

    /**
     * @brief Initializes the RX queue, optional TX mutex, and parser before receiving.
     * @return true if all required FreeRTOS primitives were created.
     */
    [[nodiscard]] bool init() noexcept;

    /**
     * @brief Arms a single-byte non-blocking interrupt receive on the UART peripheral.
     * @return true if HAL_UART_Receive_IT succeeded.
     */
    [[nodiscard]] bool startRx() noexcept;

    /**
     * @brief Call from HAL_UART_RxCpltCallback(huart) to push the received byte
     *        into the receive queue and re-arm interrupt reception.
     */
    void onRxIsr(UART_HandleTypeDef* huart) noexcept;

    /**
     * @brief Call from HAL_UART_ErrorCallback(huart) to clear UART error flags
     *        and re-arm interrupt reception.
     */
    void onErrorIsr(UART_HandleTypeDef* huart) noexcept;

    /**
     * @brief Encodes and transmits a raw byte payload frame over UART.
     * @return true if encoded and transmitted with HAL_OK.
     */
    [[nodiscard]] bool sendPacket(
        MsgType type,
        std::span<const std::byte> payload,
        TickType_t timeoutTicks = pdMS_TO_TICKS(50U)
    ) noexcept;

    /**
     * @brief Encodes a payload struct and transmits it over UART.
     */
    template <typename T>
    [[nodiscard]] bool sendStruct(
        MsgType type,
        const T& payloadObj,
        TickType_t timeoutTicks = pdMS_TO_TICKS(50U)
    ) noexcept {
        static_assert(sizeof(T) <= maxPayloadLen, "Payload struct exceeds maxPayloadLen");
        const auto* rawBytes = reinterpret_cast<const std::byte*>(&payloadObj);
        return sendPacket(type, std::span<const std::byte>{rawBytes, sizeof(T)}, timeoutTicks);
    }

    /**
     * @brief Drains queued RX records and advances FrameParser.
     * @return A complete DecodedPacket if a valid CRC frame finishes during this poll.
     */
    [[nodiscard]] std::optional<DecodedPacket> pollRx(
        std::uint32_t frameTimeoutTicks
    ) noexcept;

    /**
     * @brief Blocks up to waitTicks for incoming RX bytes, then drains and parses
     *        until a complete DecodedPacket is ready or the buffer is empty.
     */
    [[nodiscard]] std::optional<DecodedPacket> waitRx(
        TickType_t waitTicks,
        std::uint32_t frameTimeoutTicks
    ) noexcept;

    /** 
     * @brief Returns the cumulative count of UART RX errors and queue overflows.
     * Used for telemetry statistics.
     */
    [[nodiscard]] std::uint32_t rxErrorCount() const noexcept;

private:
    [[nodiscard]] bool lockTx(TickType_t timeoutTicks) noexcept;
    void unlockTx() noexcept;

    UART_HandleTypeDef& mHuart;
    bool                mUseTxMutex{true};
    std::byte           mRxByte{};

    struct RxRecord {
        std::uint32_t arrivalTick;
        std::byte     byte;
        bool          discontinuity;
    };

    StaticQueue_t                                                mRxQueueControl{};
    std::array<std::uint8_t, rxQueueCapacity * sizeof(RxRecord)> mRxStorage{};
    QueueHandle_t                                                mRxQueue{nullptr};
    bool                                                         mRxDiscontinuity{}; // Written by the UART ISR after initialization.
    SemaphoreHandle_t                                            mTxMutex{nullptr};
    FrameParser                                                  mParser{};
    std::atomic<std::uint32_t>                                   mRxErrorCount{0U};
};

} // namespace cubeSatLink
