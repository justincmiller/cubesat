/**
 * @file CubeSatLink_uart.cpp
 * @brief FreeRTOS + STM32 HAL UART transport implementation for CubeSatLink.
 */
#include "CubeSatLink_uart.h"
#include "task.h"

namespace cubeSatLink {

UartLink::UartLink(UART_HandleTypeDef& huart, bool useTxMutex) noexcept
    : mHuart(huart), mUseTxMutex(useTxMutex) {}

bool UartLink::init() noexcept {
    if (mRxQueue == nullptr) {
        mRxQueue = xQueueCreateStatic(rxQueueCapacity, sizeof(RxRecord), mRxStorage.data(), &mRxQueueControl);
        if (mRxQueue == nullptr) {
            return false;
        }
    } else {
        xQueueReset(mRxQueue);
    }
    mRxDiscontinuity = false;

    if (mUseTxMutex && (mTxMutex == nullptr)) {
        mTxMutex = xSemaphoreCreateMutex();
        if (mTxMutex == nullptr) {
            return false;
        }
    }

    mParser.reset();
    return true;
}

bool UartLink::startRx() noexcept {
    return HAL_UART_Receive_IT(
               &mHuart,
               reinterpret_cast<std::uint8_t*>(&mRxByte),
               1U
           ) == HAL_OK;
}

void UartLink::onRxIsr(UART_HandleTypeDef* huart) noexcept {
    if ((huart == nullptr) || (huart->Instance != mHuart.Instance) || (mRxQueue == nullptr)) {
        return;
    }

    const RxRecord record{
        static_cast<std::uint32_t>(xTaskGetTickCountFromISR()),
        mRxByte,
        mRxDiscontinuity
    };
    BaseType_t higherPriorityTaskWoken = pdFALSE;
    // Latch overflow discontinuity so the next successfully enqueued byte resets FrameParser.
    mRxDiscontinuity = xQueueSendFromISR(mRxQueue, &record, &higherPriorityTaskWoken) != pdPASS;
    if (mRxDiscontinuity) {
        mRxErrorCount.fetch_add(1U, std::memory_order_relaxed);
    }

    // Re-arm immediately for the next incoming byte on this UART peripheral.
    (void)HAL_UART_Receive_IT(&mHuart, reinterpret_cast<std::uint8_t*>(&mRxByte), 1U);

    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void UartLink::onErrorIsr(UART_HandleTypeDef* huart) noexcept {
    if ((huart == nullptr) || (huart->Instance != mHuart.Instance)) {
        return;
    }

    mRxErrorCount.fetch_add(1U, std::memory_order_relaxed);
    mRxDiscontinuity = true;

    // Reading SR then DR clears ORE/FE/NE/PE on STM32F4 before re-arming RX.
    __HAL_UART_CLEAR_OREFLAG(&mHuart);

    if (mHuart.RxState == HAL_UART_STATE_READY) {
        (void)HAL_UART_Receive_IT(&mHuart, reinterpret_cast<std::uint8_t*>(&mRxByte), 1U);
    }
}

bool UartLink::lockTx(TickType_t timeoutTicks) noexcept {
    if (!mUseTxMutex || (mTxMutex == nullptr)) {
        return true;
    }
    return xSemaphoreTake(mTxMutex, timeoutTicks) == pdTRUE;
}

void UartLink::unlockTx() noexcept {
    if (mUseTxMutex && (mTxMutex != nullptr)) {
        (void)xSemaphoreGive(mTxMutex);
    }
}

bool UartLink::sendPacket(
    MsgType type,
    std::span<const std::byte> payload,
    TickType_t timeoutTicks
) noexcept {
    std::array<std::byte, maxFrameLen> frameBuf{};
    const std::size_t frameLen = encodePacket(type, payload, frameBuf);
    if (frameLen == 0U) {
        return false;
    }

    if (!lockTx(timeoutTicks)) {
        return false;
    }

    // Convert TickType_t to millisecond timeout for HAL_UART_Transmit.
    const std::uint32_t halTimeoutMs =
        (timeoutTicks == portMAX_DELAY)
            ? HAL_MAX_DELAY
            : static_cast<std::uint32_t>(
                  (static_cast<std::uint64_t>(timeoutTicks) * 1000ULL) /
                  static_cast<std::uint64_t>(configTICK_RATE_HZ)
              );

    const HAL_StatusTypeDef status = HAL_UART_Transmit(
        &mHuart,
        reinterpret_cast<std::uint8_t*>(frameBuf.data()),
        static_cast<std::uint16_t>(frameLen),
        halTimeoutMs
    );

    unlockTx();
    return status == HAL_OK;
}

std::optional<DecodedPacket> UartLink::pollRx(std::uint32_t frameTimeoutTicks) noexcept {
    return waitRx(0U, frameTimeoutTicks);
}

std::optional<DecodedPacket> UartLink::waitRx(
    TickType_t waitTicks,
    std::uint32_t frameTimeoutTicks
) noexcept {
    if (mRxQueue == nullptr) {
        return std::nullopt;
    }

    RxRecord record{};
    // Bound each call to one queue capacity so continuous ISR traffic cannot starve the caller.
    for (std::size_t i = 0; i < rxQueueCapacity; ++i) {
        if (xQueueReceive(mRxQueue, &record, i == 0 ? waitTicks : 0U) != pdPASS) {
            break;
        }
        if (record.discontinuity) {
            mParser.reset();
        }
        if (auto packet = mParser.feed(record.byte, record.arrivalTick, frameTimeoutTicks)) {
            return packet;
        }
    }
    return std::nullopt;
}

std::uint32_t UartLink::rxErrorCount() const noexcept {
    return mRxErrorCount.load(std::memory_order_relaxed);
}

} // namespace cubeSatLink
