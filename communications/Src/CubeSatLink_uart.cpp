#include "CubeSatLink_uart.h"
#include "task.h"

namespace cubeSatLink {

UartLink::UartLink(UART_HandleTypeDef& huart, bool useTxMutex) noexcept
    : mHuart(huart), mUseTxMutex(useTxMutex) {}

bool UartLink::init(std::size_t rxStreamBytes, std::size_t rxTriggerBytes) noexcept {
    if (rxStreamBytes == 0U || rxTriggerBytes == 0U || rxTriggerBytes > rxStreamBytes) {
        return false;
    }

    if (mRxStream == nullptr) {
        mRxStream = xStreamBufferCreate(rxStreamBytes, rxTriggerBytes);
        if (mRxStream == nullptr) {
            return false;
        }
    } else {
        xStreamBufferReset(mRxStream);
    }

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
    if ((huart == nullptr) || (huart->Instance != mHuart.Instance) || (mRxStream == nullptr)) {
        return;
    }

    BaseType_t higherPriorityTaskWoken = pdFALSE;
    (void)xStreamBufferSendFromISR(
        mRxStream,
        &mRxByte,
        sizeof(mRxByte),
        &higherPriorityTaskWoken
    );

    // Re-arm immediately for the next incoming byte on this UART peripheral.
    (void)HAL_UART_Receive_IT(&mHuart, reinterpret_cast<std::uint8_t*>(&mRxByte), 1U);

    portYIELD_FROM_ISR(higherPriorityTaskWoken);
}

void UartLink::onErrorIsr(UART_HandleTypeDef* huart) noexcept {
    if ((huart == nullptr) || (huart->Instance != mHuart.Instance)) {
        return;
    }

    mRxErrorCount.fetch_add(1U, std::memory_order_relaxed);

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

std::optional<DecodedPacket> UartLink::pollRx(
    std::uint32_t nowTicks,
    std::uint32_t timeoutTicks
) noexcept {
    if (mRxStream == nullptr) {
        return std::nullopt;
    }

    std::byte byte{};
    while (xStreamBufferReceive(mRxStream, &byte, sizeof(byte), 0U) == sizeof(byte)) {
        if (auto pkt = mParser.feed(byte, nowTicks, timeoutTicks); pkt.has_value()) {
            return pkt;
        }
    }

    return std::nullopt;
}

std::optional<DecodedPacket> UartLink::waitRx(
    TickType_t waitTicks,
    std::uint32_t frameTimeoutTicks
) noexcept {
    if (mRxStream == nullptr) {
        return std::nullopt;
    }

    std::byte byte{};
    if (xStreamBufferReceive(mRxStream, &byte, sizeof(byte), waitTicks) != sizeof(byte)) {
        return std::nullopt;
    }

    // Read tick count after waking so inter-byte timeout isn't skewed by waitTicks.
    auto nowTicks = static_cast<std::uint32_t>(xTaskGetTickCount());
    if (auto pkt = mParser.feed(byte, nowTicks, frameTimeoutTicks); pkt.has_value()) {
        return pkt;
    }

    while (xStreamBufferReceive(mRxStream, &byte, sizeof(byte), 0U) == sizeof(byte)) {
        nowTicks = static_cast<std::uint32_t>(xTaskGetTickCount());
        if (auto pkt = mParser.feed(byte, nowTicks, frameTimeoutTicks); pkt.has_value()) {
            return pkt;
        }
    }

    return std::nullopt;
}

std::uint32_t UartLink::rxErrorCount() const noexcept {
    return mRxErrorCount.load(std::memory_order_relaxed);
}

} // namespace cubeSatLink