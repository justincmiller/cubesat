#include "CubeSatLink_uart.h"
#include "task.h"
#include <cassert>

using namespace cubeSatLink;

int main() {
    UartLink link{huart1, false};
    assert(link.init() && link.startRx());
    constexpr std::uint32_t frameTimeout = 25;
    const auto receive = [&](std::byte byte, std::uint32_t tick) {
        testNowMs = tick;
        *uartRxTarget = std::to_integer<std::uint8_t>(byte);
        link.onRxIsr(&huart1);
    };
    std::array<std::byte, maxFrameLen> delayed{}, valid{};
    const CommandPayload manual{0x10, 2, 0}, automatic{0x10, 1, 0};
    const auto length = encodeStruct(MsgType::Command, manual, delayed);
    assert(length && encodeStruct(MsgType::Command, automatic, valid) == length);

    const auto expectAuto = [](const std::optional<DecodedPacket>& packet) {
        assert(packet && packet->type == MsgType::Command && packet->len == 4);
        assert(packet->payload[0] == std::byte{0x10} && packet->payload[1] == std::byte{1});
    };

    // Neither frame is dequeued until after the full burst of RX callbacks.
    for (std::size_t i = 0; i < length; ++i) receive(delayed[i], i < 3 ? 100 : 140);
    for (std::size_t i = 0; i < length; ++i) receive(valid[i], 141);
    testNowMs = 400;
    expectAuto(link.waitRx(10, frameTimeout));
    assert(!link.pollRx(frameTimeout));

    // A valid gap of exactly 25 ticks also works across FreeRTOS tick wrap.
    for (std::size_t i = 0; i < length; ++i)
        receive(valid[i], i < 3 ? UINT32_MAX - 9 : 15);
    expectAuto(link.pollRx(frameTimeout));

    // A dropped byte must break an in-progress frame even without a time gap.
    for (std::size_t i = 0; i < UartLink::rxQueueCapacity - 3; ++i) receive(std::byte{}, 500);
    for (std::size_t i = 0; i < 3; ++i) receive(delayed[i], 500);
    receive(std::byte{0xfe}, 500); // Queue full.
    assert(link.rxErrorCount() == 1 && !link.pollRx(frameTimeout));
    for (std::size_t i = 3; i < length; ++i) receive(delayed[i], 501);
    for (std::size_t i = 0; i < length; ++i) receive(valid[i], 501);
    expectAuto(link.pollRx(frameTimeout));

    for (std::size_t i = 0; i < 3; ++i) receive(delayed[i], 600);
    link.onErrorIsr(&huart1);
    for (std::size_t i = 3; i < length; ++i) receive(delayed[i], 601);
    for (std::size_t i = 0; i < length; ++i) receive(valid[i], 601);
    assert(link.rxErrorCount() == 2);
    expectAuto(link.waitRx(10, frameTimeout));
}
