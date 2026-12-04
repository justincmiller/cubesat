#include "Controller.hpp"
#include "CubeSatLink.h"
#include <array>
#include <cassert>
#include <cstring>
#include <limits>

namespace {
using namespace cubeSatLink;
constexpr CommandPayload modeCommand(unsigned mode) {
    return {static_cast<std::uint8_t>(CmdId::SetMode), static_cast<std::uint8_t>(mode), 0};
}
constexpr CommandPayload yawCommand(std::int16_t duty) {
    return {static_cast<std::uint8_t>(CmdId::ManualYaw), 0, duty};
}
constexpr CommandPayload panelCommand{static_cast<std::uint8_t>(CmdId::ManualCtrl), 42, 100};

void checkValidation() {
    Controller controller;
    assert(!controller.handleCommand(yawCommand(100), 0, 0));
    assert(controller.handleCommand(modeCommand(2), 10, 10));
    assert(!controller.handleCommand(yawCommand(100), 9, 11));
    assert(!controller.handleCommand(yawCommand(100), 10, 11));
    assert(!controller.handleCommand(yawCommand(manualYawLimitPermille + 1), 11, 11));
    assert(!controller.handleCommand(yawCommand(-(manualYawLimitPermille + 1)), 11, 11));
    assert(!controller.handleCommand(yawCommand(std::numeric_limits<std::int16_t>::min()), 11, 11));
    auto reserved = yawCommand(100); reserved.arg0 = 1;
    assert(!controller.handleCommand(reserved, 11, 11));
    assert(!controller.handleCommand(yawCommand(100), 12, 11)); // future timestamp
    assert(controller.handleCommand(yawCommand(manualYawLimitPermille), 11, 11));
    const auto yaw = controller.readManualYaw(12);
    assert(yaw && yaw->dutyPermille == manualYawLimitPermille && yaw->receivedAtMs == 11 &&
           yaw->validForMs == Controller::commandTimeoutMs);
    assert(!controller.handleCommand(yawCommand(-manualYawLimitPermille), 11, 12)); // repeated timestamp
    assert(controller.handleCommand(yawCommand(0), 11, 12)); // same-tick stop wins
    assert(controller.readManualYaw(12)->dutyPermille == 0);
    assert(controller.handleCommand(yawCommand(-manualYawLimitPermille), 13, 13));
    assert(!controller.handleCommand(yawCommand(100), 12, 14)); // delayed replacement
    assert(controller.handleCommand(modeCommand(2), 100, 100)); // no lifetime renewal
    constexpr auto expiresAt = 13U + Controller::commandTimeoutMs;
    assert(controller.readManualYaw(expiresAt - 1U));
    assert(!controller.readManualYaw(expiresAt));
    assert(!controller.handleCommand(yawCommand(100), 13, expiresAt));
    assert(controller.handleCommand(yawCommand(100), expiresAt + 1U, expiresAt + 1U));
    assert(!controller.handleCommand(modeCommand(255), expiresAt + 2U, expiresAt + 2U));
    assert(controller.readManualYaw(expiresAt + 2U));
    controller.enterSafe(expiresAt + 3U);
    assert(!controller.readManualYaw(expiresAt + 3U));
    assert(!controller.handleCommand(yawCommand(100), expiresAt + 4U, expiresAt + 4U));
    assert(controller.handleCommand(modeCommand(1), expiresAt + 5U, expiresAt + 5U));
    assert(!controller.handleCommand(yawCommand(100), expiresAt + 6U, expiresAt + 6U));
}
void checkIndependentLifetimesAndTransitions() {
    Controller controller;
    constexpr auto timeout = Controller::commandTimeoutMs;
    assert(controller.handleCommand(modeCommand(2), 0, 0));
    assert(controller.handleCommand(panelCommand, 1, 1));
    assert(controller.handleCommand(yawCommand(100), 250, 250));
    assert(!controller.readManualSetpoints(1U + timeout));
    assert(controller.readManualYaw(1U + timeout));
    assert(controller.handleCommand(panelCommand, 100U + timeout, 100U + timeout));
    assert(!controller.readManualYaw(250U + timeout));
    assert(controller.readManualSetpoints(250U + timeout));
    assert(controller.handleCommand(yawCommand(100), 251U + timeout, 251U + timeout));
    assert(controller.handleCommand(modeCommand(1), 252U + timeout, 252U + timeout));
    assert(!controller.readManualYaw(252U + timeout));
    assert(controller.handleCommand(modeCommand(2), 253U + timeout, 253U + timeout));
    assert(!controller.readManualYaw(254U + timeout));
    assert(!controller.handleCommand(yawCommand(100), 251U + timeout, 254U + timeout));
}
void checkWrapAndWire() {
    Controller controller;
    constexpr auto lastMs = std::numeric_limits<std::uint32_t>::max();
    assert(controller.handleCommand(modeCommand(2), lastMs - 10, lastMs - 10));
    assert(controller.handleCommand(yawCommand(-250), lastMs - 5, 0));
    constexpr std::uint32_t expires = (lastMs - 5) + Controller::commandTimeoutMs;
    assert(controller.readManualYaw(expires - 1));
    assert(!controller.readManualYaw(expires));

    static_assert(static_cast<unsigned>(CmdId::ManualYaw) == 0x13);
    static_assert(static_cast<unsigned>(CmdId::ManualCtrl) == 0x11);
    const auto command = yawCommand(-100);
    std::array<std::byte, maxFrameLen> buffer{};
    const auto length = encodeStruct(MsgType::Command, command, buffer);
    assert(length == headerLen + sizeof(CommandPayload) + crcLen);
    assert(buffer[3] == std::byte{0x13} && buffer[4] == std::byte{0});
    FrameParser parser;
    std::optional<DecodedPacket> decoded;
    for (unsigned i = 0; i < length; ++i) decoded = parser.feed(buffer[i], i, 25);
    assert(decoded && decoded->type == MsgType::Command && decoded->len == sizeof(command));
    CommandPayload roundTrip{};
    std::memcpy(&roundTrip, decoded->payload.data(), sizeof(roundTrip));
    assert(roundTrip.cmdId == command.cmdId && roundTrip.arg0 == 0 && roundTrip.arg1 == -100);
}
}
int main() { checkValidation(); checkIndependentLifetimesAndTransitions(); checkWrapAndWire(); }
