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
    assert(!controller.handleCommand(yawCommand(251), 11, 11));
    assert(!controller.handleCommand(yawCommand(-251), 11, 11));
    assert(!controller.handleCommand(yawCommand(std::numeric_limits<std::int16_t>::min()), 11, 11));
    auto reserved = yawCommand(100); reserved.arg0 = 1;
    assert(!controller.handleCommand(reserved, 11, 11));
    assert(!controller.handleCommand(yawCommand(100), 12, 11)); // future timestamp
    assert(controller.handleCommand(yawCommand(250), 11, 11));
    const auto yaw = controller.readManualYaw(12);
    assert(yaw && yaw->dutyPermille == 250 && yaw->receivedAtMs == 11 && yaw->validForMs == 500);
    assert(!controller.handleCommand(yawCommand(-250), 11, 12)); // repeated timestamp
    assert(controller.handleCommand(yawCommand(0), 11, 12)); // same-tick stop wins
    assert(controller.readManualYaw(12)->dutyPermille == 0);
    assert(controller.handleCommand(yawCommand(-250), 13, 13));
    assert(!controller.handleCommand(yawCommand(100), 12, 14)); // delayed replacement
    assert(controller.handleCommand(modeCommand(2), 100, 100)); // no lifetime renewal
    assert(controller.readManualYaw(512));
    assert(!controller.readManualYaw(513));
    assert(!controller.handleCommand(yawCommand(100), 13, 513));
    assert(controller.handleCommand(yawCommand(100), 514, 514));
    assert(!controller.handleCommand(modeCommand(255), 515, 515));
    assert(controller.readManualYaw(515));
    controller.enterSafe(516);
    assert(!controller.readManualYaw(516));
    assert(!controller.handleCommand(yawCommand(100), 517, 517));
    assert(controller.handleCommand(modeCommand(1), 518, 518));
    assert(!controller.handleCommand(yawCommand(100), 519, 519));
}
void checkIndependentLifetimesAndTransitions() {
    Controller controller;
    assert(controller.handleCommand(modeCommand(2), 0, 0));
    assert(controller.handleCommand(panelCommand, 1, 1));
    assert(controller.handleCommand(yawCommand(100), 250, 250));
    assert(!controller.readManualSetpoints(501));
    assert(controller.readManualYaw(501));
    assert(controller.handleCommand(panelCommand, 600, 600));
    assert(!controller.readManualYaw(750));
    assert(controller.readManualSetpoints(750));
    assert(controller.handleCommand(yawCommand(100), 751, 751));
    assert(controller.handleCommand(modeCommand(1), 752, 752));
    assert(!controller.readManualYaw(752));
    assert(controller.handleCommand(modeCommand(2), 753, 753));
    assert(!controller.readManualYaw(754));
    assert(!controller.handleCommand(yawCommand(100), 751, 754));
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
