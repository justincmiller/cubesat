#include "PanelControl.hpp"
#include "Controller.hpp"
#include "CubeSatLink.h"
#include <cassert>
#include <cstring>

namespace {
using namespace panels;
constexpr Request request(Panel panel, int angle, std::uint32_t time, std::uint32_t generation = 1) {
    return {panel, static_cast<std::int16_t>(angle), time, 500, generation};
}
void logic() {
    Config config;
    assert(validConfig(config));
    assert(pulseForAngle(config.calibration[0], -9000) == 500);
    assert(pulseForAngle(config.calibration[0], 0) == 1500);
    assert(pulseForAngle(config.calibration[0], 9000) == 2500);
    assert(pulseForAngle(config.calibration[1], -9000) == 2500);
    assert(pulseForAngle(config.calibration[1], 9000) == 500);
    auto invalid = config; invalid.calibration[0].minimumAngleCdeg = 0; assert(!validConfig(invalid));
    invalid = config; invalid.calibration[1].neutralPulseUs = 3000; assert(!validConfig(invalid));
    invalid = config; invalid.rampStepCdeg = 0; assert(!validConfig(invalid));
    Calibration asymmetric{-3000, 6000, 900, 1400, 2100, false};
    assert(pulseForAngle(asymmetric, -3000) == 900);
    assert(pulseForAngle(asymmetric, 6000) == 2100);
    assert(pulseForAngle(asymmetric, -1500) == 1150);
    PanelControl control(Panel::Left, config, true);
    assert(!control.submit(request(Panel::Left, 1000, 0), 0));
    control.setPermission(true, 1);
    assert(!control.submit(request(Panel::Right, 1000, 0), 0));
    assert(!control.submit(request(Panel::Left, -9001, 0), 0));
    assert(!control.submit(request(Panel::Left, 9001, 0), 0));
    assert(!control.submit(request(Panel::Left, 0, 1), 0)); // future
    assert(!control.submit(request(Panel::Left, 0, 0, 2), 0));
    auto zeroLifetime = request(Panel::Left, 0, 0); zeroLifetime.validForMs = 0;
    assert(!control.submit(zeroLifetime, 0));
    assert(control.submit(request(Panel::Left, 1000, 0), 0));
    assert(control.nextAngle() == 1000); // unknown initial position, no invented angle
    control.applied(1000, 0);
    assert(!control.settled(199) && control.settled(200));
    assert(!control.submit(request(Panel::Left, -1000, 0), 1));
    assert(control.submit(request(Panel::Left, -1000, 1), 1));
    assert(control.nextAngle() == 800);
    control.applied(800, 20);
    control.update(501);
    assert(!control.nextAngle() && control.getStatus().commandExpired);
    assert(control.getStatus().commandedAngleCdeg == 800 && control.getStatus().outputActive);
    assert(control.submit(request(Panel::Left, 200, 502), 502));
    control.setPermission(false, 2); control.setPermission(true, 3);
    assert(!control.nextAngle());
    assert(!control.submit(request(Panel::Left, 200, 503, 1), 503));
    control.latchFault(Fault::Emergency);
    assert(!control.submit(request(Panel::Left, 0, 504, 3), 504));
    assert(!control.clearFault());
    control.setPermission(false, 4); assert(control.clearFault());
    control.setPermission(true, 5); assert(!control.nextAngle());

    PanelControl wrap(Panel::Left, config, true);
    wrap.setPermission(true, 1);
    assert(wrap.submit(request(Panel::Left, 0, UINT32_MAX - 10), 0));
    assert(!wrap.submit(request(Panel::Left, 100, UINT32_MAX - 11), 0));
    assert(wrap.submit(request(Panel::Left, 100, 1), 1));
    wrap.applied(100, UINT32_MAX - 10);
    assert(!wrap.settled(188) && wrap.settled(189));
    wrap.update(500); assert(!wrap.getStatus().commandExpired);
    wrap.update(501); assert(wrap.getStatus().commandExpired);
}
void controllerAndWire() {
    using namespace cubeSatLink;
    Controller controller;
    const CommandPayload left{static_cast<std::uint8_t>(CmdId::ManualPanel), 0, 2000};
    const CommandPayload right{static_cast<std::uint8_t>(CmdId::ManualPanel), 1, -1500};
    const CommandPayload mode{static_cast<std::uint8_t>(CmdId::SetMode), 2, 0};
    assert(!controller.handleCommand(left, 0, 0));
    assert(controller.handleCommand(mode, 10, 10));
    assert(!controller.handleCommand(left, 10, 11));
    assert(!controller.handleCommand(left, 12, 11));
    auto bad = left; bad.arg0 = 2; assert(!controller.handleCommand(bad, 11, 11));
    bad = left; bad.arg1 = manualPanelLimitCdeg + 1; assert(!controller.handleCommand(bad, 11, 11));
    bad.arg1 = -manualPanelLimitCdeg - 1; assert(!controller.handleCommand(bad, 11, 11));
    assert(controller.handleCommand(left, 11, 100));
    assert(!controller.handleCommand(left, 11, 100));
    assert(!controller.handleCommand(left, 9, 100));
    assert(controller.handleCommand(right, 250, 250));
    assert(controller.handleCommand({static_cast<std::uint8_t>(CmdId::ManualYaw), 0, 100}, 300, 300));
    assert(controller.handleCommand(mode, 400, 400)); // no lifetime renewal
    constexpr auto timeout = Controller::commandTimeoutMs;
    auto setpoint = controller.readManualPanel(Panel::Left, 10U + timeout);
    assert(setpoint && setpoint->issuedAtMs == 11 && setpoint->validForMs == timeout);
    assert(!controller.readManualPanel(Panel::Left, 11U + timeout));
    assert(controller.readManualPanel(Panel::Right, 11U + timeout));
    assert(controller.readManualYaw(11U + timeout));
    assert(!controller.readManualPanel(Panel::Right, 250U + timeout));
    assert(controller.handleCommand(left, 251U + timeout, 251U + timeout));
    controller.enterSafe(252U + timeout);
    assert(!controller.readManualPanel(Panel::Left, 252U + timeout));
    assert(controller.handleCommand(mode, 253U + timeout, 253U + timeout));
    assert(!controller.handleCommand(left, 251U + timeout, 254U + timeout));
    assert(!controller.readManualPanel(static_cast<Panel>(255), 254U + timeout));
    assert(controller.handleCommand({static_cast<std::uint8_t>(CmdId::SetMode), 1, 0}, 255U + timeout, 255U + timeout));
    assert(!controller.handleCommand(left, 256U + timeout, 256U + timeout));
    static_assert(static_cast<unsigned>(CmdId::ManualPanel) == 0x14);
    static_assert(static_cast<unsigned>(CmdId::ManualCtrl) == 0x11);
    std::array<std::byte, maxFrameLen> buffer{};
    const auto length = encodeStruct(MsgType::Command, right, buffer);
    FrameParser parser; std::optional<DecodedPacket> decoded;
    for (unsigned i = 0; i < length; ++i) decoded = parser.feed(buffer[i], i, 25);
    assert(decoded && decoded->len == sizeof(right));
    CommandPayload copy{}; std::memcpy(&copy, decoded->payload.data(), sizeof(copy));
    assert(copy.cmdId == right.cmdId && copy.arg0 == 1 && copy.arg1 == -1500);
    Controller wrap;
    assert(wrap.handleCommand(mode, UINT32_MAX - 10, UINT32_MAX - 10));
    assert(wrap.handleCommand(left, UINT32_MAX - 5, 0));
    constexpr std::uint32_t wrapExpires = (UINT32_MAX - 5U) + timeout;
    assert(wrap.readManualPanel(Panel::Left, wrapExpires - 1U));
    assert(!wrap.readManualPanel(Panel::Left, wrapExpires));
}
}
int main() { logic(); controllerAndWire(); }
