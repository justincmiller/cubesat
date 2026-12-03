#include "Controller.hpp"

#include <cassert>
#include <cstdint>
#include <limits>

namespace {

using cubeSatLink::CmdId;
using cubeSatLink::CommandPayload;
using cubeSatLink::SatMode;

constexpr CommandPayload modeCommand(std::uint8_t wireMode) {
    return {static_cast<std::uint8_t>(CmdId::SetMode), wireMode, 0};
}

constexpr CommandPayload manualCommand{static_cast<std::uint8_t>(CmdId::ManualCtrl), 42U, -1800};

void checkModeTransitions() {
    Controller controller;
    assert(controller.getMode() == SatMode::Hibernation);
    assert(!controller.handleCommand(manualCommand, 1U, 1U));
    assert(!controller.readManualSetpoints(1U));

    assert(!controller.handleCommand(modeCommand(255U), 2U, 2U));
    assert(!controller.handleCommand(modeCommand(2U), 0U, Controller::commandTimeoutMs));
    assert(controller.getMode() == SatMode::Hibernation);

    assert(controller.handleCommand(modeCommand(2U), 510U, 520U));
    assert(controller.getMode() == SatMode::Manual);
    assert(!controller.handleCommand(manualCommand, 511U, 520U));
    assert(!controller.handleCommand(manualCommand, 520U, 520U));
    assert(controller.handleCommand(manualCommand, 521U, 522U));
    const auto manual = controller.readManualSetpoints(522U);
    assert(manual && manual->rollCdeg == 42 && manual->pitchCdeg == -1800);

    assert(controller.handleCommand(modeCommand(1U), 530U, 530U));
    assert(controller.getMode() == SatMode::Auto);
    assert(!controller.readManualSetpoints(530U));
    assert(!controller.handleCommand(manualCommand, 531U, 531U));

    assert(controller.handleCommand(modeCommand(2U), 540U, 541U));
    assert(!controller.readManualSetpoints(541U));
    assert(controller.handleCommand(manualCommand, 542U, 542U));
    assert(controller.handleCommand(modeCommand(3U), 550U, 550U));
    assert(controller.getMode() == SatMode::Hibernation);
    assert(!controller.readManualSetpoints(550U));
    assert(controller.handleCommand(modeCommand(0U), 560U, 560U));
    assert(controller.getMode() == SatMode::Safe);
    assert(!controller.handleCommand(manualCommand, 561U, 561U));
    assert(controller.handleCommand(modeCommand(1U), 562U, 562U));
    assert(controller.getMode() == SatMode::Auto);
}

void checkExpiryAcrossClockWrap() {
    Controller controller;
    constexpr std::uint32_t lastMs = std::numeric_limits<std::uint32_t>::max();
    constexpr std::uint32_t receivedAtMs = lastMs - 3U;
    constexpr std::uint32_t expiresAtMs = receivedAtMs + Controller::commandTimeoutMs;

    assert(controller.handleCommand(modeCommand(2U), lastMs - 5U, lastMs - 4U));
    assert(!controller.handleCommand(manualCommand, lastMs - 5U, 0U));
    assert(controller.handleCommand(manualCommand, receivedAtMs, 1U));

    // Repeating SetMode preserves the current setpoints without renewing their lifetime.
    assert(controller.handleCommand(modeCommand(2U), 2U, 2U));
    assert(controller.readManualSetpoints(expiresAtMs - 1U));
    assert(!controller.readManualSetpoints(expiresAtMs));
    assert(!controller.handleCommand(manualCommand, receivedAtMs, expiresAtMs));
    assert(controller.getMode() == SatMode::Manual);
    assert(controller.handleCommand(manualCommand, expiresAtMs, expiresAtMs));
}

} // namespace

int main() {
    checkModeTransitions();
    checkExpiryAcrossClockWrap();
}
