#include "Controller.hpp"

#include <cassert>
#include <cstdint>
#include <limits>

namespace {

using CubeSatLink::CmdId;
using CubeSatLink::CommandPayload;
using CubeSatLink::SatMode;

constexpr CommandPayload ModeCommand(std::uint8_t wire_mode) {
    return {static_cast<std::uint8_t>(CmdId::SetMode), wire_mode, 0};
}

constexpr CommandPayload kManualCommand{static_cast<std::uint8_t>(CmdId::ManualCtrl), 42U, -1800};

void CheckModeTransitions() {
    Controller controller;
    assert(controller.GetMode() == SatMode::Hibernation);
    assert(!controller.HandleCommand(kManualCommand, 1U, 1U));
    assert(!controller.ReadManualSetpoints(1U));

    assert(!controller.HandleCommand(ModeCommand(255U), 2U, 2U));
    assert(!controller.HandleCommand(ModeCommand(2U), 0U, Controller::kCommandTimeoutMs));
    assert(controller.GetMode() == SatMode::Hibernation);

    assert(controller.HandleCommand(ModeCommand(2U), 510U, 520U));
    assert(controller.GetMode() == SatMode::Manual);
    assert(!controller.HandleCommand(kManualCommand, 511U, 520U));
    assert(!controller.HandleCommand(kManualCommand, 520U, 520U));
    assert(controller.HandleCommand(kManualCommand, 521U, 522U));
    const auto manual = controller.ReadManualSetpoints(522U);
    assert(manual && manual->roll_cdeg == 42 && manual->pitch_cdeg == -1800);

    assert(controller.HandleCommand(ModeCommand(1U), 530U, 530U));
    assert(controller.GetMode() == SatMode::Auto);
    assert(!controller.ReadManualSetpoints(530U));
    assert(!controller.HandleCommand(kManualCommand, 531U, 531U));

    assert(controller.HandleCommand(ModeCommand(2U), 540U, 541U));
    assert(!controller.ReadManualSetpoints(541U));
    assert(controller.HandleCommand(kManualCommand, 542U, 542U));
    assert(controller.HandleCommand(ModeCommand(3U), 550U, 550U));
    assert(controller.GetMode() == SatMode::Hibernation);
    assert(!controller.ReadManualSetpoints(550U));
    assert(controller.HandleCommand(ModeCommand(0U), 560U, 560U));
    assert(controller.GetMode() == SatMode::Safe);
    assert(!controller.HandleCommand(kManualCommand, 561U, 561U));
    assert(controller.HandleCommand(ModeCommand(1U), 562U, 562U));
    assert(controller.GetMode() == SatMode::Auto);
}

void CheckExpiryAcrossClockWrap() {
    Controller controller;
    constexpr std::uint32_t last_ms = std::numeric_limits<std::uint32_t>::max();
    constexpr std::uint32_t received_at_ms = last_ms - 3U;
    constexpr std::uint32_t expires_at_ms = received_at_ms + Controller::kCommandTimeoutMs;

    assert(controller.HandleCommand(ModeCommand(2U), last_ms - 5U, last_ms - 4U));
    assert(!controller.HandleCommand(kManualCommand, last_ms - 5U, 0U));
    assert(controller.HandleCommand(kManualCommand, received_at_ms, 1U));

    // Repeating SetMode preserves the current setpoints without renewing their lifetime.
    assert(controller.HandleCommand(ModeCommand(2U), 2U, 2U));
    assert(controller.ReadManualSetpoints(expires_at_ms - 1U));
    assert(!controller.ReadManualSetpoints(expires_at_ms));
    assert(!controller.HandleCommand(kManualCommand, received_at_ms, expires_at_ms));
    assert(controller.GetMode() == SatMode::Manual);
    assert(controller.HandleCommand(kManualCommand, expires_at_ms, expires_at_ms));
}

} // namespace

int main() {
    CheckModeTransitions();
    CheckExpiryAcrossClockWrap();
}
