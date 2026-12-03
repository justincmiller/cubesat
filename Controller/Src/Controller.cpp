#include "Controller.hpp"

bool Controller::HandleCommand(const CubeSatLink::CommandPayload& command,
                               std::uint32_t received_at_ms, std::uint32_t now_ms) noexcept {
    ExpireCommands(now_ms);
    const std::uint32_t age_ms = now_ms - received_at_ms;
    if (age_ms >= kCommandTimeoutMs) {
        return false;
    }

    switch (static_cast<CubeSatLink::CmdId>(command.cmd_id)) {
    case CubeSatLink::CmdId::SetMode:
        return SetMode(static_cast<Mode>(command.arg0), now_ms);
    case CubeSatLink::CmdId::ManualCtrl:
        // Compare elapsed times so a clock wrap does not make an older command look fresh.
        if (mode_ != Mode::Manual || (manual_entry_ms_ && age_ms >= now_ms - *manual_entry_ms_)) {
            return false;
        }
        manual_setpoints_ = ManualSetpoints{static_cast<std::int16_t>(command.arg0), command.arg1};
        manual_received_at_ms_ = received_at_ms;
        return true;
    case CubeSatLink::CmdId::Ping:
        // The communications task handles Ping in every mode.
        return false;
    }
    return false;
}

std::optional<Controller::ManualSetpoints> Controller::ReadManualSetpoints(std::uint32_t now_ms) noexcept {
    ExpireCommands(now_ms);
    return manual_setpoints_;
}

void Controller::ExpireCommands(std::uint32_t now_ms) noexcept {
    if (manual_setpoints_ && now_ms - manual_received_at_ms_ >= kCommandTimeoutMs) {
        manual_setpoints_.reset();
    }
    // After one timeout window, every command from before Manual entry has expired.
    if (manual_entry_ms_ && now_ms - *manual_entry_ms_ >= kCommandTimeoutMs) {
        manual_entry_ms_.reset();
    }
}

bool Controller::SetMode(Mode requested_mode, std::uint32_t now_ms) noexcept {
    switch (requested_mode) {
    case Mode::Safe:
    case Mode::Auto:
    case Mode::Manual:
    case Mode::Hibernation:
        break;
    default:
        return false;
    }

    if (requested_mode != mode_) {
        mode_ = requested_mode;
        manual_setpoints_.reset();
        manual_entry_ms_.reset();
        if (mode_ == Mode::Manual) {
            manual_entry_ms_ = now_ms;
        }
    }
    return true;
}

void Controller::EnterSafe(std::uint32_t now_ms) noexcept {
    (void)SetMode(Mode::Safe, now_ms);
}
