#include "Controller.hpp"

bool Controller::handleCommand(const cubeSatLink::CommandPayload& command,
                               std::uint32_t receivedAtMs, std::uint32_t nowMs) noexcept {
    expireCommands(nowMs);
    const std::uint32_t ageMs = nowMs - receivedAtMs;
    if (ageMs >= commandTimeoutMs) {
        return false;
    }

    switch (static_cast<cubeSatLink::CmdId>(command.cmdId)) {
    case cubeSatLink::CmdId::SetMode:
        return setMode(static_cast<Mode>(command.arg0), nowMs);
    case cubeSatLink::CmdId::ManualCtrl:
        // Compare elapsed times so a clock wrap does not make an older command look fresh.
        if (mMode != Mode::Manual || (mManualEntryMs && ageMs >= nowMs - *mManualEntryMs)) {
            return false;
        }
        mManualSetpoints = ManualSetpoints{static_cast<std::int16_t>(command.arg0), command.arg1};
        mManualReceivedAtMs = receivedAtMs;
        return true;
    case cubeSatLink::CmdId::Ping:
        // The communications task handles Ping in every mode.
        return false;
    case cubeSatLink::CmdId::ManualYaw:
        if (mMode != Mode::Manual || command.arg0 != 0 ||
            command.arg1 < -cubeSatLink::manualYawLimitPermille ||
            command.arg1 > cubeSatLink::manualYawLimitPermille ||
            (mManualEntryMs && ageMs >= nowMs - *mManualEntryMs)) return false;
        // Do not let delayed/repeated yaw commands replace a newer command.
        if (mManualYaw) {
            const auto previousAgeMs = nowMs - mManualYaw->receivedAtMs;
            if (ageMs > previousAgeMs || (ageMs == previousAgeMs && command.arg1 != 0)) return false;
        }
        mManualYaw = ManualYawSetpoint{command.arg1, receivedAtMs, commandTimeoutMs};
        return true;
    case cubeSatLink::CmdId::ManualPanel: {
        const unsigned i = command.arg0;
        if (mMode != Mode::Manual || i >= mManualPanels.size() ||
            command.arg1 < -cubeSatLink::manualPanelLimitCdeg || command.arg1 > cubeSatLink::manualPanelLimitCdeg ||
            (mManualEntryMs && ageMs >= nowMs - *mManualEntryMs) ||
            (mPanelLastIssued[i] && ageMs >= nowMs - *mPanelLastIssued[i])) return false;
        mPanelLastIssued[i] = receivedAtMs;
        mManualPanels[i] = panels::Request{static_cast<panels::Panel>(i), command.arg1, receivedAtMs, commandTimeoutMs, 0};
        return true;
    }
    case cubeSatLink::CmdId::StopMotion:
    case cubeSatLink::CmdId::EmergencyDisable:
    case cubeSatLink::CmdId::ClearFaults:
    case cubeSatLink::CmdId::GetStatus:
        // The supervisor handles hardware actions and diagnostic requests.
        return false;
    }
    return false;
}

std::optional<Controller::ManualSetpoints> Controller::readManualSetpoints(std::uint32_t nowMs) noexcept {
    expireCommands(nowMs);
    return mManualSetpoints;
}

void Controller::expireCommands(std::uint32_t nowMs) noexcept {
    for (auto& panel : mManualPanels)
        if (panel && nowMs - panel->issuedAtMs >= panel->validForMs) panel.reset();
    if (mManualYaw && nowMs - mManualYaw->receivedAtMs >= mManualYaw->validForMs) mManualYaw.reset();
    if (mManualSetpoints && nowMs - mManualReceivedAtMs >= commandTimeoutMs) {
        mManualSetpoints.reset();
    }
    // After one timeout window, every command from before Manual entry has expired.
    if (mManualEntryMs && nowMs - *mManualEntryMs >= commandTimeoutMs) {
        mManualEntryMs.reset();
    }
}

bool Controller::setMode(Mode requestedMode, std::uint32_t nowMs) noexcept {
    switch (requestedMode) {
    case Mode::Safe:
    case Mode::Auto:
    case Mode::Manual:
    case Mode::Hibernation:
        break;
    default:
        return false;
    }

    if (requestedMode != mMode) {
        mMode = requestedMode;
        mManualSetpoints.reset();
        mManualYaw.reset();
        mManualPanels = {};
        mPanelLastIssued = {};
        mManualEntryMs.reset();
        if (mMode == Mode::Manual) {
            mManualEntryMs = nowMs;
        }
    }
    return true;
}

void Controller::enterSafe(std::uint32_t nowMs) noexcept {
    (void)setMode(Mode::Safe, nowMs);
}

void Controller::cancelMotion(std::uint32_t nowMs) noexcept {
    mManualSetpoints.reset(); mManualYaw.reset(); mManualPanels = {}; mPanelLastIssued = {};
    if (mMode == Mode::Manual) mManualEntryMs = nowMs;
}

std::optional<Controller::ManualYawSetpoint> Controller::readManualYaw(std::uint32_t nowMs) noexcept {
    expireCommands(nowMs);
    return mMode == Mode::Manual ? mManualYaw : std::nullopt;
}

std::optional<panels::Request> Controller::readManualPanel(panels::Panel panel, std::uint32_t nowMs) noexcept {
    expireCommands(nowMs);
    const auto i = static_cast<unsigned>(panel);
    if (mMode != Mode::Manual || i >= mManualPanels.size()) return std::nullopt;
    return mManualPanels[i];
}
