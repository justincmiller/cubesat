#include "Actuators.hpp"
#include "FreeRTOS.h"
#include "task.h"

namespace { actuators::Status snapshot; }
namespace actuators {
Status getStatus() {
    taskENTER_CRITICAL(); const auto status = snapshot; taskEXIT_CRITICAL(); return status;
}
cubeSatLink::ActuatorDiagnostics diagnostics(const Status& s) noexcept {
    cubeSatLink::ActuatorDiagnostics out{};
    out.mode = static_cast<std::uint8_t>(s.mode);
    out.capturedAtMs = s.capturedAtMs; out.modeGeneration = s.modeGeneration;
    out.wheelState = static_cast<std::uint8_t>(s.wheel.state);
    out.wheelFault = static_cast<std::uint8_t>(s.wheel.fault);
    out.wheelFlags = (s.wheel.hardwareReady ? 1U : 0U) | (s.wheel.waitingForPower ? 2U : 0U) |
                     (s.wheel.commandExpired ? 4U : 0U) | (s.wheel.powerDenied ? 8U : 0U);
    out.wheelDutyPermille = s.wheel.appliedDutyPermille;
    for (unsigned i = 0; i < 2; ++i) {
        const auto& p = s.panels[i]; auto& d = out.panels[i];
        d.state = static_cast<std::uint8_t>(p.state); d.fault = static_cast<std::uint8_t>(p.fault);
        d.flags = (p.hardwareReady ? 1U : 0U) | (p.outputActive ? 2U : 0U) |
                  (p.commandExpired ? 4U : 0U) | (p.powerDenied ? 8U : 0U);
        d.targetAngleCdeg = p.targetAngleCdeg; d.commandedAngleCdeg = p.commandedAngleCdeg;
    }
    out.powerPolicy = static_cast<std::uint8_t>(s.power.policy);
    out.powerFault = static_cast<std::uint8_t>(s.power.fault);
    out.powerFlags = (s.power.configured ? 1U : 0U) | (s.power.motionAllowed ? 2U : 0U) |
                     (s.power.currentEstimateValid ? 4U : 0U);
    out.activeMask = s.power.activeMask; out.revokedMask = s.power.revokedMask;
    out.reservedMa = s.power.reservedMa; out.deniedRequests = s.power.deniedRequests;
    return out;
}
void Supervisor::capture(std::uint32_t now) {
    taskENTER_CRITICAL();
    snapshot = {mController.getMode(), wheel::getStatus(),
                {panels::getStatus(panels::Panel::Left), panels::getStatus(panels::Panel::Right)},
                power::getStatus(), now, mModeGeneration};
    taskEXIT_CRITICAL();
}
void Supervisor::inhibit() {
    // Shared exclusion prevents an actuator task from applying an old request
    // between individual permission changes and the power revocation.
    taskENTER_CRITICAL();
    wheel::setPermission(false, ++mModeGeneration);
    panels::setPermission(false, mModeGeneration);
    power::setMotionAllowed(false);
    mForwardedYaw.reset(); mForwardedPanels = {};
    taskEXIT_CRITICAL();
}
bool Supervisor::apply(Action action, std::uint32_t now) {
    if (action == Action::ClearFaults) {
        // Healthy holding PWM may remain. A faulted channel must be disabled.
        const auto p = power::getStatus();
        const auto w = wheel::getStatus();
        if (mController.getMode() != Controller::Mode::Safe || !p.configured || p.motionAllowed || p.activeMask ||
            w.appliedDutyPermille || !w.hardwareReady ||
            !panels::getStatus(panels::Panel::Left).hardwareReady ||
            !panels::getStatus(panels::Panel::Right).hardwareReady) return false;
        inhibit();
        mController.cancelMotion(now);
        if (!power::clearFault()) return false;
        const bool wheelCleared = w.fault == wheel::Fault::None || wheel::clearFault();
        const bool panelsFaulted = panels::getStatus(panels::Panel::Left).fault != panels::Fault::None ||
                                  panels::getStatus(panels::Panel::Right).fault != panels::Fault::None;
        const bool panelsCleared = !panelsFaulted || panels::clearFault();
        return wheelCleared && panelsCleared;
    }
    inhibit();
    mController.cancelMotion(now);
    if (action == Action::EmergencyDisable) {
        wheel::emergencyDisable(); panels::emergencyDisable(); mController.enterSafe(now);
    }
    // Stop retains mode; permissions are restored by poll, with old requests cancelled.
    return true;
}
bool Supervisor::handleCommand(const cubeSatLink::CommandPayload& command, std::uint32_t issued, std::uint32_t now) {
    using cubeSatLink::CmdId;
    const auto id = static_cast<CmdId>(command.cmdId);
    if (mCommandBarrier && now - *mCommandBarrier >= Controller::commandTimeoutMs) mCommandBarrier.reset();
    if (now - issued >= Controller::commandTimeoutMs) return false;
    // Never lose a fresh stop/emergency or read-only query to timestamp granularity.
    if (id != CmdId::StopMotion && id != CmdId::EmergencyDisable && id != CmdId::GetStatus &&
        mCommandBarrier && now - issued >= now - *mCommandBarrier) return false;
    std::optional<Action> action;
    switch (id) {
    case CmdId::StopMotion: action = Action::StopMotion; break;
    case CmdId::EmergencyDisable: action = Action::EmergencyDisable; break;
    case CmdId::ClearFaults: action = Action::ClearFaults; break;
    case CmdId::GetStatus: return command.arg0 == 0 && command.arg1 == 0;
    default: break;
    }
    if (action) {
        if (command.arg0 || command.arg1) return false;
        taskENTER_CRITICAL();
        const bool accepted = apply(*action, now);
        taskEXIT_CRITICAL();
        if (accepted) mCommandBarrier = now;
        return accepted;
    }
    const auto oldMode = mController.getMode();
    const bool accepted = mController.handleCommand(command, issued, now);
    if (mController.getMode() != oldMode) inhibit();
    return accepted;
}
void Supervisor::poll(std::uint32_t now) {
    power::poll();
    if (power::getStatus().fault != power::Fault::None || wheel::getStatus().fault != wheel::Fault::None ||
        panels::getStatus(panels::Panel::Left).fault != panels::Fault::None ||
        panels::getStatus(panels::Panel::Right).fault != panels::Fault::None) {
        if (mController.getMode() != Controller::Mode::Safe) { inhibit(); mController.enterSafe(now); mCommandBarrier = now; }
    }
    const bool active = mController.getMode() == Controller::Mode::Manual || mController.getMode() == Controller::Mode::Auto;
    taskENTER_CRITICAL();
    power::setMotionAllowed(active);
    wheel::setPermission(active, mModeGeneration); panels::setPermission(active, mModeGeneration);
    taskEXIT_CRITICAL();
    for (unsigned i = 0; i < mForwardedPanels.size(); ++i) {
        auto request = mController.readManualPanel(static_cast<panels::Panel>(i), now);
        if (!request) { mForwardedPanels[i].reset(); continue; }
        request->modeGeneration = mModeGeneration;
        if (!mForwardedPanels[i] || mForwardedPanels[i]->issuedAtMs != request->issuedAtMs ||
            mForwardedPanels[i]->modeGeneration != mModeGeneration) {
            if (panels::submit(*request)) mForwardedPanels[i] = request;
        }
    }
    const auto yaw = mController.readManualYaw(now);
    if (!yaw) mForwardedYaw.reset();
    else if (!mForwardedYaw || mForwardedYaw->receivedAtMs != yaw->receivedAtMs || mForwardedYaw->dutyPermille != yaw->dutyPermille) {
        if (wheel::submit({yaw->dutyPermille, yaw->receivedAtMs, yaw->validForMs, mModeGeneration})) mForwardedYaw = yaw;
    }
    capture(now);
}
}
