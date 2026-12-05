#include "Actuators.hpp"
#include "FreeRTOS.h"
#include "task.h"
#include <algorithm>

namespace {
actuators::Status snapshot;
constexpr std::uint32_t manualYawSettleMs = 400;
constexpr std::uint32_t yawRateFreshMs = 60;
constexpr int manualYawSettleRateCdegPerSec = 200;
constexpr std::int16_t manualYawCorrectionDutyPermille = 750;
} // namespace

namespace actuators {
Status getStatus() {
    taskENTER_CRITICAL();
    const auto status = snapshot;
    taskEXIT_CRITICAL();
    return status;
}

cubeSatLink::ActuatorDiagnostics diagnostics(const Status& status) noexcept {
    cubeSatLink::ActuatorDiagnostics out{};
    out.mode = static_cast<std::uint8_t>(status.mode);
    out.capturedAtMs = status.capturedAtMs;
    out.modeGeneration = status.modeGeneration;
    out.wheelState = static_cast<std::uint8_t>(status.wheel.state);
    out.wheelFault = static_cast<std::uint8_t>(status.wheel.fault);
    out.wheelFlags = (status.wheel.hardwareReady ? 1U : 0U) | (status.wheel.waitingForPower ? 2U : 0U) |
        (status.wheel.commandExpired ? 4U : 0U) | (status.wheel.powerDenied ? 8U : 0U);
    // Older consoles read BudgetExhausted as Inhibited using the original two state bits.
    const bool exhausted = status.autoYawState == AutoYawState::BudgetExhausted;
    const auto wireState = exhausted ? AutoYawState::Inhibited : status.autoYawState;
    out.wheelFlags |= static_cast<std::uint8_t>(wireState) << cubeSatLink::autoYawStateShift;
    if (exhausted) {
        out.wheelFlags |= cubeSatLink::autoYawBudgetExhaustedFlag;
    }
    out.wheelDutyPermille = status.wheel.appliedDutyPermille;
    for (unsigned i = 0; i < 2; ++i) {
        const auto& panelStatus = status.panels[i];
        auto& panelDiagnostics = out.panels[i];
        panelDiagnostics.state = static_cast<std::uint8_t>(panelStatus.state);
        panelDiagnostics.fault = static_cast<std::uint8_t>(panelStatus.fault);
        panelDiagnostics.flags = (panelStatus.hardwareReady ? 1U : 0U) | (panelStatus.outputActive ? 2U : 0U) |
            (panelStatus.commandExpired ? 4U : 0U) | (panelStatus.powerDenied ? 8U : 0U);
        panelDiagnostics.targetAngleCdeg = panelStatus.targetAngleCdeg;
        panelDiagnostics.commandedAngleCdeg = panelStatus.commandedAngleCdeg;
    }
    out.powerPolicy = static_cast<std::uint8_t>(status.power.policy);
    out.powerFault = static_cast<std::uint8_t>(status.power.fault);
    out.powerFlags = (status.power.configured ? 1U : 0U) | (status.power.motionAllowed ? 2U : 0U) |
        (status.power.currentEstimateValid ? 4U : 0U);
    out.activeMask = status.power.activeMask;
    out.revokedMask = status.power.revokedMask;
    out.reservedMa = status.power.reservedMa;
    out.deniedRequests = status.power.deniedRequests;
    return out;
}

void Supervisor::capture(std::uint32_t now) {
    // Sample all actuator states under one lock so a task cannot change outputs mid-snapshot.
    taskENTER_CRITICAL();
    snapshot = {
        mController.getMode(),
        wheel::getStatus(),
        {panels::getStatus(panels::Panel::Left), panels::getStatus(panels::Panel::Right)},
        power::getStatus(),
        now,
        mModeGeneration,
        mAutoYawState
    };
    taskEXIT_CRITICAL();
}

void Supervisor::inhibit() {
    // Shared exclusion prevents an actuator task from applying an old request
    // between individual permission changes and the power revocation.
    taskENTER_CRITICAL();
    wheel::setPermission(false, ++mModeGeneration);
    panels::setPermission(false, mModeGeneration);
    power::setMotionAllowed(false);
    mForwardedYaw.reset();
    mForwardedPanels = {};
    mManualYawStopAtMs.reset();
    mAutoYaw.reset();
    mAutoPanels.reset();
    mAutoArmed = false;
    mAutoArmedAtMs.reset();
    mForwardedAutoFrame.reset();
    taskEXIT_CRITICAL();
}

bool Supervisor::apply(Action action, std::uint32_t now) {
    if (action == Action::ClearFaults) {
        // Healthy holding PWM may remain. A faulted channel must be disabled.
        const auto powerStatus = power::getStatus();
        const auto wheelStatus = wheel::getStatus();
        if (mController.getMode() != Controller::Mode::Safe || !powerStatus.configured ||
            powerStatus.motionAllowed || powerStatus.activeMask ||
            wheelStatus.appliedDutyPermille || !wheelStatus.hardwareReady ||
            !panels::getStatus(panels::Panel::Left).hardwareReady ||
            !panels::getStatus(panels::Panel::Right).hardwareReady) {
            return false;
        }
        inhibit();
        mController.cancelMotion(now);
        if (!power::clearFault()) {
            return false;
        }
        const bool wheelCleared = wheelStatus.fault == wheel::Fault::None || wheel::clearFault();
        const bool panelsFaulted = panels::getStatus(panels::Panel::Left).fault != panels::Fault::None ||
            panels::getStatus(panels::Panel::Right).fault != panels::Fault::None;
        const bool panelsCleared = !panelsFaulted || panels::clearFault();
        return wheelCleared && panelsCleared;
    }
    inhibit();
    mController.cancelMotion(now);
    if (action == Action::EmergencyDisable) {
        wheel::emergencyDisable();
        panels::emergencyDisable();
        mController.enterSafe(now);
    }
    // Stop retains mode. Auto requires explicit rearming with SetMode.
    return true;
}

bool Supervisor::handleCommand(const cubeSatLink::CommandPayload& command,
    std::uint32_t issued, std::uint32_t now) {
    using cubeSatLink::CmdId;
    const auto id = static_cast<CmdId>(command.cmdId);
    if (mCommandBarrier && now - *mCommandBarrier >= Controller::commandTimeoutMs) {
        mCommandBarrier.reset();
    }
    if (now - issued >= Controller::commandTimeoutMs) {
        return false;
    }
    // Stop and status requests can still run in the same millisecond as the command barrier.
    if (id != CmdId::StopMotion && id != CmdId::EmergencyDisable && id != CmdId::GetStatus &&
        mCommandBarrier && now - issued >= now - *mCommandBarrier) {
        return false;
    }
    std::optional<Action> action;
    switch (id) {
    case CmdId::StopMotion:
        action = Action::StopMotion;
        break;
    case CmdId::EmergencyDisable:
        action = Action::EmergencyDisable;
        break;
    case CmdId::ClearFaults:
        action = Action::ClearFaults;
        break;
    case CmdId::GetStatus:
        return command.arg0 == 0 && command.arg1 == 0;
    default:
        break;
    }
    if (action) {
        if (command.arg0 || command.arg1) {
            return false;
        }
        taskENTER_CRITICAL();
        const bool accepted = apply(*action, now);
        taskEXIT_CRITICAL();
        if (accepted) {
            mCommandBarrier = now;
        }
        return accepted;
    }
    const auto oldMode = mController.getMode();
    const bool accepted = mController.handleCommand(command, issued, now);
    if (mController.getMode() != oldMode) {
        inhibit();
    }
    if (accepted && id == CmdId::SetMode && mController.getMode() == Controller::Mode::Auto &&
        !mAutoArmed) {
        mAutoArmed = true;
        mAutoArmedAtMs = now;
    }
    return accepted;
}

// Called with the same critical section as wheel permission and output changes.
void Supervisor::pollFusedManualYaw(std::uint32_t now, const YawRateSample* yawRate) {
    const auto yaw = mController.readManualYaw(now);
    if (yaw && yaw->dutyPermille != 0) {
        if (mManualYawStopAtMs) {
            wheel::setPermission(false, mModeGeneration);
        }
        mManualYawStopAtMs.reset();
        wheel::setPermission(true, mModeGeneration);
        if ((!mForwardedYaw || mForwardedYaw->receivedAtMs != yaw->receivedAtMs) &&
            wheel::submit({yaw->dutyPermille, yaw->receivedAtMs, yaw->validForMs, mModeGeneration})) {
            mForwardedYaw = yaw;
        }
        return;
    }

    if (mForwardedYaw) {
        // A queued command that never drove the wheel cannot start a correction.
        if (wheel::getStatus().driveStartedAtMs) {
            mManualYawStopAtMs = yaw
            ? yaw->receivedAtMs
            : mForwardedYaw->receivedAtMs + mForwardedYaw->validForMs;
        }
        mForwardedYaw.reset();
        wheel::setPermission(false, mModeGeneration);
    }
    const auto stopAge = mManualYawStopAtMs ? now - *mManualYawStopAtMs : manualYawSettleMs;
    if (stopAge >= manualYawSettleMs) {
        mManualYawStopAtMs.reset();
    }
    const auto rateAge = yawRate ? now - yawRate->capturedAtMs : yawRateFreshMs;
    // A correction uses only gyro samples captured on or after the stop.
    if (!mManualYawStopAtMs || rateAge >= yawRateFreshMs || rateAge > stopAge ||
        (yawRate->rightCdegPerSec >= -manualYawSettleRateCdegPerSec &&
            yawRate->rightCdegPerSec <= manualYawSettleRateCdegPerSec)) {
        wheel::setPermission(false, mModeGeneration);
        return;
    }
    const auto duty = yawRate->rightCdegPerSec > 0
        ? -manualYawCorrectionDutyPermille
        : manualYawCorrectionDutyPermille;
    const auto validForMs = std::min(yawRateFreshMs, manualYawSettleMs - stopAge + rateAge);
    wheel::setPermission(true, mModeGeneration);
    (void)wheel::submit({static_cast<std::int16_t>(duty * rightYawDutySign),
        yawRate->capturedAtMs, validForMs, mModeGeneration});
}

void Supervisor::poll(std::uint32_t now, const light::Sample* lightSample, const YawRateSample* yawRate) {
    power::poll();
    if (power::getStatus().fault != power::Fault::None || wheel::getStatus().fault != wheel::Fault::None ||
        panels::getStatus(panels::Panel::Left).fault != panels::Fault::None ||
        panels::getStatus(panels::Panel::Right).fault != panels::Fault::None) {
        if (mController.getMode() != Controller::Mode::Safe) {
            inhibit();
            mController.enterSafe(now);
            mCommandBarrier = now;
        }
    }
    const bool manual = mController.getMode() == Controller::Mode::Manual;
    const bool automatic = mController.getMode() == Controller::Mode::Auto;
    AutoYawDecision autoYaw;
    taskENTER_CRITICAL();
    if (automatic && mAutoArmed) {
        // During the first freshness window, exclude scans started at or before arming.
        if (mAutoArmedAtMs && now - *mAutoArmedAtMs >= light::staleMs) {
            mAutoArmedAtMs.reset();
        }
        if (mAutoArmedAtMs && lightSample &&
            now - lightSample->capturedAtMs >= now - *mAutoArmedAtMs) {
            lightSample = nullptr;
        }
        if (mAutoArmedAtMs && yawRate &&
            now - yawRate->capturedAtMs >= now - *mAutoArmedAtMs) {
            yawRate = nullptr;
        }
        autoYaw = mAutoYaw.step(lightSample, now, wheel::getStatus().driveStartedAtMs, yawRate);
    }
    mAutoYawState = automatic ? autoYaw.state : AutoYawState::Inactive;
    const auto autoPanels = mAutoYawState == AutoYawState::Aligned
        ? mAutoPanels.step(lightSample, now)
        : std::nullopt;
    power::setMotionAllowed(manual || autoYaw.request.has_value() || autoPanels.has_value());
    if (manual && mUseYawRate) {
        pollFusedManualYaw(now, yawRate);
    } else {
        wheel::setPermission(manual || autoYaw.request.has_value(), mModeGeneration);
    }
    panels::setPermission(manual || autoPanels.has_value(), mModeGeneration);
    if (!autoYaw.request) {
        mForwardedAutoFrame.reset();
    } else if (mForwardedAutoFrame != autoYaw.request->issuedAtMs) {
        const auto& request = *autoYaw.request;
        if (wheel::submit({request.dutyPermille, request.issuedAtMs, request.validForMs,
                mModeGeneration, request.maximumDriveMs})) {
            mForwardedAutoFrame = request.issuedAtMs;
        }
    }
    taskEXIT_CRITICAL();
    for (unsigned i = 0; i < mForwardedPanels.size(); ++i) {
        const auto panel = static_cast<panels::Panel>(i);
        auto request = mController.readManualPanel(panel, now);
        if (autoPanels) {
            const auto angle = panel == panels::Panel::Left
                ? autoPanels->leftAngleCdeg : autoPanels->rightAngleCdeg;
            request = panels::Request{
                panel, angle, autoPanels->capturedAtMs, autoPanels->validForMs, mModeGeneration
            };
        }
        if (!request) {
            mForwardedPanels[i].reset();
            continue;
        }
        request->modeGeneration = mModeGeneration;
        if (!mForwardedPanels[i] || mForwardedPanels[i]->issuedAtMs != request->issuedAtMs ||
            mForwardedPanels[i]->modeGeneration != mModeGeneration) {
            if (panels::submit(*request)) {
                mForwardedPanels[i] = request;
            }
        }
    }
    if (manual && !mUseYawRate) {
        const auto yaw = mController.readManualYaw(now);
        if (!yaw) {
            mForwardedYaw.reset();
        } else if (!mForwardedYaw || mForwardedYaw->receivedAtMs != yaw->receivedAtMs ||
            mForwardedYaw->dutyPermille != yaw->dutyPermille) {
            if (wheel::submit({yaw->dutyPermille, yaw->receivedAtMs, yaw->validForMs, mModeGeneration, 0U, true})) {
                mForwardedYaw = yaw;
            }
        }
    }
    capture(now);
}
} // namespace actuators
