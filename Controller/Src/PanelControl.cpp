#include "PanelControl.hpp"
#include <algorithm>

namespace panels {
bool validConfig(const Config& config) noexcept {
    if (!config.rampStepCdeg || !config.settlingMs || config.settlingMs > 0x7fffffffU ||
        !config.maximumRequestMs || config.maximumRequestMs > 0x7fffffffU) {
        return false;
    }
    for (const auto& calibration : config.calibration) {
        if (calibration.minimumAngleCdeg >= 0 || calibration.maximumAngleCdeg <= 0 ||
            calibration.minimumPulseUs < 500 || calibration.maximumPulseUs > 2500 ||
            calibration.minimumPulseUs >= calibration.neutralPulseUs ||
            calibration.neutralPulseUs >= calibration.maximumPulseUs) {
            return false;
        }
    }
    return true;
}

std::uint16_t pulseForAngle(const Calibration& calibration, std::int16_t angle) noexcept {
    // Caller validates calibration and angle. Map each side separately for asymmetric travel.
    const std::int32_t angleCdeg = angle;
    const auto lowPulseUs = calibration.reversed ? calibration.maximumPulseUs : calibration.minimumPulseUs;
    const auto highPulseUs = calibration.reversed ? calibration.minimumPulseUs : calibration.maximumPulseUs;
    const auto pulseUs = calibration.neutralPulseUs +
        (angleCdeg < 0
            ? angleCdeg * (static_cast<std::int32_t>(calibration.neutralPulseUs) - lowPulseUs) /
                -static_cast<std::int32_t>(calibration.minimumAngleCdeg)
            : angleCdeg * (static_cast<std::int32_t>(highPulseUs) - calibration.neutralPulseUs) /
                calibration.maximumAngleCdeg);
    return static_cast<std::uint16_t>(pulseUs);
}

PanelControl::PanelControl(Panel panel, const Config& config, bool ready) noexcept
    : mPanel(panel), mConfig(config) {
    mStatus.hardwareReady = ready && validConfig(config) && static_cast<unsigned>(panel) < 2;
    if (!mStatus.hardwareReady) {
        mStatus.fault = Fault::Driver;
    }
}

bool PanelControl::enabled() const noexcept {
    return mPermitted && mStatus.hardwareReady && mStatus.fault == Fault::None;
}

bool PanelControl::submit(const Request& request, std::uint32_t now) noexcept {
    update(now);
    if (!enabled() || request.panel != mPanel || request.modeGeneration != mStatus.modeGeneration ||
        !request.validForMs || request.validForMs > mConfig.maximumRequestMs ||
        now - request.issuedAtMs >= request.validForMs) {
        return false;
    }
    const auto& calibration = mConfig.calibration[static_cast<unsigned>(mPanel)];
    if (request.targetAngleCdeg < calibration.minimumAngleCdeg ||
        request.targetAngleCdeg > calibration.maximumAngleCdeg ||
        (mLastIssued && now - request.issuedAtMs >= now - *mLastIssued)) {
        return false;
    }
    mLastIssued = request.issuedAtMs;
    mRequest = request;
    mStatus.targetAngleCdeg = request.targetAngleCdeg;
    mStatus.commandExpired = false;
    mStatus.powerDenied = false;
    return true;
}

void PanelControl::cancel() noexcept {
    mRequest.reset();
}

void PanelControl::setPermission(bool permitted, std::uint32_t generation) noexcept {
    if (mPermitted != permitted || generation != mStatus.modeGeneration) {
        cancel();
        mLastIssued.reset();
    }
    mPermitted = permitted;
    mStatus.modeGeneration = generation;
    if (mStatus.fault == Fault::None && !mStatus.outputActive) {
        mStatus.state = enabled() ? State::Ready : State::Disabled;
    }
}

void PanelControl::update(std::uint32_t now) noexcept {
    if (mRequest && now - mRequest->issuedAtMs >= mRequest->validForMs) {
        cancel();
        mStatus.commandExpired = true;
    }
}

std::optional<std::int16_t> PanelControl::nextAngle() const noexcept {
    if (!enabled() || !mRequest) {
        return std::nullopt;
    }
    // Send the first requested pulse directly under a power reservation.
    // Subsequent ramps start from the last commanded angle because there is no position sensor.
    if (!mStatus.outputActive) {
        return mRequest->targetAngleCdeg;
    }
    const int current = mStatus.commandedAngleCdeg;
    const int delta = mRequest->targetAngleCdeg - current;
    if (!delta) {
        return std::nullopt;
    }
    return static_cast<std::int16_t>(
        current + std::clamp(delta, -static_cast<int>(mConfig.rampStepCdeg),
            static_cast<int>(mConfig.rampStepCdeg)));
}

void PanelControl::applied(std::int16_t angle, std::uint32_t now) noexcept {
    mStatus.commandedAngleCdeg = angle;
    mStatus.outputActive = true;
    mChangedAtMs = now;
    mStatus.state = State::Moving;
}

bool PanelControl::settled(std::uint32_t now) const noexcept {
    return !mStatus.outputActive || now - mChangedAtMs >= mConfig.settlingMs;
}

void PanelControl::setState(State state) noexcept {
    if (mStatus.fault == Fault::None) {
        mStatus.state = state;
    }
}

void PanelControl::denyPower() noexcept {
    cancel();
    mStatus.powerDenied = true;
}

void PanelControl::latchFault(Fault fault) noexcept {
    cancel();
    mStatus.fault = fault;
    mStatus.state = State::Fault;
    mStatus.outputActive = false;
}

bool PanelControl::canClearFault() const noexcept {
    return !mPermitted && !mStatus.outputActive && mStatus.hardwareReady;
}

bool PanelControl::clearFault() noexcept {
    if (!canClearFault()) {
        return false;
    }
    mStatus.fault = Fault::None;
    mStatus.state = State::Disabled;
    cancel();
    mLastIssued.reset();
    return true;
}
} // namespace panels
