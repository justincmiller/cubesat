#include "PanelControl.hpp"
#include <algorithm>
#include <cstdlib>

namespace panels {
bool validConfig(const Config& config) noexcept {
    if (!config.rampStepCdeg || !config.settlingMs || config.settlingMs > 0x7fffffffU ||
        !config.maximumRequestMs || config.maximumRequestMs > 0x7fffffffU) return false;
    for (const auto& c : config.calibration) {
        if (c.minimumAngleCdeg >= 0 || c.maximumAngleCdeg <= 0 ||
            c.minimumPulseUs < 500 || c.maximumPulseUs > 2500 ||
            c.minimumPulseUs >= c.neutralPulseUs || c.neutralPulseUs >= c.maximumPulseUs) return false;
        if (c.mode != Mode::Positional && c.mode != Mode::Continuous) return false;
        if (c.mode == Mode::Continuous) {
            if (c.minimumPulseUs > c.negativeDrivePulseUs || c.negativeDrivePulseUs >= c.neutralPulseUs ||
                c.neutralPulseUs >= c.positiveDrivePulseUs || c.positiveDrivePulseUs > c.maximumPulseUs ||
                !c.positiveRateCdegPerSec || !c.negativeRateCdegPerSec) return false;
        }
    }
    return true;
}
std::uint16_t pulseForAngle(const Calibration& c, std::int16_t angle) noexcept {
    // Caller validates calibration and angle. Map each side separately for asymmetric travel.
    const std::int32_t a = angle;
    const auto lowPulse = c.reversed ? c.maximumPulseUs : c.minimumPulseUs;
    const auto highPulse = c.reversed ? c.minimumPulseUs : c.maximumPulseUs;
    const auto pulse = c.neutralPulseUs + (a < 0 ?
        a * (static_cast<std::int32_t>(c.neutralPulseUs) - lowPulse) / -static_cast<std::int32_t>(c.minimumAngleCdeg) :
        a * (static_cast<std::int32_t>(highPulse) - c.neutralPulseUs) / c.maximumAngleCdeg);
    return static_cast<std::uint16_t>(pulse);
}
std::uint16_t pulseForContinuousDrive(const Calibration& c, std::int8_t direction) noexcept {
    if (direction == 0) return c.neutralPulseUs;
    if (direction > 0) return c.reversed ? c.negativeDrivePulseUs : c.positiveDrivePulseUs;
    return c.reversed ? c.positiveDrivePulseUs : c.negativeDrivePulseUs;
}
PanelControl::PanelControl(Panel panel, const Config& config, bool ready) noexcept : mPanel(panel), mConfig(config) {
    mStatus.hardwareReady = ready && validConfig(config) && static_cast<unsigned>(panel) < 2;
    if (!mStatus.hardwareReady) mStatus.fault = Fault::Driver;
}
bool PanelControl::enabled() const noexcept { return mPermitted && mStatus.hardwareReady && mStatus.fault == Fault::None; }
bool PanelControl::isContinuous() const noexcept {
    const auto i = static_cast<unsigned>(mPanel);
    return i < mConfig.calibration.size() && mConfig.calibration[i].mode == Mode::Continuous;
}
bool PanelControl::submit(const Request& r, std::uint32_t now) noexcept {
    update(now);
    if (!enabled() || r.panel != mPanel || r.modeGeneration != mStatus.modeGeneration ||
        !r.validForMs || r.validForMs > mConfig.maximumRequestMs || now - r.issuedAtMs >= r.validForMs) return false;
    const auto& c = mConfig.calibration[static_cast<unsigned>(mPanel)];
    if (r.targetAngleCdeg < c.minimumAngleCdeg || r.targetAngleCdeg > c.maximumAngleCdeg ||
        (mLastIssued && now - r.issuedAtMs >= now - *mLastIssued)) return false;
    mLastIssued = r.issuedAtMs;
    mRequest = r;
    mStatus.targetAngleCdeg = r.targetAngleCdeg;
    mStatus.commandExpired = false;
    mStatus.powerDenied = false;
    return true;
}
void PanelControl::cancel() noexcept { mRequest.reset(); }
void PanelControl::setPermission(bool permitted, std::uint32_t generation) noexcept {
    if (mPermitted != permitted || generation != mStatus.modeGeneration) {
        cancel(); mLastIssued.reset();
    }
    mPermitted = permitted; mStatus.modeGeneration = generation;
    if (mStatus.fault == Fault::None && !mStatus.outputActive) mStatus.state = enabled() ? State::Ready : State::Disabled;
}
void PanelControl::update(std::uint32_t now) noexcept {
    if (isContinuous() && mDriveDirection != 0) {
        const auto& c = mConfig.calibration[static_cast<unsigned>(mPanel)];
        const std::uint32_t dtMs = now - mDriveUpdatedAtMs;
        const std::uint16_t rate = mDriveDirection > 0 ? c.positiveRateCdegPerSec : c.negativeRateCdegPerSec;
        const std::uint64_t total = mDriveResidual + static_cast<std::uint64_t>(dtMs) * rate;
        const auto step = static_cast<std::int32_t>(total / 1000U);
        mDriveResidual = total % 1000U;
        mDriveUpdatedAtMs = now;
        mStatus.commandedAngleCdeg = static_cast<std::int16_t>(std::clamp<std::int32_t>(
            static_cast<std::int32_t>(mStatus.commandedAngleCdeg) + mDriveDirection * step,
            c.minimumAngleCdeg, c.maximumAngleCdeg));
    }
    if (mRequest && now - mRequest->issuedAtMs >= mRequest->validForMs) {
        cancel(); mStatus.commandExpired = true;
    }
}
std::optional<std::int16_t> PanelControl::nextAngle() const noexcept {
    if (isContinuous() || !enabled() || !mRequest) return std::nullopt;
    // At first enable physical position is unknown: send the requested pulse under a slot.
    if (!mStatus.outputActive) return mRequest->targetAngleCdeg;
    const int current = mStatus.commandedAngleCdeg;
    const int delta = mRequest->targetAngleCdeg - current;
    if (!delta) return std::nullopt;
    return static_cast<std::int16_t>(current + std::clamp(delta, -static_cast<int>(mConfig.rampStepCdeg), static_cast<int>(mConfig.rampStepCdeg)));
}
std::optional<std::int8_t> PanelControl::nextContinuousDrive() const noexcept {
    if (!isContinuous()) return std::nullopt;
    std::int8_t desiredDirection = 0;
    if (enabled() && mRequest) {
        const auto& c = mConfig.calibration[static_cast<unsigned>(mPanel)];
        const int delta = static_cast<int>(mRequest->targetAngleCdeg) - static_cast<int>(mStatus.commandedAngleCdeg);
        const std::uint16_t rate = delta >= 0 ? c.positiveRateCdegPerSec : c.negativeRateCdegPerSec;
        const int deadband = std::max<int>(1, static_cast<int>((20U * rate) / 2000U));
        if ((mDriveDirection > 0 && delta <= deadband) ||
            (mDriveDirection < 0 && -delta <= deadband) ||
            std::abs(delta) <= deadband) {
            desiredDirection = 0;
        } else {
            desiredDirection = delta > 0 ? 1 : -1;
        }
        if (mDriveDirection != 0 && desiredDirection != 0 && desiredDirection != mDriveDirection) {
            desiredDirection = 0;
        }
    }
    if (desiredDirection != 0) return desiredDirection;
    if (mDriveDirection != 0) return static_cast<std::int8_t>(0);
    return std::nullopt;
}
void PanelControl::applied(std::int16_t angle, std::uint32_t now) noexcept {
    mStatus.commandedAngleCdeg = angle; mStatus.outputActive = true; mChangedAtMs = now;
    mStatus.state = State::Moving;
}
void PanelControl::appliedContinuousDrive(std::int8_t direction, std::uint32_t now) noexcept {
    if (direction != 0) {
        if (mDriveDirection != direction) {
            mDriveDirection = direction;
            mDriveUpdatedAtMs = now;
            mDriveResidual = 0;
        }
        mSettlingStop = false;
        mStatus.outputActive = true;
        mStatus.state = State::Moving;
    } else {
        mDriveDirection = 0;
        mDriveResidual = 0;
        mChangedAtMs = now;
        mSettlingStop = true;
        mStatus.outputActive = true;
        mStatus.state = State::Moving;
    }
}
void PanelControl::outputDisabled() noexcept {
    mSettlingStop = false;
    mStatus.outputActive = false;
}
bool PanelControl::settled(std::uint32_t now) const noexcept {
    if (isContinuous()) {
        return mDriveDirection == 0 && (!mSettlingStop || now - mChangedAtMs >= mConfig.settlingMs);
    }
    return !mStatus.outputActive || now - mChangedAtMs >= mConfig.settlingMs;
}
void PanelControl::setState(State state) noexcept { if (mStatus.fault == Fault::None) mStatus.state = state; }
void PanelControl::denyPower() noexcept { cancel(); mStatus.powerDenied = true; }
void PanelControl::latchFault(Fault fault) noexcept {
    cancel(); mDriveDirection = 0; mDriveResidual = 0; mSettlingStop = false;
    mStatus.fault = fault; mStatus.state = State::Fault; mStatus.outputActive = false;
}
bool PanelControl::canClearFault() const noexcept { return !mPermitted && !mStatus.outputActive && mStatus.hardwareReady; }
bool PanelControl::clearFault() noexcept {
    if (!canClearFault()) return false;
    mStatus.fault = Fault::None; mStatus.state = State::Disabled;
    cancel(); mLastIssued.reset(); return true;
}
}
