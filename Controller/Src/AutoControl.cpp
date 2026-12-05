#include "AutoControl.hpp"
#include <algorithm>
#include <cstdlib>

namespace {
// Observed motor breakaway: 675 permille.
constexpr int coarseDutyPermille = 850;
constexpr int fineDutyPermille = 750;
constexpr int enterDeadbandPermille = 50;
constexpr int exitDeadbandPermille = 80;
constexpr std::uint32_t burstMs = 300;
constexpr std::uint32_t rateControlledBurstMs = 160;
constexpr int settledRateCdegPerSec = 400;
constexpr int minimumTargetRateCdegPerSec = 800;
constexpr int maximumTargetRateCdegPerSec = 3000;
constexpr int rateGainCdegPerSecPerPermille = 10;
constexpr std::uint32_t powerWaitMs = 500;
constexpr std::uint32_t restMs = 200;
constexpr unsigned burstLimit = 5;
constexpr std::uint32_t alignmentDwellMs = 300;
constexpr std::uint32_t displacementDwellMs = 200;
} // namespace

void AutoYawControl::reset() noexcept {
    mBurstStartedAtMs.reset();
    mWaitingSinceMs.reset();
    mRestStartedAtMs.reset();
    mLastUsableFrameAtMs.reset();
    mAlignedSinceMs.reset();
    mDisplacedSinceMs.reset();
    mBurstsStarted = 0;
    mAligned = false;
    mAwaitingDisplacement = false;
    mBudgetExhausted = false;
}

AutoYawDecision AutoYawControl::step(const light::Sample* input, std::uint32_t nowMs,
    std::optional<std::uint32_t> driveStartedAtMs,
    const YawRateSample* yawRate) noexcept {
    using light::Direction;
    if (mBudgetExhausted) {
        return {AutoYawState::BudgetExhausted, {}};
    }
    AutoYawDecision decision;
    int duty = 0;
    bool opticalAligned = false;
    bool settled = false;
    const bool rateFresh = yawRate && light::isFresh(nowMs, yawRate->capturedAtMs);
    const auto driveWindowMs = mUseYawRate ? rateControlledBurstMs : burstMs;
    std::uint32_t oldestAge = 0;
    std::uint32_t newestAge = 0;
    if (input && light::isFresh(nowMs, input->capturedAtMs) && input->estimate.valid &&
        (!mUseYawRate || rateFresh)) {
        oldestAge = newestAge = nowMs - input->capturedAtMs;
        if (mUseYawRate) {
            const auto rateAge = nowMs - yawRate->capturedAtMs;
            oldestAge = std::max(oldestAge, rateAge);
            newestAge = std::min(newestAge, rateAge);
        }
        const auto& estimate = input->estimate;
        switch (estimate.coarseDirection) {
        case Direction::Left:
            duty = -coarseDutyPermille;
            break;
        case Direction::Right:
        case Direction::Rear:
            duty = coarseDutyPermille;
            break;
        case Direction::Front:
            if (estimate.frontUsable) {
                const int error = estimate.horizontalPermille;
                const int deadband = mAligned ? exitDeadbandPermille : enterDeadbandPermille;
                opticalAligned = std::abs(error) <= deadband;
                if (mUseYawRate) {
                    // LDR error sets the desired body rate. Gyro feedback can command
                    // either sign, including counter-torque before crossing the target.
                    const int targetMagnitude = std::clamp(
                        (std::abs(error) - deadband) * rateGainCdegPerSecPerPermille,
                        minimumTargetRateCdegPerSec, maximumTargetRateCdegPerSec);
                    const int targetRate = opticalAligned ? 0 : (error > 0 ? targetMagnitude : -targetMagnitude);
                    const auto measuredRate = std::clamp<std::int32_t>(yawRate->rightCdegPerSec, -200000, 200000);
                    const auto rateError = targetRate - measuredRate;
                    settled = opticalAligned && std::abs(rateError) <= settledRateCdegPerSec;
                    if (std::abs(rateError) > settledRateCdegPerSec) {
                        duty = rateError > 0 ? fineDutyPermille : -fineDutyPermille;
                    }
                    decision.state = AutoYawState::Acquiring;
                } else {
                    settled = opticalAligned;
                    if (!opticalAligned) {
                        duty = error > 0 ? fineDutyPermille : -fineDutyPermille;
                    }
                }
            }
            break;
        case Direction::Unknown:
            break;
        }
    }
    mAligned = opticalAligned;
    if (mWaitingSinceMs && driveStartedAtMs) {
        // Count a burst only after the wheel task actually writes nonzero PWM.
        mBurstStartedAtMs = *driveStartedAtMs;
        mWaitingSinceMs.reset();
        ++mBurstsStarted;
    }
    // The wheel can write PWM after the supervisor sampled its current tick.
    const auto driveElapsed = mBurstStartedAtMs ? static_cast<std::int32_t>(nowMs - *mBurstStartedAtMs) : 0;
    const auto driveAge = static_cast<std::uint32_t>(std::max<std::int32_t>(0, driveElapsed));
    if (mBurstStartedAtMs && (!duty || driveAge >= driveWindowMs)) {
        mBurstStartedAtMs.reset();
        mRestStartedAtMs = nowMs;
    }
    if (mWaitingSinceMs && (!duty || nowMs - *mWaitingSinceMs >= powerWaitMs)) {
        mWaitingSinceMs.reset();
        mRestStartedAtMs = nowMs;
    }
    // Dwell requires an uninterrupted sequence of usable frames.
    if (!mLastUsableFrameAtMs || !light::isFresh(nowMs, *mLastUsableFrameAtMs)) {
        mAlignedSinceMs.reset();
        mDisplacedSinceMs.reset();
    }
    if (mAligned || duty || decision.state == AutoYawState::Acquiring) {
        mLastUsableFrameAtMs = nowMs - oldestAge;
    } else {
        mLastUsableFrameAtMs.reset();
    }

    if (settled) {
        mDisplacedSinceMs.reset();
        if (!mAlignedSinceMs) {
            mAlignedSinceMs = nowMs;
        }
        if (nowMs - *mAlignedSinceMs >= alignmentDwellMs) {
            mAwaitingDisplacement = true;
            mBurstsStarted = 0;
            decision.state = AutoYawState::Aligned;
        }
        if (!mUseYawRate) {
            decision.state = AutoYawState::Aligned;
        }
        return decision;
    }
    mAlignedSinceMs.reset();
    if (mAligned || (!duty && decision.state == AutoYawState::Inhibited)) {
        mDisplacedSinceMs.reset();
    }
    if (!mBurstStartedAtMs && mBurstsStarted >= burstLimit) {
        mBudgetExhausted = true;
        return {AutoYawState::BudgetExhausted, {}};
    }
    if (!duty) {
        return decision;
    }
    decision.state = AutoYawState::Acquiring;
    if (mAwaitingDisplacement && !opticalAligned) {
        if (!mDisplacedSinceMs) {
            mDisplacedSinceMs = nowMs;
        }
        if (nowMs - *mDisplacedSinceMs < displacementDwellMs) {
            return decision;
        }
        mAwaitingDisplacement = false;
        mDisplacedSinceMs.reset();
    }
    if (mRestStartedAtMs && nowMs - *mRestStartedAtMs < restMs) {
        return decision;
    }
    mRestStartedAtMs.reset();
    if (!mBurstStartedAtMs && !mWaitingSinceMs) {
        mWaitingSinceMs = nowMs;
    }

    // Identify the pair by its latest timestamp but expire with its oldest sample.
    const auto remainingMs = mBurstStartedAtMs
        ? driveWindowMs - driveAge
        : powerWaitMs - (nowMs - *mWaitingSinceMs);
    const auto validForMs = newestAge + std::min(light::staleMs - oldestAge, remainingMs);
    decision.request = AutoYawRequest{static_cast<std::int16_t>(duty * rightYawDutySign),
        nowMs - newestAge, validForMs, driveWindowMs};
    return decision;
}

AutoPanelControl::AutoPanelControl(const AutoPanelConfig& config) noexcept : mConfig(config) {}

void AutoPanelControl::reset() noexcept {
    mElevationCdeg.reset();
}

std::optional<AutoPanelTargets> AutoPanelControl::step(const light::Sample* sample, std::uint32_t nowMs) noexcept {
    const auto lifetimeMs = std::min(light::staleMs, mConfig.panels.maximumRequestMs);
    if (!sample || nowMs - sample->capturedAtMs >= lifetimeMs ||
        !sample->estimate.valid || !sample->estimate.frontUsable ||
        sample->estimate.coarseDirection != light::Direction::Front ||
        mConfig.maximumElevationCdeg <= 0 || mConfig.elevationCdegPerPermille == 0) {
        return std::nullopt;
    }

    const int limit = mConfig.maximumElevationCdeg;
    const int error = std::clamp<int>(sample->estimate.verticalPermille, -1000, 1000) -
        mConfig.levelErrorPermille;
    const int elevation = std::clamp(error * mConfig.elevationCdegPerPermille, -limit, limit);
    if (!mElevationCdeg || std::abs(elevation - *mElevationCdeg) >= mConfig.targetDeadbandCdeg) {
        mElevationCdeg = static_cast<std::int16_t>(elevation);
    }

    std::array<std::int16_t, 2> angles{};
    for (unsigned i = 0; i < angles.size(); ++i) {
        const auto& limits = mConfig.panels.calibration[i];
        if (limits.minimumAngleCdeg >= limits.maximumAngleCdeg) {
            return std::nullopt;
        }
        angles[i] = static_cast<std::int16_t>(std::clamp<int>(*mElevationCdeg + mConfig.mountingOffsetsCdeg[i],
            limits.minimumAngleCdeg, limits.maximumAngleCdeg));
    }
    return AutoPanelTargets{angles[0], angles[1], sample->capturedAtMs, lifetimeMs};
}
