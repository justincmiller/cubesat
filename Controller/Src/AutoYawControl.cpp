#include "AutoYawControl.hpp"
#include <algorithm>
#include <cstdlib>

namespace {
// Bench-tuned parameters (motor breakaway ~700 permille). Verify that positive duty yaws the body right.
constexpr int rightDutySign = 1;
constexpr int coarseDutyPermille = 850;
constexpr int fineDutyPermille = 750;
constexpr int enterDeadbandPermille = 50;
constexpr int exitDeadbandPermille = 80;
constexpr std::uint32_t burstMs = 300;
constexpr std::uint32_t powerWaitMs = 500;
constexpr std::uint32_t restMs = 200;
constexpr unsigned burstLimit = 5;
constexpr std::uint32_t alignmentDwellMs = 300;
constexpr std::uint32_t displacementDwellMs = 200;
}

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
                                    std::optional<std::uint32_t> driveStartedAtMs) noexcept {
    using light::Direction;
    if (mBudgetExhausted) return {AutoYawState::BudgetExhausted, {}};
    AutoYawDecision decision;
    int duty = 0;
    if (input && light::isFresh(nowMs, input->capturedAtMs) && input->estimate.valid) {
        const auto& estimate = input->estimate;
        switch (estimate.coarseDirection) {
        case Direction::Left: duty = -coarseDutyPermille; break;
        case Direction::Right:
        case Direction::Rear: duty = coarseDutyPermille; break;
        case Direction::Front:
            if (estimate.frontUsable) {
                const int error = estimate.horizontalPermille;
                const int deadband = mAligned ? exitDeadbandPermille : enterDeadbandPermille;
                if (std::abs(error) <= deadband) decision.state = AutoYawState::Aligned;
                else duty = error > 0 ? fineDutyPermille : -fineDutyPermille;
            }
            break;
        case Direction::Unknown: break;
        }
    }
    mAligned = decision.state == AutoYawState::Aligned;
    if (mWaitingSinceMs && driveStartedAtMs) {
        mBurstStartedAtMs = *driveStartedAtMs;
        mWaitingSinceMs.reset();
        ++mBurstsStarted;
    }
    // The wheel can write PWM after the supervisor sampled its current tick.
    const auto driveElapsed = mBurstStartedAtMs ? static_cast<std::int32_t>(nowMs - *mBurstStartedAtMs) : 0;
    const auto driveAge = static_cast<std::uint32_t>(std::max<std::int32_t>(0, driveElapsed));
    if (mBurstStartedAtMs && (!duty || driveAge >= burstMs)) {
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
    if (mAligned || duty) mLastUsableFrameAtMs = input->capturedAtMs;
    else mLastUsableFrameAtMs.reset();

    if (mAligned) {
        mDisplacedSinceMs.reset();
        if (!mAlignedSinceMs) mAlignedSinceMs = nowMs;
        if (nowMs - *mAlignedSinceMs >= alignmentDwellMs) {
            mAwaitingDisplacement = true;
            mBurstsStarted = 0;
        }
        return decision;
    }
    mAlignedSinceMs.reset();
    if (!duty) mDisplacedSinceMs.reset();
    if (!mBurstStartedAtMs && mBurstsStarted >= burstLimit) {
        mBudgetExhausted = true;
        return {AutoYawState::BudgetExhausted, {}};
    }
    if (!duty) return decision;
    decision.state = AutoYawState::Acquiring;
    if (mAwaitingDisplacement) {
        if (!mDisplacedSinceMs) mDisplacedSinceMs = nowMs;
        if (nowMs - *mDisplacedSinceMs < displacementDwellMs) return decision;
        mAwaitingDisplacement = false;
        mDisplacedSinceMs.reset();
    }
    if (mRestStartedAtMs && nowMs - *mRestStartedAtMs < restMs) return decision;
    mRestStartedAtMs.reset();
    if (!mBurstStartedAtMs && !mWaitingSinceMs) mWaitingSinceMs = nowMs;

    // Bound even queued requests by the original scan and current phase deadline.
    const auto age = nowMs - input->capturedAtMs;
    const auto remainingMs = mBurstStartedAtMs ? burstMs - driveAge : powerWaitMs - (nowMs - *mWaitingSinceMs);
    decision.request = AutoYawRequest{static_cast<std::int16_t>(duty * rightDutySign),
                                      input->capturedAtMs,
                                      std::min(light::staleMs, remainingMs + age), burstMs};
    return decision;
}
