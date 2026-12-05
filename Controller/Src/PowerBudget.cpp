#include "PowerBudget.hpp"

namespace power {
PowerBudget::PowerBudget(const Config& config) noexcept : mConfig(config) {
    mStatus.policy = config.policy;
    mStatus.configured = config.policy == Policy::Staggered || config.policy == Policy::CurrentBudget;
    for (unsigned i = 0; i < loadCount; ++i) {
        if (config.maximumActivityMs[i] == 0 || config.maximumActivityMs[i] > 0x7fffffffU) {
            mStatus.configured = false;
        }
    }
    if (config.interActivityGapMs > 0x7fffffffU) {
        mStatus.configured = false;
    }
    if (config.policy == Policy::CurrentBudget) {
        const std::uint64_t standing = static_cast<std::uint64_t>(config.baselineMa) + config.esp32ReservedMa;
        mStatus.configured = mStatus.configured && config.boundsVerified && config.ceilingMa > 0 &&
            config.ceilingMa < Config::supplyRatingMa && config.baselineMa > 0 &&
            config.esp32ReservedMa > 0 && standing < config.ceilingMa;
        for (auto current : config.additionalMa) {
            if (current == 0) {
                mStatus.configured = false;
            }
        }
        mStatus.currentEstimateValid = mStatus.configured;
        mStatus.reservedMa = mStatus.configured ? static_cast<std::uint32_t>(standing) : 0;
    }
}

void PowerBudget::setMotionAllowed(bool allowed) noexcept {
    mStatus.motionAllowed = allowed;
    if (!allowed) {
        // Re-enabling permission cannot restore a revoked reservation.
        mStatus.revokedMask |= mStatus.activeMask;
    }
}

bool PowerBudget::tryStart(Load load, std::uint32_t nowMs) noexcept {
    return requestStart(load, nowMs) == StartResult::Granted;
}

StartResult PowerBudget::requestStart(Load load, std::uint32_t nowMs) noexcept {
    poll(nowMs);
    const auto i = static_cast<unsigned>(load);
    if (i >= loadCount || !mStatus.configured || !mStatus.motionAllowed || mStatus.fault != Fault::None ||
        (mStatus.activeMask & (1U << i))) {
        ++mStatus.deniedRequests;
        return StartResult::Denied;
    }
    if (mConfig.policy == Policy::Staggered) {
        if (mStatus.activeMask != 0 || mSettling) {
            return StartResult::Waiting;
        }
    } else if (static_cast<std::uint64_t>(mStatus.reservedMa) + mConfig.additionalMa[i] > mConfig.ceilingMa) {
        // A load that cannot fit by itself must not wait forever for other loads.
        const std::uint64_t alone = static_cast<std::uint64_t>(mConfig.baselineMa) +
            mConfig.esp32ReservedMa + mConfig.additionalMa[i];
        if (alone > mConfig.ceilingMa) {
            ++mStatus.deniedRequests;
            return StartResult::Denied;
        }
        return StartResult::Waiting;
    }
    mStatus.activeMask |= 1U << i;
    if (mStatus.currentEstimateValid) {
        mStatus.reservedMa += mConfig.additionalMa[i];
    }
    mStartedMs[i] = nowMs;
    return StartResult::Granted;
}

bool PowerBudget::canContinue(Load load, std::uint32_t nowMs) noexcept {
    poll(nowMs);
    const auto i = static_cast<unsigned>(load);
    return i < loadCount && mStatus.configured && mStatus.motionAllowed && mStatus.fault == Fault::None &&
        (mStatus.activeMask & (1U << i)) && !(mStatus.revokedMask & (1U << i));
}

void PowerBudget::confirmStopped(Load load, std::uint32_t nowMs) noexcept {
    const auto i = static_cast<unsigned>(load);
    if (i < loadCount && (mStatus.activeMask & (1U << i))) {
        mStatus.activeMask &= ~(1U << i);
        mStatus.revokedMask &= ~(1U << i);
        if (mStatus.currentEstimateValid) {
            mStatus.reservedMa -= mConfig.additionalMa[i];
        }
        if (mConfig.policy == Policy::Staggered) {
            mSettling = true;
            mStoppedAtMs = nowMs;
        }
    }
}

void PowerBudget::poll(std::uint32_t nowMs) noexcept {
    if (mSettling && nowMs - mStoppedAtMs >= mConfig.interActivityGapMs) {
        mSettling = false;
    }
    for (unsigned i = 0; i < loadCount; ++i) {
        if ((mStatus.activeMask & (1U << i)) && nowMs - mStartedMs[i] >= mConfig.maximumActivityMs[i]) {
            mStatus.fault = Fault::ActivityTimeout;
        }
    }
    // Keep reservations until the driver confirms stopping; timeout does not prove the load stopped.
}

bool PowerBudget::clearFault() noexcept {
    if (mStatus.motionAllowed || mStatus.activeMask != 0) {
        return false;
    }
    mStatus.fault = Fault::None;
    return true;
}

Status PowerBudget::getStatus() const noexcept {
    return mStatus;
}
} // namespace power
