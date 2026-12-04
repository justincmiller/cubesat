#include "WheelControl.hpp"
#include <algorithm>
#include <cstdlib>

namespace wheel {
WheelControl::WheelControl(const Config& config, bool hardwareReady) noexcept : mConfig(config) {
    mStatus.hardwareReady = hardwareReady && config.driver.maximumDutyPermille > 0 &&
        config.driver.maximumDutyPermille <= 1000 && config.rampStepPermille > 0 &&
        config.rampStepPermille <= 1000 && config.maximumRequestMs > 0 &&
        config.maximumRequestMs <= 0x7fffffffU && config.driver.reversalDelayMs > 0 &&
        config.driver.reversalDelayMs <= 0x7fffffffU;
}
bool WheelControl::setPermission(bool enabled, std::uint32_t generation) noexcept {
    if (mEnabled == enabled && mStatus.modeGeneration == generation) return false;
    mEnabled = enabled;
    mStatus.modeGeneration = generation;
    mStatus.driveStartedAtMs.reset();
    discard();
    return true;
}
bool WheelControl::validate(const Request& request, std::uint32_t now) const noexcept {
    return mEnabled && mStatus.hardwareReady && mStatus.fault == Fault::None &&
        request.modeGeneration == mStatus.modeGeneration && request.validForMs > 0 &&
        request.validForMs <= mConfig.maximumRequestMs &&
        now - request.issuedAtMs < request.validForMs &&
        std::abs(static_cast<int>(request.targetDutyPermille)) <= mConfig.driver.maximumDutyPermille;
}
bool WheelControl::submit(const Request& request, std::uint32_t now) noexcept {
    if (!validate(request, now)) return false;
    // An old/repeated frame must not replace a newer command or renew its lifetime.
    if (mRequest) {
        const auto age = now - request.issuedAtMs;
        const auto previousAge = now - mRequest->issuedAtMs;
        if (age > previousAge || (age == previousAge && request.targetDutyPermille != 0)) return false;
    }
    mRequest = request;
    mStatus.commandExpired = false;
    mStatus.powerDenied = false;
    return true;
}
std::int16_t WheelControl::advance(std::uint32_t now) noexcept {
    if (!mEnabled || !mStatus.hardwareReady || mStatus.fault != Fault::None || !mRequest) return 0;
    if (now - mRequest->issuedAtMs >= mRequest->validForMs ||
        (mRequest->maximumDriveMs && mStatus.driveStartedAtMs &&
         now - *mStatus.driveStartedAtMs >= mRequest->maximumDriveMs)) {
        discard(); mStatus.commandExpired = true; return 0;
    }
    int target = mRequest->targetDutyPermille;
    if (target == 0) return 0; // explicit stop bypasses ramp
    const int sign = target > 0 ? 1 : -1;
    if (mLastSign != 0 && sign != mLastSign) {
        if (mStatus.appliedDutyPermille != 0) target = 0;
        else if (now - mZeroSince < mConfig.driver.reversalDelayMs) return 0;
    }
    const int current = mStatus.appliedDutyPermille;
    const int step = mConfig.rampStepPermille;
    return static_cast<std::int16_t>(current + std::clamp(target - current, -step, step));
}
void WheelControl::applied(std::int16_t duty, std::uint32_t now) noexcept {
    if (duty == 0 && mStatus.appliedDutyPermille != 0) mZeroSince = now;
    if (duty != 0) {
        mLastSign = duty > 0 ? 1 : -1;
        if (!mStatus.driveStartedAtMs) mStatus.driveStartedAtMs = now;
    }
    mStatus.appliedDutyPermille = duty;
    mStatus.state = mStatus.fault != Fault::None ? State::Fault :
        (!mEnabled || !mStatus.hardwareReady ? State::Disabled : (duty == 0 ? State::Ready : State::Driving));
}
void WheelControl::discard() noexcept { mRequest.reset(); mStatus.waitingForPower = false; }
void WheelControl::latchFault(Fault fault) noexcept { discard(); mStatus.fault = fault; mStatus.state = State::Fault; }
bool WheelControl::clearFault() noexcept {
    if (mEnabled || mStatus.appliedDutyPermille != 0) return false;
    mStatus.fault = Fault::None; mStatus.state = State::Disabled;
    mStatus.powerDenied = false; mStatus.commandExpired = false; discard(); return true;
}
}
