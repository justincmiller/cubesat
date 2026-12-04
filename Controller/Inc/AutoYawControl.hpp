#pragma once

#include "light_detection.h"
#include <optional>

enum class AutoYawState : std::uint8_t { Inactive, Inhibited, Acquiring, Aligned, BudgetExhausted };

struct AutoYawRequest {
    std::int16_t dutyPermille;
    std::uint32_t issuedAtMs;
    std::uint32_t validForMs;
    std::uint32_t maximumDriveMs;
};

struct AutoYawDecision {
    AutoYawState state{AutoYawState::Inhibited};
    std::optional<AutoYawRequest> request;
};

struct YawRateSample {
    std::uint32_t capturedAtMs;
    std::int32_t rightCdegPerSec;
};

// Provisional mapping, verify on the assembled body.
inline constexpr int rightYawDutySign = 1;

// A decision without a request cancels wheel drive. All times use the HAL clock.
class AutoYawControl {
public:
    explicit AutoYawControl(bool useYawRate = false) noexcept : mUseYawRate(useYawRate) {}
    void reset() noexcept;
    [[nodiscard]] AutoYawDecision step(const light::Sample* input, std::uint32_t nowMs,
                                       std::optional<std::uint32_t> driveStartedAtMs,
                                       const YawRateSample* yawRate = nullptr) noexcept;

private:
    bool mUseYawRate;
    std::optional<std::uint32_t> mBurstStartedAtMs;
    std::optional<std::uint32_t> mWaitingSinceMs;
    std::optional<std::uint32_t> mRestStartedAtMs;
    std::optional<std::uint32_t> mLastUsableFrameAtMs;
    std::optional<std::uint32_t> mAlignedSinceMs;
    std::optional<std::uint32_t> mDisplacedSinceMs;
    unsigned mBurstsStarted{};
    bool mAligned{};
    bool mAwaitingDisplacement{};
    bool mBudgetExhausted{};
};
