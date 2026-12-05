#include "LightProcessor.hpp"
#include <algorithm>

namespace light {
LightProcessor::LightProcessor(const LightCalibration& calibration) noexcept : mCalibration(calibration) {}

void LightProcessor::reset() noexcept {
    mFiltered = {};
    mInitializedMask = 0;
}

LightEstimate LightProcessor::process(const RawLightFrame& frame) noexcept {
    LightEstimate result{};
    if ((frame.presentMask & requiredChannels) != requiredChannels) {
        reset();
        return result;
    }
    for (unsigned i = 0; i < ChannelCount; ++i) {
        if (!(frame.presentMask & (1U << i))) {
            // Seed the filter from a new reading if this channel returns.
            mInitializedMask &= ~(1U << i);
            continue;
        }
        if (frame.counts[i] > 4095) {
            reset();
            return {};
        }
        const auto corrected = std::max(0, static_cast<int>(frame.counts[i]) - mCalibration.offsetCounts[i]);
        const auto scaled = std::min<std::uint32_t>(
            4095U, static_cast<std::uint32_t>(corrected) * mCalibration.gainQ12[i] / 4096U);
        // Quarter-step low-pass filter, seeded from the first valid reading.
        mFiltered[i] = static_cast<std::uint16_t>(
            (mInitializedMask & (1U << i)) ? (3U * mFiltered[i] + scaled + 2U) / 4U : scaled);
        mInitializedMask |= 1U << i;
        result.calibrated[i] = mFiltered[i];
    }
    result.valid = true;
    const auto& counts = result.calibrated;
    const int left = counts[UL] + counts[LL];
    const int right = counts[UR] + counts[LR];
    const int upper = counts[UL] + counts[UR];
    const int lower = counts[LL] + counts[LR];
    const int sum = left + right;
    result.frontUsable = sum > 0 && sum >= 4 * mCalibration.minimumLightCounts;
    if (result.frontUsable) {
        result.horizontalPermille = static_cast<std::int16_t>(1000 * (right - left) / sum);
        result.verticalPermille = static_cast<std::int16_t>(1000 * (upper - lower) / sum);
    }
    // Compare averages so the four front sensors do not outweigh a single coarse sensor.
    const std::array<unsigned, 4> strengths{
        static_cast<unsigned>(sum / 4), counts[Left], counts[Right], counts[Rear]
    };
    const std::array<Direction, 4> directions{Direction::Front, Direction::Left, Direction::Right, Direction::Rear};
    const auto strongest = std::max_element(strengths.begin(), strengths.end());
    if (*strongest > 0 && *strongest >= mCalibration.minimumLightCounts) {
        result.coarseDirection = directions[strongest - strengths.begin()];
    }
    return result;
}
} // namespace light
