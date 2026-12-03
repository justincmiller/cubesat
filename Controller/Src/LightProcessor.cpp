#include "LightProcessor.hpp"
#include <algorithm>

namespace light {
LightProcessor::LightProcessor(const LightCalibration& calibration) noexcept : calibration_(calibration) {}
void LightProcessor::Reset() noexcept { filtered_ = {}; initialized_mask_ = 0; }
LightEstimate LightProcessor::Process(const RawLightFrame& frame) noexcept {
    LightEstimate result{};
    if ((frame.present_mask & kRequiredChannels) != kRequiredChannels) {
        Reset();
        return result;
    }
    for (unsigned i = 0; i < ChannelCount; ++i) {
        if (!(frame.present_mask & (1U << i))) { initialized_mask_ &= ~(1U << i); continue; }
        if (frame.counts[i] > 4095) { Reset(); return {}; }
        const auto corrected = std::max(0, static_cast<int>(frame.counts[i]) - calibration_.offset_counts[i]);
        const auto scaled = std::min<std::uint32_t>(4095U, static_cast<std::uint32_t>(corrected) * calibration_.gain_q12[i] / 4096U);
        // Quarter-step low-pass filter, seeded from the first valid reading.
        filtered_[i] = static_cast<std::uint16_t>((initialized_mask_ & (1U << i)) ?
                                                (3U * filtered_[i] + scaled + 2U) / 4U : scaled);
        initialized_mask_ |= 1U << i;
        result.calibrated[i] = filtered_[i];
    }
    result.valid = true;
    const auto& c = result.calibrated;
    const int left = c[UL] + c[LL], right = c[UR] + c[LR];
    const int upper = c[UL] + c[UR], lower = c[LL] + c[LR];
    const int sum = left + right;
    result.front_usable = sum > 0 && sum >= 4 * calibration_.minimum_light_counts;
    if (result.front_usable) {
        result.horizontal_permille = static_cast<std::int16_t>(1000 * (right - left) / sum);
        result.vertical_permille = static_cast<std::int16_t>(1000 * (upper - lower) / sum);
    }
    // Compare averages so the four front sensors do not outweigh a single coarse sensor.
    const std::array<unsigned, 4> strengths{static_cast<unsigned>(sum / 4), c[Left], c[Right], c[Rear]};
    const std::array<Direction, 4> directions{Direction::Front, Direction::Left, Direction::Right, Direction::Rear};
    const auto strongest = std::max_element(strengths.begin(), strengths.end());
    if (*strongest > 0 && *strongest >= calibration_.minimum_light_counts)
        result.coarse_direction = directions[strongest - strengths.begin()];
    return result;
}
} // namespace light

