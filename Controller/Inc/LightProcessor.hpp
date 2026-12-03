#pragma once

#include <array>
#include <cstdint>

namespace light {
// ADC rank order. Front channels are upper-left, upper-right, lower-left, lower-right.
enum Channel : unsigned { UL, UR, LL, LR, Left, Right, Rear, Top, ChannelCount };
using Readings = std::array<std::uint16_t, ChannelCount>;
constexpr std::uint8_t kRequiredChannels = 0x7f;
constexpr std::uint32_t kStaleMs = 60;
constexpr bool IsFresh(std::uint32_t now, std::uint32_t timestamp) noexcept {
    return now - timestamp < kStaleMs;
}
enum class Direction : std::uint8_t { Unknown, Front, Left, Right, Rear };
struct RawLightFrame {
    Readings counts{};
    std::uint8_t present_mask{kRequiredChannels};
};
struct LightCalibration {
    std::array<std::int16_t, ChannelCount> offset_counts{};
    std::array<std::uint16_t, ChannelCount> gain_q12{4096,4096,4096,4096,4096,4096,4096,4096};
    // Provisional bench thresholds, not measured acceptance criteria.
    std::uint16_t minimum_light_counts{100};
};
struct LightEstimate {
    Readings calibrated{};
    std::int16_t horizontal_permille{}; // positive towards right
    std::int16_t vertical_permille{};   // positive towards upper sensors
    Direction coarse_direction{Direction::Unknown};
    bool valid{};                     // complete required ADC frame
    bool front_usable{};              // sufficient front illumination
};
class LightProcessor {
public:
    explicit LightProcessor(const LightCalibration& calibration = {}) noexcept;
    void Reset() noexcept;
    [[nodiscard]] LightEstimate Process(const RawLightFrame& frame) noexcept;
private:
    LightCalibration calibration_;
    Readings filtered_{};
    std::uint8_t initialized_mask_{};
};
} // namespace light
