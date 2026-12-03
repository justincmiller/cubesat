#pragma once

#include <array>
#include <cstdint>

namespace light {
// ADC rank order. Front channels are upper-left, upper-right, lower-left, lower-right.
enum Channel : unsigned { UL, UR, LL, LR, Left, Right, Rear, Top, ChannelCount };
using Readings = std::array<std::uint16_t, ChannelCount>;
constexpr std::uint8_t requiredChannels = 0x7f;
constexpr std::uint32_t staleMs = 60;
constexpr bool isFresh(std::uint32_t now, std::uint32_t timestamp) noexcept {
    return now - timestamp < staleMs;
}
enum class Direction : std::uint8_t { Unknown, Front, Left, Right, Rear };
struct RawLightFrame {
    Readings counts{};
    std::uint8_t presentMask{requiredChannels};
};
struct LightCalibration {
    std::array<std::int16_t, ChannelCount> offsetCounts{};
    std::array<std::uint16_t, ChannelCount> gainQ12{4096,4096,4096,4096,4096,4096,4096,4096};
    // Provisional bench thresholds, not measured acceptance criteria.
    std::uint16_t minimumLightCounts{100};
};
struct LightEstimate {
    Readings calibrated{};
    std::int16_t horizontalPermille{}; // positive towards right
    std::int16_t verticalPermille{};   // positive towards upper sensors
    Direction coarseDirection{Direction::Unknown};
    bool valid{};                     // complete required ADC frame
    bool frontUsable{};              // sufficient front illumination
};
class LightProcessor {
public:
    explicit LightProcessor(const LightCalibration& calibration = {}) noexcept;
    void reset() noexcept;
    [[nodiscard]] LightEstimate process(const RawLightFrame& frame) noexcept;
private:
    LightCalibration mCalibration;
    Readings mFiltered{};
    std::uint8_t mInitializedMask{};
};
} // namespace light
