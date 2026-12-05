#pragma once
#include "LightProcessor.hpp"

namespace light {
struct Sample {
    std::uint32_t capturedAtMs{}; // scan start on HAL clock (conservative freshness)
    std::uint32_t sequence{};
    RawLightFrame raw{};
    LightEstimate estimate{};
};

void init();                 // once, before scheduler startup
void setActive(bool active); // controller task only; repeated values are harmless
// Nonblocking copy. Clears output on inactive, invalid or stale data.
[[nodiscard]] bool readLatest(Sample& sample);
} // namespace light
