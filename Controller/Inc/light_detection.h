#pragma once
#include "LightProcessor.hpp"

namespace light {
struct Sample {
    std::uint32_t captured_at_ms{}; // scan start on HAL clock (conservative freshness)
    std::uint32_t sequence{};
    RawLightFrame raw{};
    LightEstimate estimate{};
};
void Init(); // once, before scheduler startup
void SetActive(bool active); // controller task only; repeated values are harmless
// Nonblocking copy. Clears output on inactive, invalid or stale data.
[[nodiscard]] bool ReadLatest(Sample& sample);
}
