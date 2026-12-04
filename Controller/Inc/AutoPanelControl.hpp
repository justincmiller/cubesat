#pragma once

#include "light_detection.h"
#include "PanelControl.hpp"

struct AutoPanelConfig {
    std::int16_t levelErrorPermille{};
    std::int16_t elevationCdegPerPermille{};
    std::int16_t maximumElevationCdeg{};
    std::uint16_t targetDeadbandCdeg{};
    std::array<std::int16_t, 2> mountingOffsetsCdeg{};
    panels::Config panels;
};

struct AutoPanelTargets {
    std::int16_t leftAngleCdeg;
    std::int16_t rightAngleCdeg;
    std::uint32_t capturedAtMs;
    std::uint32_t validForMs;
};

class AutoPanelControl {
public:
    explicit AutoPanelControl(const AutoPanelConfig& config) noexcept;
    void reset() noexcept;
    [[nodiscard]] std::optional<AutoPanelTargets> step(const light::Sample* sample, std::uint32_t nowMs) noexcept;

private:
    AutoPanelConfig mConfig;
    std::optional<std::int16_t> mElevationCdeg;
};
