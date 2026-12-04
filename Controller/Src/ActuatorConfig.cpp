#include "Actuators.hpp"

namespace actuators {
AutoPanelConfig calibratedAutoPanelConfig(const panels::Config& panels) noexcept {
    // PROVISIONAL: +/-15 degrees, +/-2-degree retarget threshold.
    return {0, 3, 1500, 200, {0, 0}, panels};
}

Config calibratedConfig() noexcept {
    Config config{};
    // PROVISIONAL: replace with bench measurements and evidence in docs/project.md.
    config.wheel.driver = {true, static_cast<std::uint16_t>(cubeSatLink::manualYawLimitPermille), 100};
    config.wheel.rampStepPermille = 200;
    config.wheel.maximumRequestMs = cubeSatLink::manualCommandTimeoutMs;
    config.wheel.rampDownStepPermille = 10;
    config.panels.calibration = {panels::Calibration{-9000, 9000, 500, 1500, 2500, false},
                                 panels::Calibration{-9000, 9000, 500, 1500, 2500, true}};
    config.panels.rampStepCdeg = 1000;
    config.panels.settlingMs = 200;
    config.panels.maximumRequestMs = cubeSatLink::manualCommandTimeoutMs;
    config.power.policy = power::Policy::Staggered;
    config.power.interActivityGapMs = 100;
    config.power.maximumActivityMs = {cubeSatLink::manualCommandTimeoutMs + 2500U, 1500, 1500};
    return config;
}
}
