#include "Actuators.hpp"

namespace actuators {
Config calibratedConfig() noexcept {
    Config config{};
    // PROVISIONAL: replace with bench measurements and evidence in docs/project.md.
    config.wheel.driver = {true, 250, 100};
    config.wheel.rampStepPermille = 50;
    config.wheel.maximumRequestMs = 500;
    config.panels.calibration = {panels::Calibration{-4500, 4500, 1000, 1500, 2000, false},
                                panels::Calibration{-4500, 4500, 1000, 1500, 2000, true}};
    config.panels.rampStepCdeg = 200;
    config.panels.settlingMs = 200;
    config.panels.maximumRequestMs = 500;
    config.power.policy = power::Policy::Staggered;
    config.power.interActivityGapMs = 100;
    config.power.maximumActivityMs = {1000, 1000, 1000};
    return config;
}
}
