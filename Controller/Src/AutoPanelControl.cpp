#include "AutoPanelControl.hpp"
#include <algorithm>
#include <cstdlib>

AutoPanelControl::AutoPanelControl(const AutoPanelConfig& config) noexcept : mConfig(config) {}

void AutoPanelControl::reset() noexcept {
    mElevationCdeg.reset();
}

std::optional<AutoPanelTargets> AutoPanelControl::step(const light::Sample* sample, std::uint32_t nowMs) noexcept {
    const auto lifetimeMs = std::min(light::staleMs, mConfig.panels.maximumRequestMs);
    if (!sample || nowMs - sample->capturedAtMs >= lifetimeMs ||
        !sample->estimate.valid || !sample->estimate.frontUsable ||
        sample->estimate.coarseDirection != light::Direction::Front ||
        mConfig.maximumElevationCdeg <= 0 || mConfig.elevationCdegPerPermille == 0) return std::nullopt;

    const int limit = mConfig.maximumElevationCdeg;
    const int error = std::clamp<int>(sample->estimate.verticalPermille, -1000, 1000) -
                      mConfig.levelErrorPermille;
    const int elevation = std::clamp(error * mConfig.elevationCdegPerPermille, -limit, limit);
    if (!mElevationCdeg || std::abs(elevation - *mElevationCdeg) >= mConfig.targetDeadbandCdeg)
        mElevationCdeg = static_cast<std::int16_t>(elevation);

    std::array<std::int16_t, 2> angles{};
    for (unsigned i = 0; i < angles.size(); ++i) {
        const auto& limits = mConfig.panels.calibration[i];
        if (limits.minimumAngleCdeg >= limits.maximumAngleCdeg) return std::nullopt;
        angles[i] = static_cast<std::int16_t>(std::clamp<int>(*mElevationCdeg + mConfig.mountingOffsetsCdeg[i],
                                                          limits.minimumAngleCdeg, limits.maximumAngleCdeg));
    }
    return AutoPanelTargets{angles[0], angles[1], sample->capturedAtMs, lifetimeMs};
}
