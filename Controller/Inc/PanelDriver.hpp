#pragma once
#include "PanelControl.hpp"

class PanelDriver {
public:
    [[nodiscard]] bool init(const panels::Config& config) noexcept;
    // The panel task holds the permission critical section while writing the pulse.
    [[nodiscard]] bool setPosition(panels::Panel panel, std::int16_t angleCdeg) noexcept;
    void disable() noexcept;

private:
    panels::Config mConfig{};
    bool mReady{};
};
