#pragma once
#include "PanelControl.hpp"

class PanelDriver {
public:
    [[nodiscard]] bool init(const panels::Config& config) noexcept;
    [[nodiscard]] bool setPosition(panels::Panel panel, std::int16_t angleCdeg) noexcept;
    void disable() noexcept;
private:
    panels::Config mConfig{};
    bool mReady{};
};
