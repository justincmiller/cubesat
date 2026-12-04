#pragma once
#include "PanelControl.hpp"

class PanelDriver {
public:
    [[nodiscard]] bool init(const panels::Config& config) noexcept;
    [[nodiscard]] bool setPosition(panels::Panel panel, std::int16_t angleCdeg) noexcept;
    [[nodiscard]] bool setContinuousDrive(panels::Panel panel, std::int8_t direction) noexcept;
    void disableChannel(panels::Panel panel) noexcept;
    void disable() noexcept;
private:
    void writePulse(unsigned i, std::uint16_t pulse) noexcept;
    panels::Config mConfig{};
    bool mReady{};
};
