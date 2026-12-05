#pragma once
#include <cstdint>

class WheelDriver {
public:
    struct Config {
        bool enabled{true};                     // command-driven operation; documented active-high nSLEEP mapping
        std::uint16_t maximumDutyPermille{250}; // provisional 25% command ceiling
        std::uint32_t reversalDelayMs{100};     // provisional, verify on bench
    };

    [[nodiscard]] bool init(const Config& config) noexcept;
    // Nonblocking register writes. Rejects out-of-range duty or premature reversal.
    // Caller must serialize with permission revocation. No active braking.
    [[nodiscard]] bool setDrive(std::int16_t dutyPermille) noexcept;
    void disable() noexcept; // bridge disabled; wheel can still coast
private:
    Config mConfig{};
    bool mReady{};
    bool mDriving{};
    int mLastSign{};
    std::uint32_t mDisabledAtMs{};
};
