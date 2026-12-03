#pragma once
#include <cstdint>

class WheelDriver {
public:
    struct Config {
        bool enabled{true}; // command-driven operation; documented active-high nSLEEP mapping
        std::uint16_t maximum_duty_permille{250}; // provisional 25% command ceiling
        std::uint32_t reversal_delay_ms{100}; // provisional, verify on bench
    };
    [[nodiscard]] bool Init(const Config& config) noexcept;
    // Nonblocking register writes. Rejects out-of-range duty or premature reversal.
    // Caller must serialize with permission revocation. No active braking.
    [[nodiscard]] bool SetDrive(std::int16_t duty_permille) noexcept;
    void Disable() noexcept; // bridge disabled; wheel can still coast
private:
    Config config_{};
    bool ready_{};
    bool driving_{};
    int last_sign_{};
    std::uint32_t disabled_at_ms_{};
};
