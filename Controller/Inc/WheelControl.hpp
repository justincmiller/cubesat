#pragma once
#include "wheel_task.h"
#include <optional>

namespace wheel {
// Pure command lifetime, ramp and reversal policy; caller owns synchronization.
class WheelControl {
public:
    WheelControl(const Config& config, bool hardware_ready) noexcept;
    [[nodiscard]] bool SetPermission(bool enabled, std::uint32_t generation) noexcept;
    [[nodiscard]] bool Validate(const Request& request, std::uint32_t now) const noexcept;
    [[nodiscard]] bool Submit(const Request& request, std::uint32_t now) noexcept;
    [[nodiscard]] std::int16_t Advance(std::uint32_t now) noexcept;
    void Applied(std::int16_t duty, std::uint32_t now) noexcept;
    void Discard() noexcept;
    void LatchFault(Fault fault) noexcept;
    [[nodiscard]] bool ClearFault() noexcept;
    [[nodiscard]] bool Enabled() const noexcept { return enabled_; }
    [[nodiscard]] Status GetStatus() const noexcept { return status_; }
    void SetWaitingForPower(bool waiting) noexcept { status_.waiting_for_power = waiting; }
    void SetPowerDenied(bool denied) noexcept { status_.power_denied = denied; }
private:
    Config config_;
    Status status_{};
    bool enabled_{};
    std::optional<Request> request_{};
    int last_sign_{};
    std::uint32_t zero_since_{};
};
}
