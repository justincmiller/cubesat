#pragma once
#include "wheel_task.h"
#include <optional>

namespace wheel {
// Pure command lifetime, ramp and reversal policy; caller owns synchronization.
class WheelControl {
public:
    WheelControl(const Config& config, bool hardwareReady) noexcept;
    [[nodiscard]] bool setPermission(bool enabled, std::uint32_t generation) noexcept;
    [[nodiscard]] bool validate(const Request& request, std::uint32_t now) const noexcept;
    [[nodiscard]] bool submit(const Request& request, std::uint32_t now) noexcept;
    [[nodiscard]] std::int16_t advance(std::uint32_t now) noexcept;
    void applied(std::int16_t duty, std::uint32_t now) noexcept;
    void discard() noexcept;
    void latchFault(Fault fault) noexcept;
    [[nodiscard]] bool clearFault() noexcept;

    [[nodiscard]] bool enabled() const noexcept { return mEnabled; }
    [[nodiscard]] Status getStatus() const noexcept { return mStatus; }
    void setWaitingForPower(bool waiting) noexcept { mStatus.waitingForPower = waiting; }
    void setPowerDenied(bool denied) noexcept { mStatus.powerDenied = denied; }

private:
    Config mConfig;
    Status mStatus{};
    bool mEnabled{};
    std::optional<Request> mRequest{};
    int mLastSign{};
    std::uint32_t mZeroSince{};
    bool mSoftStopActive{false};
};
} // namespace wheel
