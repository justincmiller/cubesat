#pragma once
#include <array>
#include <cstdint>
#include <optional>

namespace panels {
enum class Panel : std::uint8_t { Left, Right };
enum class Mode : std::uint8_t { Positional, Continuous };
enum class State : std::uint8_t { Disabled, Ready, Waiting, Moving, Holding, Fault };
enum class Fault : std::uint8_t { None, Emergency, Driver, Power };
struct Calibration {
    // Provisional geometry: neutral = 1500 us, +/-45 degrees = 1000/2000 us.
    std::int16_t minimumAngleCdeg{-4500};
    std::int16_t maximumAngleCdeg{4500};
    std::uint16_t minimumPulseUs{1000};
    std::uint16_t neutralPulseUs{1500};
    std::uint16_t maximumPulseUs{2000};
    bool reversed{};
    Mode mode{Mode::Positional};
    std::uint16_t positiveDrivePulseUs{1600};
    std::uint16_t negativeDrivePulseUs{1400};
    std::uint16_t positiveRateCdegPerSec{9000};
    std::uint16_t negativeRateCdegPerSec{9000};
};
struct Config {
    std::array<Calibration, 2> calibration{Calibration{}, Calibration{-4500, 4500, 1000, 1500, 2000, true}};
    std::uint16_t rampStepCdeg{200}; // per 20 ms cycle, provisional
    std::uint32_t settlingMs{200}; // after final PWM change; not measured arrival
    std::uint32_t maximumRequestMs{500};
};
struct Request {
    Panel panel{};
    std::int16_t targetAngleCdeg{};
    std::uint32_t issuedAtMs{}; // HAL milliseconds, original command decode or sensor capture time
    std::uint32_t validForMs{};
    std::uint32_t modeGeneration{};
};
struct Status {
    State state{State::Disabled};
    Fault fault{Fault::None};
    std::int16_t targetAngleCdeg{};
    std::int16_t commandedAngleCdeg{};
    bool outputActive{}; // PWM commanded, not measured motion/position
    bool commandExpired{};
    bool powerDenied{};
    bool hardwareReady{};
    std::uint32_t modeGeneration{};
};
[[nodiscard]] bool validConfig(const Config& config) noexcept;
[[nodiscard]] std::uint16_t pulseForAngle(const Calibration& calibration, std::int16_t angle) noexcept;
[[nodiscard]] std::uint16_t pulseForContinuousDrive(const Calibration& calibration, std::int8_t direction) noexcept;

// Pure per-channel command/ramp logic. External synchronization is required.
class PanelControl {
public:
    PanelControl(Panel panel = Panel::Left, const Config& config = {}, bool ready = false) noexcept;
    [[nodiscard]] bool submit(const Request& request, std::uint32_t nowMs) noexcept;
    void setPermission(bool enabled, std::uint32_t generation) noexcept;
    void update(std::uint32_t nowMs) noexcept;
    [[nodiscard]] std::optional<std::int16_t> nextAngle() const noexcept;
    void applied(std::int16_t angle, std::uint32_t nowMs) noexcept;
    [[nodiscard]] bool settled(std::uint32_t nowMs) const noexcept;
    void cancel() noexcept;
    void setState(State state) noexcept;
    void denyPower() noexcept;
    void latchFault(Fault fault) noexcept;
    [[nodiscard]] bool clearFault() noexcept;
    [[nodiscard]] bool canClearFault() const noexcept;
    [[nodiscard]] bool enabled() const noexcept;
    [[nodiscard]] bool isContinuous() const noexcept;
    [[nodiscard]] bool isDriving() const noexcept { return mDriveDirection != 0; }
    [[nodiscard]] std::optional<std::int8_t> nextContinuousDrive() const noexcept;
    void appliedContinuousDrive(std::int8_t direction, std::uint32_t nowMs) noexcept;
    void outputDisabled() noexcept;
    [[nodiscard]] Status getStatus() const noexcept { return mStatus; }
private:
    Panel mPanel;
    Config mConfig;
    Status mStatus{};
    bool mPermitted{};
    std::optional<Request> mRequest;
    std::optional<std::uint32_t> mLastIssued;
    std::uint32_t mChangedAtMs{};
    std::int8_t mDriveDirection{0};
    std::uint32_t mDriveUpdatedAtMs{0};
    std::uint64_t mDriveResidual{0};
    bool mSettlingStop{false};
};
}
