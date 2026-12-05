#pragma once
#include <array>
#include <cstdint>

namespace power {
enum class Load : unsigned { Wheel, LeftServo, RightServo, Count };
constexpr unsigned loadCount = static_cast<unsigned>(Load::Count);
enum class Policy : std::uint8_t { Staggered, CurrentBudget };
enum class StartResult : std::uint8_t { Granted, Waiting, Denied };

struct Config {
    static constexpr std::uint32_t supplyRatingMa = 3000;
    // All currents are upper bounds referred to the Waveshare 5 V output.
    // Used only by the optional CurrentBudget policy; not required for staggering.
    std::uint32_t ceilingMa{};                           // must be strictly below 3 A
    std::uint32_t baselineMa{};                          // STM32, sensors, servo holding, regulators, etc.
    std::uint32_t esp32ReservedMa{};                     // always reserved, including autonomous RF bursts
    std::array<std::uint32_t, loadCount> additionalMa{}; // include startup/stall
    std::array<std::uint32_t, loadCount> maximumActivityMs{1000, 1000, 1000};
    bool boundsVerified{};
    Policy policy{Policy::Staggered};
    std::uint32_t interActivityGapMs{100}; // provisional settling gap after output stops
};
enum class Fault : std::uint8_t { None, ActivityTimeout };

struct Status {
    bool configured{};
    bool motionAllowed{};
    Fault fault{};
    std::uint32_t reservedMa{}; // estimate, never a current measurement
    std::uint8_t activeMask{};
    std::uint8_t revokedMask{}; // requires confirmStopped before a new grant
    std::uint32_t deniedRequests{};
    Policy policy{Policy::Staggered};
    bool currentEstimateValid{};
};

// Pure policy. A single owner or external synchronization is required.
class PowerBudget {
public:
    explicit PowerBudget(const Config& config = {}) noexcept;
    void setMotionAllowed(bool allowed) noexcept;
    [[nodiscard]] bool tryStart(Load load, std::uint32_t nowMs) noexcept;
    [[nodiscard]] StartResult requestStart(Load load, std::uint32_t nowMs) noexcept;
    [[nodiscard]] bool canContinue(Load load, std::uint32_t nowMs) noexcept;
    // Call ONLY after output is physically commanded to its verified stopped/holding state.
    void confirmStopped(Load load, std::uint32_t nowMs) noexcept;
    void poll(std::uint32_t nowMs) noexcept;
    // Explicit recovery, with all loads stopped and motion inhibited; no automatic restart.
    [[nodiscard]] bool clearFault() noexcept;
    [[nodiscard]] Status getStatus() const noexcept;

private:
    Config mConfig;
    Status mStatus{};
    std::array<std::uint32_t, loadCount> mStartedMs{};
    bool mSettling{};
    std::uint32_t mStoppedAtMs{};
};
} // namespace power
