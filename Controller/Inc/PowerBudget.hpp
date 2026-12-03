#pragma once
#include <array>
#include <cstdint>

namespace power {
enum class Load : unsigned { Wheel, LeftServo, RightServo, Count };
constexpr unsigned kLoadCount = static_cast<unsigned>(Load::Count);
enum class Policy : std::uint8_t { Staggered, CurrentBudget };
enum class StartResult : std::uint8_t { Granted, Waiting, Denied };
struct Config {
    static constexpr std::uint32_t kSupplyRatingMa = 3000;
    // All currents are upper bounds referred to the Waveshare 5 V output.
    // Used only by the optional CurrentBudget policy; not required for staggering.
    std::uint32_t ceiling_ma{}; // must be strictly below 3 A
    std::uint32_t baseline_ma{}; // STM32, sensors, servo holding, regulators, etc.
    std::uint32_t esp32_reserved_ma{}; // always reserved, including autonomous RF bursts
    std::array<std::uint32_t, kLoadCount> additional_ma{}; // include startup/stall
    std::array<std::uint32_t, kLoadCount> maximum_activity_ms{1000, 1000, 1000};
    bool bounds_verified{};
    Policy policy{Policy::Staggered};
    std::uint32_t inter_activity_gap_ms{100}; // provisional settling gap after output stops
};
enum class Fault : std::uint8_t { None, ActivityTimeout };
struct Status {
    bool configured{};
    bool motion_allowed{};
    Fault fault{};
    std::uint32_t reserved_ma{}; // estimate, never a current measurement
    std::uint8_t active_mask{};
    std::uint8_t revoked_mask{}; // requires ConfirmStopped before a new grant
    std::uint32_t denied_requests{};
    Policy policy{Policy::Staggered};
    bool current_estimate_valid{};
};
// Pure policy. A single owner or external synchronization is required.
class PowerBudget {
public:
    explicit PowerBudget(const Config& config = {}) noexcept;
    void SetMotionAllowed(bool allowed) noexcept;
    [[nodiscard]] bool TryStart(Load load, std::uint32_t now_ms) noexcept;
    [[nodiscard]] StartResult RequestStart(Load load, std::uint32_t now_ms) noexcept;
    [[nodiscard]] bool CanContinue(Load load, std::uint32_t now_ms) noexcept;
    // Call ONLY after output is physically commanded to its verified stopped/holding state.
    void ConfirmStopped(Load load, std::uint32_t now_ms) noexcept;
    void Poll(std::uint32_t now_ms) noexcept;
    // Explicit recovery, with all loads stopped and motion inhibited; no automatic restart.
    [[nodiscard]] bool ClearFault() noexcept;
    [[nodiscard]] Status GetStatus() const noexcept;
private:
    Config config_;
    Status status_{};
    std::array<std::uint32_t, kLoadCount> started_ms_{};
    bool settling_{};
    std::uint32_t stopped_at_ms_{};
};
} // namespace power
