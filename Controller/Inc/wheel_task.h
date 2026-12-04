#pragma once
#include "WheelDriver.hpp"
#include <cstdint>
#include <optional>

namespace wheel {
struct Request {
    std::int16_t targetDutyPermille{};
    std::uint32_t issuedAtMs{}; // HAL clock, not FreeRTOS tick count
    std::uint32_t validForMs{};
    std::uint32_t modeGeneration{};
    std::uint32_t maximumDriveMs{}; // zero for commands with only a request deadline
    bool softStop{false};
};
enum class State : std::uint8_t { Disabled, Ready, Driving, Fault };
enum class Fault : std::uint8_t { None, Emergency, Driver, Power };
struct Status {
    State state{State::Disabled};
    std::int16_t appliedDutyPermille{}; // commanded duty, not measured torque/speed
    bool powerDenied{};
    bool waitingForPower{};
    bool commandExpired{};
    bool hardwareReady{};
    std::uint32_t modeGeneration{};
    Fault fault{Fault::None};
    // First nonzero PWM write in the current permission window, retained after expiry.
    std::optional<std::uint32_t> driveStartedAtMs;
};
struct Config {
    WheelDriver::Config driver{};
    std::uint16_t rampStepPermille{50}; // per 20 ms cycle; provisional
    std::uint32_t maximumRequestMs{500};
    std::uint16_t rampDownStepPermille{0}; // per 20 ms cycle; 0 disables ramp-down on stop/expiry
};
void init(const Config& config = {}); // once before scheduler; statically allocated
// Task-only, nonblocking. Success means queued, not applied. Latest request wins.
[[nodiscard]] bool submit(const Request& request);
// Supervisor only. New generation OR permission change cancels all old requests.
void setPermission(bool enabled, std::uint32_t modeGeneration);
void emergencyDisable(); // task-only, immediate output disable and latched inhibit
[[nodiscard]] Status getStatus();
// Supervisor only, permission off and power fault cleared. Never restarts motion.
[[nodiscard]] bool clearFault();
}
