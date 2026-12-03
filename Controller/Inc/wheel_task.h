#pragma once
#include "WheelDriver.hpp"
#include <cstdint>

namespace wheel {
struct Request {
    std::int16_t target_duty_permille{};
    std::uint32_t issued_at_ms{}; // HAL clock, not FreeRTOS tick count
    std::uint32_t valid_for_ms{};
    std::uint32_t mode_generation{};
};
enum class State : std::uint8_t { Disabled, Ready, Driving, Fault };
enum class Fault : std::uint8_t { None, Emergency, Driver, Power };
struct Status {
    State state{State::Disabled};
    std::int16_t applied_duty_permille{}; // commanded duty, not measured torque/speed
    bool power_denied{};
    bool waiting_for_power{};
    bool command_expired{};
    bool hardware_ready{};
    std::uint32_t mode_generation{};
    Fault fault{Fault::None};
};
struct Config {
    WheelDriver::Config driver{};
    std::uint16_t ramp_step_permille{50}; // per 20 ms cycle; provisional
    std::uint32_t maximum_request_ms{500};
};
void Init(const Config& config = {}); // once before scheduler; statically allocated
// Task-only, nonblocking. Success means queued, not applied. Latest request wins.
[[nodiscard]] bool Submit(const Request& request);
// Supervisor only. New generation OR permission change cancels all old requests.
void SetPermission(bool enabled, std::uint32_t mode_generation);
void EmergencyDisable(); // task-only, immediate output disable and latched inhibit
[[nodiscard]] Status GetStatus();
// Supervisor only, permission off and power fault cleared. Never restarts motion.
[[nodiscard]] bool ClearFault();
}
