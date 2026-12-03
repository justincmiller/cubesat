#include "WheelControl.hpp"
#include <algorithm>
#include <cstdlib>

namespace wheel {
WheelControl::WheelControl(const Config& config, bool hardware_ready) noexcept : config_(config) {
    status_.hardware_ready = hardware_ready && config.driver.maximum_duty_permille > 0 &&
        config.driver.maximum_duty_permille <= 1000 && config.ramp_step_permille > 0 &&
        config.ramp_step_permille <= 1000 && config.maximum_request_ms > 0 &&
        config.maximum_request_ms <= 0x7fffffffU && config.driver.reversal_delay_ms > 0 &&
        config.driver.reversal_delay_ms <= 0x7fffffffU;
}
bool WheelControl::SetPermission(bool enabled, std::uint32_t generation) noexcept {
    if (enabled_ == enabled && status_.mode_generation == generation) return false;
    enabled_ = enabled;
    status_.mode_generation = generation;
    Discard();
    return true;
}
bool WheelControl::Validate(const Request& request, std::uint32_t now) const noexcept {
    return enabled_ && status_.hardware_ready && status_.fault == Fault::None &&
        request.mode_generation == status_.mode_generation && request.valid_for_ms > 0 &&
        request.valid_for_ms <= config_.maximum_request_ms &&
        now - request.issued_at_ms < request.valid_for_ms &&
        std::abs(static_cast<int>(request.target_duty_permille)) <= config_.driver.maximum_duty_permille;
}
bool WheelControl::Submit(const Request& request, std::uint32_t now) noexcept {
    if (!Validate(request, now)) return false;
    // An old/repeated frame must not replace a newer command or renew its lifetime.
    if (request_ && now - request.issued_at_ms >= now - request_->issued_at_ms) return false;
    request_ = request;
    status_.command_expired = false;
    status_.power_denied = false;
    return true;
}
std::int16_t WheelControl::Advance(std::uint32_t now) noexcept {
    if (!enabled_ || !status_.hardware_ready || status_.fault != Fault::None || !request_) return 0;
    if (now - request_->issued_at_ms >= request_->valid_for_ms) {
        Discard(); status_.command_expired = true; return 0;
    }
    int target = request_->target_duty_permille;
    if (target == 0) return 0; // explicit stop bypasses ramp
    const int sign = target > 0 ? 1 : -1;
    if (last_sign_ != 0 && sign != last_sign_) {
        if (status_.applied_duty_permille != 0) target = 0;
        else if (now - zero_since_ < config_.driver.reversal_delay_ms) return 0;
    }
    const int current = status_.applied_duty_permille;
    const int step = config_.ramp_step_permille;
    return static_cast<std::int16_t>(current + std::clamp(target - current, -step, step));
}
void WheelControl::Applied(std::int16_t duty, std::uint32_t now) noexcept {
    if (duty == 0 && status_.applied_duty_permille != 0) zero_since_ = now;
    if (duty != 0) last_sign_ = duty > 0 ? 1 : -1;
    status_.applied_duty_permille = duty;
    status_.state = status_.fault != Fault::None ? State::Fault :
        (!enabled_ || !status_.hardware_ready ? State::Disabled : (duty == 0 ? State::Ready : State::Driving));
}
void WheelControl::Discard() noexcept { request_.reset(); status_.waiting_for_power = false; }
void WheelControl::LatchFault(Fault fault) noexcept { Discard(); status_.fault = fault; status_.state = State::Fault; }
bool WheelControl::ClearFault() noexcept {
    if (enabled_ || status_.applied_duty_permille != 0) return false;
    status_.fault = Fault::None; status_.state = State::Disabled;
    status_.power_denied = false; status_.command_expired = false; Discard(); return true;
}
}
