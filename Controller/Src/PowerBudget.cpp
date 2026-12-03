#include "PowerBudget.hpp"

namespace power {
PowerBudget::PowerBudget(const Config& config) noexcept : config_(config) {
    status_.policy = config.policy;
    status_.configured = config.policy == Policy::Staggered || config.policy == Policy::CurrentBudget;
    for (unsigned i = 0; i < kLoadCount; ++i)
        if (config.maximum_activity_ms[i] == 0 || config.maximum_activity_ms[i] > 0x7fffffffU)
            status_.configured = false;
    if (config.inter_activity_gap_ms > 0x7fffffffU) status_.configured = false;
    if (config.policy == Policy::CurrentBudget) {
        const std::uint64_t standing = static_cast<std::uint64_t>(config.baseline_ma) + config.esp32_reserved_ma;
        status_.configured = status_.configured && config.bounds_verified && config.ceiling_ma > 0 &&
            config.ceiling_ma < Config::kSupplyRatingMa && config.baseline_ma > 0 &&
            config.esp32_reserved_ma > 0 && standing < config.ceiling_ma;
        for (auto current : config.additional_ma) if (current == 0) status_.configured = false;
        status_.current_estimate_valid = status_.configured;
        status_.reserved_ma = status_.configured ? static_cast<std::uint32_t>(standing) : 0;
    }
}
void PowerBudget::SetMotionAllowed(bool allowed) noexcept {
    status_.motion_allowed = allowed;
    if (!allowed) status_.revoked_mask |= status_.active_mask;
}
bool PowerBudget::TryStart(Load load, std::uint32_t now_ms) noexcept {
    return RequestStart(load, now_ms) == StartResult::Granted;
}
StartResult PowerBudget::RequestStart(Load load, std::uint32_t now_ms) noexcept {
    Poll(now_ms);
    const auto i = static_cast<unsigned>(load);
    if (i >= kLoadCount || !status_.configured || !status_.motion_allowed || status_.fault != Fault::None ||
        (status_.active_mask & (1U << i))) {
        ++status_.denied_requests;
        return StartResult::Denied;
    }
    if (config_.policy == Policy::Staggered) {
        if (status_.active_mask != 0 || settling_) return StartResult::Waiting;
    } else if (static_cast<std::uint64_t>(status_.reserved_ma) + config_.additional_ma[i] > config_.ceiling_ma) {
        // A load that cannot fit by itself must not wait forever for other loads.
        const std::uint64_t alone = static_cast<std::uint64_t>(config_.baseline_ma) +
            config_.esp32_reserved_ma + config_.additional_ma[i];
        if (alone > config_.ceiling_ma) { ++status_.denied_requests; return StartResult::Denied; }
        return StartResult::Waiting;
    }
    status_.active_mask |= 1U << i;
    if (status_.current_estimate_valid) status_.reserved_ma += config_.additional_ma[i];
    started_ms_[i] = now_ms;
    return StartResult::Granted;
}
bool PowerBudget::CanContinue(Load load, std::uint32_t now_ms) noexcept {
    Poll(now_ms);
    const auto i = static_cast<unsigned>(load);
    return i < kLoadCount && status_.configured && status_.motion_allowed && status_.fault == Fault::None &&
           (status_.active_mask & (1U << i)) && !(status_.revoked_mask & (1U << i));
}
void PowerBudget::ConfirmStopped(Load load, std::uint32_t now_ms) noexcept {
    const auto i = static_cast<unsigned>(load);
    if (i < kLoadCount && (status_.active_mask & (1U << i))) {
        status_.active_mask &= ~(1U << i);
        status_.revoked_mask &= ~(1U << i);
        if (status_.current_estimate_valid) status_.reserved_ma -= config_.additional_ma[i];
        if (config_.policy == Policy::Staggered) { settling_ = true; stopped_at_ms_ = now_ms; }
    }
}
void PowerBudget::Poll(std::uint32_t now_ms) noexcept {
    if (settling_ && now_ms - stopped_at_ms_ >= config_.inter_activity_gap_ms) settling_ = false;
    for (unsigned i = 0; i < kLoadCount; ++i) {
        if ((status_.active_mask & (1U << i)) && now_ms - started_ms_[i] >= config_.maximum_activity_ms[i])
            status_.fault = Fault::ActivityTimeout;
    }
    // Keep reservations until the driver confirms stopping; timeout does not prove the load stopped.
}
bool PowerBudget::ClearFault() noexcept {
    if (status_.motion_allowed || status_.active_mask != 0) return false;
    status_.fault = Fault::None;
    return true;
}
Status PowerBudget::GetStatus() const noexcept { return status_; }
} // namespace power
