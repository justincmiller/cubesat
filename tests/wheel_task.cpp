// Exercise the actual task step/API and actual power guard using a simulated RTOS,
// clock and output driver. No scheduler timing or electrical behavior is simulated.
#include "../Controller/Src/wheel_task.cpp"
#include <cassert>

namespace {
int output;
bool fail_driver;
}
bool WheelDriver::Init(const Config& config) noexcept {
    config_ = config; ready_ = config.enabled; output = 0; return ready_;
}
bool WheelDriver::SetDrive(std::int16_t duty) noexcept {
    assert(critical_depth); // hardware writes must share revocation exclusion
    if (!ready_ || fail_driver) { output = 0; return false; }
    output = duty; return true;
}
void WheelDriver::Disable() noexcept { output = 0; }

namespace {
// Synthetic configuration only.
const wheel::Config config{{true, 400, 60}, 100, 500};
power::Config Budget() { return {2500, 400, 600, {1000, 700, 700}, {100, 200, 200}, true, power::Policy::CurrentBudget}; }
void Reset() {
    test_now_ms = 0; fail_driver = false; reservation = false;
    power::Init(Budget()); wheel::Init(config);
    power::SetMotionAllowed(true); wheel::SetPermission(true, 1);
}
void Cycle(std::uint32_t now) {
    test_now_ms = now; taskENTER_CRITICAL(); Step(); taskEXIT_CRITICAL();
    assert(critical_depth == 0);
}
bool Send(int duty, std::uint32_t now, std::uint32_t generation = 1) {
    test_now_ms = now;
    return wheel::Submit({static_cast<std::int16_t>(duty), now, 500, generation});
}
}
int main() {
    Reset(); assert(Send(400, 0)); Cycle(0); assert(output == 100);
    assert(power::GetStatus().active_mask == 1);
    assert(Send(400, 40)); Cycle(40); assert(output == 200);
    Cycle(100); // replacing commands cannot renew the power activity deadline
    assert(output == 0 && wheel::GetStatus().fault == wheel::Fault::Power);
    assert(power::GetStatus().fault == power::Fault::ActivityTimeout);
    assert(power::GetStatus().active_mask == 0);
    assert(!wheel::ClearFault());
    wheel::SetPermission(false, 2); power::SetMotionAllowed(false);
    assert(power::ClearFault()); assert(wheel::ClearFault());
    power::SetMotionAllowed(true); wheel::SetPermission(true, 3); Cycle(101);
    assert(output == 0); // no automatic replay

    Reset(); assert(Send(400, 0)); Cycle(0);
    wheel::EmergencyDisable(); assert(output == 0); // no wait for next task cycle
    assert(!Send(400, 1)); Cycle(1); assert(output == 0);
    wheel::SetPermission(false, 2); assert(wheel::ClearFault());

    Reset(); assert(Send(400, 0)); // still queued
    wheel::SetPermission(true, 2); Cycle(0); assert(output == 0);
    assert(!Send(400, 1, 1));
    assert(Send(400, 1, 2)); Cycle(1); assert(output == 100);
    wheel::SetPermission(false, 3); assert(output == 0);
    wheel::SetPermission(true, 4); Cycle(2); assert(output == 0);

    Reset(); power::SetMotionAllowed(false);
    assert(Send(400, 0)); Cycle(0);
    assert(output == 0 && wheel::GetStatus().power_denied);
    power::SetMotionAllowed(true); Cycle(1); assert(output == 0); // denial does not retry
    assert(Send(400, 2)); Cycle(2); assert(output == 100);
    power::SetMotionAllowed(false); Cycle(3); assert(output == 0);
    power::SetMotionAllowed(true); Cycle(4); assert(output == 0);

    Reset(); assert(wheel::Submit({400, 0, 20, 1})); Cycle(0); Cycle(20);
    assert(output == 0 && wheel::GetStatus().command_expired);
    assert(power::GetStatus().active_mask == 0);

    Reset(); fail_driver = true; assert(Send(400, 0)); Cycle(0);
    assert(output == 0 && wheel::GetStatus().fault == wheel::Fault::Driver);
    assert(power::GetStatus().active_mask == 0);

    fail_driver = false;
    power::Init(); wheel::Init(); power::SetMotionAllowed(true); wheel::SetPermission(true, 1);
    assert(Send(100, 0)); Cycle(0); assert(output == 50); // defaults permit commanded motion

    // A busy slot defers a fresh request, then starts it after release plus the gap.
    reservation = false; power::Init(); wheel::Init(config);
    power::SetMotionAllowed(true); wheel::SetPermission(true, 1);
    assert(power::TryStart(power::Load::LeftServo));
    assert(Send(400, 1)); Cycle(1);
    assert(output == 0 && wheel::GetStatus().waiting_for_power);
    assert(!wheel::GetStatus().power_denied);
    test_now_ms = 20; power::ConfirmStopped(power::Load::LeftServo);
    Cycle(119); assert(output == 0 && wheel::GetStatus().waiting_for_power);
    Cycle(120); assert(output == 100 && !wheel::GetStatus().waiting_for_power);

    // Waiting never refreshes the command deadline or bypasses mode cancellation.
    reservation = false; power::Init(); wheel::Init(config);
    power::SetMotionAllowed(true); wheel::SetPermission(true, 1);
    assert(power::TryStart(power::Load::RightServo));
    assert(wheel::Submit({400, test_now_ms, 20, 1}));
    Cycle(120); assert(wheel::GetStatus().waiting_for_power);
    Cycle(140); assert(output == 0 && wheel::GetStatus().command_expired);
    power::ConfirmStopped(power::Load::RightServo);
    Cycle(240); assert(output == 0); // expired command never starts later
    assert(Send(400, 241));
    wheel::SetPermission(false, 2); wheel::SetPermission(true, 3);
    Cycle(241); assert(output == 0);
}
