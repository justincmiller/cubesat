#include "WheelControl.hpp"
#include <cassert>
#include <limits>

using namespace wheel;
namespace {
// Synthetic test settings, not verified hardware limits.
Config Fixture() { return {{true, 400, 60}, 100, 500}; }
Request Command(std::int16_t duty, std::uint32_t issued, std::uint32_t generation = 1) {
    return {duty, issued, 500, generation};
}
void Apply(WheelControl& control, std::uint32_t now, int expected) {
    const auto duty = control.Advance(now);
    assert(duty == expected);
    control.Applied(duty, now);
}
void Validation() {
    WheelControl disabled({}, false);
    (void)disabled.SetPermission(true, 1);
    assert(!disabled.Submit(Command(100, 0), 0));
    WheelControl control(Fixture(), true);
    assert(!control.Submit(Command(100, 0), 0));
    assert(control.SetPermission(true, 1));
    assert(!control.SetPermission(true, 1));
    assert(!control.Submit(Command(401, 0), 0));
    assert(!control.Submit(Command(-401, 0), 0));
    assert(!control.Submit(Command(std::numeric_limits<std::int16_t>::min(), 0), 0));
    assert(!control.Submit(Command(100, 0, 2), 0));
    assert(!control.Submit(Command(100, 1), 0)); // future time
    assert(!control.Submit({100, 0, 0, 1}, 0));
    assert(!control.Submit({100, 0, 501, 1}, 0));
    assert(!control.Submit(Command(100, 0), 500));
    assert(control.Submit(Command(400, 10), 10));
    Apply(control, 10, 100); Apply(control, 30, 200);
    assert(!control.Submit(Command(-400, 10), 31)); // duplicate timestamp
    assert(!control.Submit(Command(-400, 9), 31)); // older frame
    Apply(control, 50, 300); Apply(control, 70, 400); Apply(control, 90, 400);
    Apply(control, 510, 0);
    assert(control.GetStatus().command_expired);
    assert(control.GetStatus().state == State::Ready);
    assert(control.Submit(Command(100, 511), 511));
    assert(!control.GetStatus().command_expired);
}
void ReversalAndStop() {
    WheelControl control(Fixture(), true); (void)control.SetPermission(true, 1);
    assert(control.Submit(Command(400, 0), 0));
    Apply(control, 0, 100); Apply(control, 20, 200); Apply(control, 40, 300);
    assert(control.Submit(Command(-400, 41), 41));
    Apply(control, 60, 200); Apply(control, 80, 100); Apply(control, 100, 0);
    Apply(control, 120, 0); Apply(control, 159, 0); Apply(control, 160, -100);
    Apply(control, 180, -200);
    assert(control.Submit(Command(0, 181), 181));
    Apply(control, 200, 0); // explicit stop bypasses ramp
    assert(control.Submit(Command(400, 201), 201));
    Apply(control, 220, 0); Apply(control, 260, 100);
}
void TransitionsAndFaults() {
    WheelControl control(Fixture(), true); (void)control.SetPermission(true, 1);
    assert(control.Submit(Command(400, 0), 0)); Apply(control, 0, 100);
    assert(control.SetPermission(false, 2)); Apply(control, 1, 0);
    assert(control.SetPermission(true, 3)); Apply(control, 2, 0);
    assert(!control.Submit(Command(400, 3, 1), 3));
    assert(control.Submit(Command(400, 3, 3), 3)); Apply(control, 3, 100);
    assert(control.SetPermission(true, 4)); Apply(control, 4, 0); // Auto -> Manual
    control.LatchFault(Fault::Emergency); Apply(control, 5, 0);
    assert(control.GetStatus().state == State::Fault);
    assert(!control.Submit(Command(100, 6, 4), 6));
    assert(!control.ClearFault());
    (void)control.SetPermission(false, 5); Apply(control, 6, 0);
    assert(control.ClearFault());
    (void)control.SetPermission(true, 6); Apply(control, 7, 0); // no replay
    assert(control.GetStatus().fault == Fault::None);
    control.SetPowerDenied(true); control.Discard(); Apply(control, 8, 0);
    assert(control.GetStatus().power_denied);
}
void ClockWrap() {
    WheelControl control(Fixture(), true); (void)control.SetPermission(true, 1);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(control.Submit({200, max - 10, 30, 1}, max - 10));
    Apply(control, max - 10, 100); Apply(control, 18, 200); Apply(control, 19, 0);
    assert(control.GetStatus().command_expired);
    WheelControl reverse(Fixture(), true); (void)reverse.SetPermission(true, 1);
    assert(reverse.Submit(Command(100, max - 40), max - 40));
    Apply(reverse, max - 40, 100);
    assert(reverse.Submit(Command(-100, max - 30), max - 30));
    Apply(reverse, max - 20, 0); Apply(reverse, 38, 0); Apply(reverse, 39, -100);
}
}
int main() { Validation(); ReversalAndStop(); TransitionsAndFaults(); ClockWrap(); }
