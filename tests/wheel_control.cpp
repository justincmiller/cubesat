#include "WheelControl.hpp"
#include <cassert>
#include <limits>

using namespace wheel;
namespace {
// Synthetic test settings, not verified hardware limits.
Config fixture() { return {{true, 400, 60}, 100, 500}; }
Request command(std::int16_t duty, std::uint32_t issued, std::uint32_t generation = 1) {
    return {duty, issued, 500, generation};
}
void apply(WheelControl& control, std::uint32_t now, int expected) {
    const auto duty = control.advance(now);
    assert(duty == expected);
    control.applied(duty, now);
}
void validation() {
    WheelControl disabled({}, false);
    (void)disabled.setPermission(true, 1);
    assert(!disabled.submit(command(100, 0), 0));
    WheelControl control(fixture(), true);
    assert(!control.submit(command(100, 0), 0));
    assert(control.setPermission(true, 1));
    assert(!control.setPermission(true, 1));
    assert(!control.submit(command(401, 0), 0));
    assert(!control.submit(command(-401, 0), 0));
    assert(!control.submit(command(std::numeric_limits<std::int16_t>::min(), 0), 0));
    assert(!control.submit(command(100, 0, 2), 0));
    assert(!control.submit(command(100, 1), 0)); // future time
    assert(!control.submit({100, 0, 0, 1}, 0));
    assert(!control.submit({100, 0, 501, 1}, 0));
    assert(!control.submit(command(100, 0), 500));
    assert(control.submit(command(400, 10), 10));
    apply(control, 10, 100); apply(control, 30, 200);
    assert(!control.submit(command(-400, 10), 31)); // duplicate timestamp
    assert(!control.submit(command(-400, 9), 31)); // older frame
    apply(control, 50, 300); apply(control, 70, 400); apply(control, 90, 400);
    apply(control, 510, 0);
    assert(control.getStatus().commandExpired);
    assert(control.getStatus().state == State::Ready);
    assert(control.submit(command(100, 511), 511));
    assert(!control.getStatus().commandExpired);
}
void reversalAndStop() {
    WheelControl control(fixture(), true); (void)control.setPermission(true, 1);
    assert(control.submit(command(400, 0), 0));
    apply(control, 0, 100); apply(control, 20, 200); apply(control, 40, 300);
    assert(control.submit(command(-400, 41), 41));
    apply(control, 60, 200); apply(control, 80, 100); apply(control, 100, 0);
    apply(control, 120, 0); apply(control, 159, 0); apply(control, 160, -100);
    apply(control, 180, -200);
    assert(control.submit(command(0, 181), 181));
    apply(control, 200, 0); // explicit stop bypasses ramp
    assert(control.submit(command(400, 201), 201));
    apply(control, 220, 0); apply(control, 260, 100);
}
void transitionsAndFaults() {
    WheelControl control(fixture(), true); (void)control.setPermission(true, 1);
    assert(control.submit(command(400, 0), 0)); apply(control, 0, 100);
    assert(control.setPermission(false, 2)); apply(control, 1, 0);
    assert(control.setPermission(true, 3)); apply(control, 2, 0);
    assert(!control.submit(command(400, 3, 1), 3));
    assert(control.submit(command(400, 3, 3), 3)); apply(control, 3, 100);
    assert(control.setPermission(true, 4)); apply(control, 4, 0); // Auto -> Manual
    control.latchFault(Fault::Emergency); apply(control, 5, 0);
    assert(control.getStatus().state == State::Fault);
    assert(!control.submit(command(100, 6, 4), 6));
    assert(!control.clearFault());
    (void)control.setPermission(false, 5); apply(control, 6, 0);
    assert(control.clearFault());
    (void)control.setPermission(true, 6); apply(control, 7, 0); // no replay
    assert(control.getStatus().fault == Fault::None);
    control.setPowerDenied(true); control.discard(); apply(control, 8, 0);
    assert(control.getStatus().powerDenied);
}
void clockWrap() {
    WheelControl control(fixture(), true); (void)control.setPermission(true, 1);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(control.submit({200, max - 10, 30, 1}, max - 10));
    apply(control, max - 10, 100); apply(control, 18, 200); apply(control, 19, 0);
    assert(control.getStatus().commandExpired);
    WheelControl reverse(fixture(), true); (void)reverse.setPermission(true, 1);
    assert(reverse.submit(command(100, max - 40), max - 40));
    apply(reverse, max - 40, 100);
    assert(reverse.submit(command(-100, max - 30), max - 30));
    apply(reverse, max - 20, 0); apply(reverse, 38, 0); apply(reverse, 39, -100);
}
void driveWindow() {
    WheelControl control(fixture(), true);
    assert(control.setPermission(true, 1));
    assert(control.submit({200, 0, 500, 1, 200}, 0));
    assert(control.advance(0) == 100);
    control.applied(0, 0); // No slot granted.
    assert(!control.getStatus().driveStartedAtMs);
    apply(control, 250, 100);
    assert(control.getStatus().driveStartedAtMs == 250);
    assert(control.submit({200, 430, 500, 1, 200}, 430));
    apply(control, 449, 200);
    apply(control, 450, 0);
    assert(control.getStatus().driveStartedAtMs == 250);
    assert(control.setPermission(false, 1));
    assert(!control.getStatus().driveStartedAtMs);
}
}
int main() { validation(); reversalAndStop(); transitionsAndFaults(); clockWrap(); driveWindow(); }
