#include "PowerBudget.hpp"
#include "Controller.hpp"
#include <cassert>
#include <limits>

using namespace power;
namespace {
// Synthetic fixture only. These are NOT hardware current limits or calibration.
Config Fixture() {
    return {2500, 400, 600, {1000, 700, 700}, {100, 200, 200}, true, power::Policy::CurrentBudget};
}
void CheckConfiguration() {
    auto invalid = Fixture(); invalid.bounds_verified = false;
    PowerBudget unconfigured(invalid);
    unconfigured.SetMotionAllowed(true);
    assert(!unconfigured.TryStart(Load::Wheel, 0));
    auto config = Fixture();
    config.bounds_verified = false;
    assert(!PowerBudget(config).GetStatus().configured);
    config = Fixture(); config.ceiling_ma = 3000;
    assert(!PowerBudget(config).GetStatus().configured);
    config = Fixture(); config.baseline_ma = std::numeric_limits<std::uint32_t>::max();
    assert(!PowerBudget(config).GetStatus().configured);
    config = Fixture(); config.maximum_activity_ms[0] = 0;
    assert(!PowerBudget(config).GetStatus().configured);
    config = Fixture(); config.additional_ma[0] = 0;
    assert(!PowerBudget(config).GetStatus().configured);
}
void CheckAdmissionAndRelease() {
    PowerBudget budget(Fixture());
    assert(budget.GetStatus().reserved_ma == 1000); // RF reserve is always present
    assert(!budget.TryStart(Load::Wheel, 0)); // startup inhibited
    budget.SetMotionAllowed(true);
    assert(!budget.TryStart(static_cast<Load>(99), 0));
    assert(budget.TryStart(Load::Wheel, 0));
    assert(!budget.TryStart(Load::LeftServo, 1)); // overlap exceeds budget
    assert(!budget.TryStart(Load::Wheel, 50)); // duplicate cannot renew timer
    budget.ConfirmStopped(Load::Wheel, 0);
    budget.ConfirmStopped(Load::Wheel, 0); // duplicate stop cannot underflow accounting
    assert(budget.TryStart(Load::LeftServo, 2));
    assert(budget.TryStart(Load::RightServo, 2));
    assert(budget.GetStatus().reserved_ma == 2400);
    assert(!budget.TryStart(Load::Wheel, 3));
    budget.ConfirmStopped(Load::LeftServo, 0);
    budget.ConfirmStopped(Load::RightServo, 0);
    assert(budget.GetStatus().reserved_ma == 1000);
    auto exact = Fixture(); exact.additional_ma[0] = 1500;
    PowerBudget boundary(exact); boundary.SetMotionAllowed(true);
    assert(boundary.TryStart(Load::Wheel, 0)); // at the configured derated ceiling
    exact.additional_ma[0] = std::numeric_limits<std::uint32_t>::max();
    PowerBudget overflow(exact); overflow.SetMotionAllowed(true);
    assert(!overflow.TryStart(Load::Wheel, 0));
}
void CheckTimeoutAndRecovery() {
    PowerBudget budget(Fixture()); budget.SetMotionAllowed(true);
    assert(budget.TryStart(Load::Wheel, 100));
    assert(budget.CanContinue(Load::Wheel, 199));
    assert(!budget.TryStart(Load::Wheel, 199));
    assert(!budget.CanContinue(Load::Wheel, 200));
    assert(budget.GetStatus().fault == Fault::ActivityTimeout);
    assert(budget.GetStatus().reserved_ma == 2000); // expiration does not prove a stopped motor
    budget.SetMotionAllowed(false);
    assert(!budget.ClearFault()); // output still outstanding
    budget.ConfirmStopped(Load::Wheel, 0);
    assert(budget.ClearFault());
    assert(!budget.TryStart(Load::Wheel, 201)); // recovery does not enable motion
    budget.SetMotionAllowed(true);
    assert(budget.TryStart(Load::Wheel, 202));
    assert(!budget.ClearFault()); // cannot recover while enabled
}
void CheckTransitionAndWrap() {
    PowerBudget budget(Fixture()); budget.SetMotionAllowed(true);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(budget.TryStart(Load::Wheel, max - 50));
    assert(budget.CanContinue(Load::Wheel, 48));
    assert(!budget.CanContinue(Load::Wheel, 49));
    PowerBudget modes(Fixture()); modes.SetMotionAllowed(true);
    assert(modes.TryStart(Load::Wheel, 0));
    modes.SetMotionAllowed(false); modes.SetMotionAllowed(true);
    assert(!modes.CanContinue(Load::Wheel, 1)); // rapid wake cannot revive old permission
    assert(!modes.TryStart(Load::Wheel, 1));
    modes.ConfirmStopped(Load::Wheel, 0);
    assert(modes.TryStart(Load::Wheel, 2));
}
void CheckSafeClearsManual() {
    Controller controller;
    assert(controller.HandleCommand({0x10, 2, 0}, 0, 0));
    assert(controller.HandleCommand({0x11, 10, 20}, 1, 1));
    assert(controller.ReadManualSetpoints(1));
    controller.EnterSafe(2);
    assert(controller.GetMode() == Controller::Mode::Safe);
    assert(!controller.ReadManualSetpoints(2));
}
void CheckStaggeredDefaults() {
    PowerBudget budget;
    assert(budget.GetStatus().configured);
    assert(!budget.GetStatus().current_estimate_valid);
    assert(budget.RequestStart(Load::Wheel, 0) == StartResult::Denied); // Sleep/startup
    budget.SetMotionAllowed(true);
    assert(budget.RequestStart(Load::Wheel, 0) == StartResult::Granted);
    assert(budget.RequestStart(Load::LeftServo, 1) == StartResult::Waiting);
    assert(budget.RequestStart(Load::RightServo, 1) == StartResult::Waiting);
    budget.ConfirmStopped(Load::Wheel, 20);
    budget.ConfirmStopped(Load::Wheel, 50); // duplicate cannot restart settling timer
    assert(budget.RequestStart(Load::LeftServo, 119) == StartResult::Waiting);
    assert(budget.RequestStart(Load::LeftServo, 120) == StartResult::Granted);
    assert(budget.RequestStart(Load::RightServo, 120) == StartResult::Waiting);
    budget.ConfirmStopped(Load::LeftServo, 130);
    assert(budget.RequestStart(Load::RightServo, 230) == StartResult::Granted);
    assert(budget.GetStatus().reserved_ma == 0); // no fabricated current estimate

    PowerBudget wrapped;
    wrapped.SetMotionAllowed(true);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(wrapped.TryStart(Load::Wheel, max - 30));
    wrapped.ConfirmStopped(Load::Wheel, max - 20);
    assert(wrapped.RequestStart(Load::LeftServo, 78) == StartResult::Waiting);
    assert(wrapped.RequestStart(Load::LeftServo, 79) == StartResult::Granted);
    wrapped.Poll(1079);
    assert(wrapped.GetStatus().fault == Fault::ActivityTimeout);
}
}
int main() {
    CheckConfiguration(); CheckAdmissionAndRelease(); CheckTimeoutAndRecovery();
    CheckTransitionAndWrap(); CheckSafeClearsManual();
    CheckStaggeredDefaults();
}
