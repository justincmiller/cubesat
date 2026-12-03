#include "PowerBudget.hpp"
#include "Controller.hpp"
#include <cassert>
#include <limits>

using namespace power;
namespace {
// Synthetic fixture only. These are NOT hardware current limits or calibration.
Config fixture() {
    return {2500, 400, 600, {1000, 700, 700}, {100, 200, 200}, true, power::Policy::CurrentBudget};
}
void checkConfiguration() {
    auto invalid = fixture(); invalid.boundsVerified = false;
    PowerBudget unconfigured(invalid);
    unconfigured.setMotionAllowed(true);
    assert(!unconfigured.tryStart(Load::Wheel, 0));
    auto config = fixture();
    config.boundsVerified = false;
    assert(!PowerBudget(config).getStatus().configured);
    config = fixture(); config.ceilingMa = 3000;
    assert(!PowerBudget(config).getStatus().configured);
    config = fixture(); config.baselineMa = std::numeric_limits<std::uint32_t>::max();
    assert(!PowerBudget(config).getStatus().configured);
    config = fixture(); config.maximumActivityMs[0] = 0;
    assert(!PowerBudget(config).getStatus().configured);
    config = fixture(); config.additionalMa[0] = 0;
    assert(!PowerBudget(config).getStatus().configured);
}
void checkAdmissionAndRelease() {
    PowerBudget budget(fixture());
    assert(budget.getStatus().reservedMa == 1000); // RF reserve is always present
    assert(!budget.tryStart(Load::Wheel, 0)); // startup inhibited
    budget.setMotionAllowed(true);
    assert(!budget.tryStart(static_cast<Load>(99), 0));
    assert(budget.tryStart(Load::Wheel, 0));
    assert(!budget.tryStart(Load::LeftServo, 1)); // overlap exceeds budget
    assert(!budget.tryStart(Load::Wheel, 50)); // duplicate cannot renew timer
    budget.confirmStopped(Load::Wheel, 0);
    budget.confirmStopped(Load::Wheel, 0); // duplicate stop cannot underflow accounting
    assert(budget.tryStart(Load::LeftServo, 2));
    assert(budget.tryStart(Load::RightServo, 2));
    assert(budget.getStatus().reservedMa == 2400);
    assert(!budget.tryStart(Load::Wheel, 3));
    budget.confirmStopped(Load::LeftServo, 0);
    budget.confirmStopped(Load::RightServo, 0);
    assert(budget.getStatus().reservedMa == 1000);
    auto exact = fixture(); exact.additionalMa[0] = 1500;
    PowerBudget boundary(exact); boundary.setMotionAllowed(true);
    assert(boundary.tryStart(Load::Wheel, 0)); // at the configured derated ceiling
    exact.additionalMa[0] = std::numeric_limits<std::uint32_t>::max();
    PowerBudget overflow(exact); overflow.setMotionAllowed(true);
    assert(!overflow.tryStart(Load::Wheel, 0));
}
void checkTimeoutAndRecovery() {
    PowerBudget budget(fixture()); budget.setMotionAllowed(true);
    assert(budget.tryStart(Load::Wheel, 100));
    assert(budget.canContinue(Load::Wheel, 199));
    assert(!budget.tryStart(Load::Wheel, 199));
    assert(!budget.canContinue(Load::Wheel, 200));
    assert(budget.getStatus().fault == Fault::ActivityTimeout);
    assert(budget.getStatus().reservedMa == 2000); // expiration does not prove a stopped motor
    budget.setMotionAllowed(false);
    assert(!budget.clearFault()); // output still outstanding
    budget.confirmStopped(Load::Wheel, 0);
    assert(budget.clearFault());
    assert(!budget.tryStart(Load::Wheel, 201)); // recovery does not enable motion
    budget.setMotionAllowed(true);
    assert(budget.tryStart(Load::Wheel, 202));
    assert(!budget.clearFault()); // cannot recover while enabled
}
void checkTransitionAndWrap() {
    PowerBudget budget(fixture()); budget.setMotionAllowed(true);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(budget.tryStart(Load::Wheel, max - 50));
    assert(budget.canContinue(Load::Wheel, 48));
    assert(!budget.canContinue(Load::Wheel, 49));
    PowerBudget modes(fixture()); modes.setMotionAllowed(true);
    assert(modes.tryStart(Load::Wheel, 0));
    modes.setMotionAllowed(false); modes.setMotionAllowed(true);
    assert(!modes.canContinue(Load::Wheel, 1)); // rapid wake cannot revive old permission
    assert(!modes.tryStart(Load::Wheel, 1));
    modes.confirmStopped(Load::Wheel, 0);
    assert(modes.tryStart(Load::Wheel, 2));
}
void checkSafeClearsManual() {
    Controller controller;
    assert(controller.handleCommand({0x10, 2, 0}, 0, 0));
    assert(controller.handleCommand({0x11, 10, 20}, 1, 1));
    assert(controller.readManualSetpoints(1));
    controller.enterSafe(2);
    assert(controller.getMode() == Controller::Mode::Safe);
    assert(!controller.readManualSetpoints(2));
}
void checkStaggeredDefaults() {
    PowerBudget budget;
    assert(budget.getStatus().configured);
    assert(!budget.getStatus().currentEstimateValid);
    assert(budget.requestStart(Load::Wheel, 0) == StartResult::Denied); // Sleep/startup
    budget.setMotionAllowed(true);
    assert(budget.requestStart(Load::Wheel, 0) == StartResult::Granted);
    assert(budget.requestStart(Load::LeftServo, 1) == StartResult::Waiting);
    assert(budget.requestStart(Load::RightServo, 1) == StartResult::Waiting);
    budget.confirmStopped(Load::Wheel, 20);
    budget.confirmStopped(Load::Wheel, 50); // duplicate cannot restart settling timer
    assert(budget.requestStart(Load::LeftServo, 119) == StartResult::Waiting);
    assert(budget.requestStart(Load::LeftServo, 120) == StartResult::Granted);
    assert(budget.requestStart(Load::RightServo, 120) == StartResult::Waiting);
    budget.confirmStopped(Load::LeftServo, 130);
    assert(budget.requestStart(Load::RightServo, 230) == StartResult::Granted);
    assert(budget.getStatus().reservedMa == 0); // no fabricated current estimate

    PowerBudget wrapped;
    wrapped.setMotionAllowed(true);
    constexpr auto max = std::numeric_limits<std::uint32_t>::max();
    assert(wrapped.tryStart(Load::Wheel, max - 30));
    wrapped.confirmStopped(Load::Wheel, max - 20);
    assert(wrapped.requestStart(Load::LeftServo, 78) == StartResult::Waiting);
    assert(wrapped.requestStart(Load::LeftServo, 79) == StartResult::Granted);
    wrapped.poll(1079);
    assert(wrapped.getStatus().fault == Fault::ActivityTimeout);
}
}
int main() {
    checkConfiguration(); checkAdmissionAndRelease(); checkTimeoutAndRecovery();
    checkTransitionAndWrap(); checkSafeClearsManual();
    checkStaggeredDefaults();
}
