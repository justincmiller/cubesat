// Real task step + actual power policy, simulated output and clock. No real scheduler.
#include "../Controller/Src/panel_task.cpp"
#include "Controller.hpp"
#include <cassert>

namespace {
std::array<bool, 2> output{};
std::array<int, 2> angle{};
bool failDriver;
}
bool PanelDriver::init(const panels::Config& config) noexcept {
    mConfig = config; mReady = panels::validConfig(config); output = {}; angle = {}; return mReady;
}
bool PanelDriver::setPosition(panels::Panel panel, std::int16_t target) noexcept {
    assert(criticalDepth);
    if (failDriver) return false;
    const auto i = static_cast<unsigned>(panel);
    output[i] = true; angle[i] = target; return true;
}
bool PanelDriver::setContinuousDrive(panels::Panel panel, std::int8_t direction) noexcept {
    assert(criticalDepth);
    if (failDriver) return false;
    const auto i = static_cast<unsigned>(panel);
    output[i] = true;
    angle[i] = direction;
    return true;
}
void PanelDriver::disableChannel(panels::Panel panel) noexcept { output[static_cast<unsigned>(panel)] = false; }
void PanelDriver::disable() noexcept { output = {}; }

namespace {
using namespace panels;
void reset() {
    testNowMs = 0; failDriver = false;
    power::init(); panels::init();
    power::setMotionAllowed(true); panels::setPermission(true, 1);
}
void runCycle(std::uint32_t time) {
    testNowMs = time; taskENTER_CRITICAL(); step(); taskEXIT_CRITICAL(); assert(!criticalDepth);
}
bool send(Panel panel, int target, std::uint32_t time, std::uint32_t lifetime = 500) {
    testNowMs = time;
    return panels::submit({panel, static_cast<std::int16_t>(target), time, lifetime, 1});
}
}
int main() {
    reset(); assert(!output[0] && !output[1]);
    assert(send(Panel::Left, 1000, 0)); assert(send(Panel::Right, -1000, 0));
    runCycle(0); assert(output[0] && !output[1] && angle[0] == 1000);
    assert(power::getStatus().activeMask == 2);
    assert(panels::getStatus(Panel::Right).state == State::Waiting);
    runCycle(199); assert(power::getStatus().activeMask == 2);
    runCycle(200); assert(power::getStatus().activeMask == 0);
    assert(panels::getStatus(Panel::Left).state == State::Holding);
    runCycle(299); assert(!output[1]);
    runCycle(300); assert(output[1] && angle[1] == -1000);
    assert(power::getStatus().activeMask == 4);
    runCycle(500); assert(power::getStatus().activeMask == 0);

    reset(); assert(power::tryStart(power::Load::Wheel));
    assert(send(Panel::Left, 1000, 1, 20)); runCycle(1);
    assert(panels::getStatus(Panel::Left).state == State::Waiting);
    runCycle(21); assert(!output[0] && panels::getStatus(Panel::Left).commandExpired);
    power::confirmStopped(power::Load::Wheel); runCycle(121); assert(!output[0]);

    reset(); assert(power::tryStart(power::Load::Wheel));
    assert(send(Panel::Left, 2000, 1)); runCycle(1);
    testNowMs = 20; power::confirmStopped(power::Load::Wheel);
    runCycle(119); assert(!output[0]); runCycle(120); assert(output[0] && angle[0] == 2000);

    reset(); power::setMotionAllowed(false);
    assert(send(Panel::Left, 1000, 0)); runCycle(0);
    assert(!output[0] && panels::getStatus(Panel::Left).powerDenied);
    power::setMotionAllowed(true); runCycle(1); assert(!output[0]); // no denied-request replay

    reset(); assert(send(Panel::Left, 0, 0)); runCycle(0);
    assert(send(Panel::Left, 4000, 1)); runCycle(20); assert(angle[0] == 200);
    power::setMotionAllowed(false); runCycle(40); assert(angle[0] == 200);
    power::setMotionAllowed(true); runCycle(60); assert(angle[0] == 200);
    runCycle(220); assert(output[0] && power::getStatus().activeMask == 0);
    runCycle(320); assert(angle[0] == 200); // revocation cancels target even after permission returns

    // Cancel a ramp, hold last PWM, retain its settling slot across rapid mode changes.
    reset(); assert(send(Panel::Left, 0, 0)); runCycle(0); runCycle(200);
    assert(send(Panel::Left, 4000, 300, 50)); runCycle(300); assert(angle[0] == 200);
    runCycle(320); assert(angle[0] == 400);
    runCycle(350); assert(angle[0] == 400 && panels::getStatus(Panel::Left).commandExpired);
    assert(power::getStatus().activeMask == 2);
    panels::setPermission(false, 2); power::setMotionAllowed(false);
    panels::setPermission(true, 3); power::setMotionAllowed(true);
    runCycle(519); assert(power::getStatus().activeMask == 2);
    runCycle(520); assert(power::getStatus().activeMask == 0 && angle[0] == 400);
    assert(output[0]);
    testNowMs = 521;
    assert(!panels::submit({Panel::Left, 0, 521, 500, 1}));
    assert(panels::submit({Panel::Right, 1000, 521, 500, 3}));
    panels::setPermission(false, 4); panels::setPermission(true, 5);
    runCycle(700); assert(!output[1]);

    reset(); assert(send(Panel::Left, 1000, 0)); runCycle(0);
    panels::emergencyDisable(); assert(!output[0] && !output[1]);
    assert(power::getStatus().activeMask == 0);
    assert(!send(Panel::Left, 1000, 1)); assert(!panels::clearFault());
    panels::setPermission(false, 2); assert(panels::clearFault());
    panels::setPermission(true, 3); runCycle(2); assert(!output[0]);

    reset(); failDriver = true; assert(send(Panel::Left, 0, 0)); runCycle(0);
    assert(panels::getStatus(Panel::Left).fault == Fault::Driver);
    assert(panels::getStatus(Panel::Right).fault == Fault::Driver);
    assert(!output[0] && power::getStatus().activeMask == 0);

    // Replacement commands cannot renew a continuous activity's power deadline.
    reset(); assert(send(Panel::Left, 0, 0)); runCycle(0);
    for (unsigned time = 20; time < 1000; time += 20) {
        assert(send(Panel::Left, time % 40 ? 4000 : -4000, time)); runCycle(time);
    }
    runCycle(1000); assert(!output[0]);
    assert(panels::getStatus(Panel::Left).fault == Fault::Power);
    assert(!panels::clearFault());
    panels::setPermission(false, 2); power::setMotionAllowed(false);
    assert(power::clearFault()); assert(panels::clearFault());
    power::setMotionAllowed(true); panels::setPermission(true, 3); runCycle(1001); assert(!output[0]);

    // Actual Controller forwarding preserves decode expiry while waiting.
    reset(); Controller controller;
    assert(controller.handleCommand({0x10, 2, 0}, 0, 0));
    assert(controller.handleCommand({0x14, 0, 2000}, 1, 100));
    auto command = controller.readManualPanel(Panel::Left, 100); assert(command);
    command->modeGeneration = 1; testNowMs = 100;
    assert(power::tryStart(power::Load::Wheel)); assert(panels::submit(*command));
    runCycle(500); assert(!output[0]);
    testNowMs = 500; power::confirmStopped(power::Load::Wheel);
    runCycle(600); assert(!output[0] && panels::getStatus(Panel::Left).commandExpired);
}
