// Exercise the actual task step/API and actual power guard using a simulated RTOS,
// clock and output driver. No scheduler timing or electrical behavior is simulated.
#include "../Controller/Src/wheel_task.cpp"
#include <cassert>
#include "Controller.hpp"

namespace {
int output;
bool failDriver;
}
bool WheelDriver::init(const Config& config) noexcept {
    mConfig = config; mReady = config.enabled; output = 0; return mReady;
}
bool WheelDriver::setDrive(std::int16_t duty) noexcept {
    assert(criticalDepth); // hardware writes must share revocation exclusion
    if (!mReady || failDriver) { output = 0; return false; }
    output = duty; return true;
}
void WheelDriver::disable() noexcept { output = 0; }

namespace {
// Synthetic configuration only.
const wheel::Config config{{true, 400, 60}, 100, 500};
power::Config budget() { return {2500, 400, 600, {1000, 700, 700}, {100, 200, 200}, true, power::Policy::CurrentBudget}; }
void reset() {
    testNowMs = 0; failDriver = false; reservation = false;
    power::init(budget()); wheel::init(config);
    power::setMotionAllowed(true); wheel::setPermission(true, 1);
}
void runCycle(std::uint32_t now) {
    testNowMs = now; taskENTER_CRITICAL(); step(); taskEXIT_CRITICAL();
    assert(criticalDepth == 0);
}
bool send(int duty, std::uint32_t now, std::uint32_t generation = 1) {
    testNowMs = now;
    return wheel::submit({static_cast<std::int16_t>(duty), now, 500, generation});
}
}
int main() {
    reset(); assert(send(400, 0)); runCycle(0); assert(output == 100);
    assert(power::getStatus().activeMask == 1);
    assert(send(400, 40)); runCycle(40); assert(output == 200);
    runCycle(100); // replacing commands cannot renew the power activity deadline
    assert(output == 0 && wheel::getStatus().fault == wheel::Fault::Power);
    assert(power::getStatus().fault == power::Fault::ActivityTimeout);
    assert(power::getStatus().activeMask == 0);
    assert(!wheel::clearFault());
    wheel::setPermission(false, 2); power::setMotionAllowed(false);
    assert(power::clearFault()); assert(wheel::clearFault());
    power::setMotionAllowed(true); wheel::setPermission(true, 3); runCycle(101);
    assert(output == 0); // no automatic replay

    reset(); assert(send(400, 0)); runCycle(0);
    wheel::emergencyDisable(); assert(output == 0); // no wait for next task cycle
    assert(!send(400, 1)); runCycle(1); assert(output == 0);
    wheel::setPermission(false, 2); assert(wheel::clearFault());

    reset(); assert(send(400, 0)); // still queued
    wheel::setPermission(true, 2); runCycle(0); assert(output == 0);
    assert(!send(400, 1, 1));
    assert(send(400, 1, 2)); runCycle(1); assert(output == 100);
    wheel::setPermission(false, 3); assert(output == 0);
    wheel::setPermission(true, 4); runCycle(2); assert(output == 0);

    reset(); power::setMotionAllowed(false);
    assert(send(400, 0)); runCycle(0);
    assert(output == 0 && wheel::getStatus().powerDenied);
    power::setMotionAllowed(true); runCycle(1); assert(output == 0); // denial does not retry
    assert(send(400, 2)); runCycle(2); assert(output == 100);
    power::setMotionAllowed(false); runCycle(3); assert(output == 0);
    power::setMotionAllowed(true); runCycle(4); assert(output == 0);

    reset(); assert(wheel::submit({400, 0, 20, 1})); runCycle(0); runCycle(20);
    assert(output == 0 && wheel::getStatus().commandExpired);
    assert(power::getStatus().activeMask == 0);

    reset(); failDriver = true; assert(send(400, 0)); runCycle(0);
    assert(output == 0 && wheel::getStatus().fault == wheel::Fault::Driver);
    assert(power::getStatus().activeMask == 0);

    failDriver = false;
    power::init(); wheel::init(); power::setMotionAllowed(true); wheel::setPermission(true, 1);
    assert(send(100, 0)); runCycle(0); assert(output == 50); // defaults permit commanded motion

    // A busy slot defers a fresh request, then starts it after release plus the gap.
    reservation = false; power::init(); wheel::init(config);
    power::setMotionAllowed(true); wheel::setPermission(true, 1);
    assert(power::tryStart(power::Load::LeftServo));
    assert(send(400, 1)); runCycle(1);
    assert(output == 0 && wheel::getStatus().waitingForPower);
    assert(!wheel::getStatus().powerDenied);
    testNowMs = 20; power::confirmStopped(power::Load::LeftServo);
    runCycle(119); assert(output == 0 && wheel::getStatus().waitingForPower);
    runCycle(120); assert(output == 100 && !wheel::getStatus().waitingForPower);

    // Waiting never refreshes the command deadline or bypasses mode cancellation.
    reservation = false; power::init(); wheel::init(config);
    power::setMotionAllowed(true); wheel::setPermission(true, 1);
    assert(power::tryStart(power::Load::RightServo));
    assert(wheel::submit({400, testNowMs, 20, 1}));
    runCycle(120); assert(wheel::getStatus().waitingForPower);
    runCycle(140); assert(output == 0 && wheel::getStatus().commandExpired);
    power::confirmStopped(power::Load::RightServo);
    runCycle(240); assert(output == 0); // expired command never starts later
    assert(send(400, 241));
    wheel::setPermission(false, 2); wheel::setPermission(true, 3);
    runCycle(241); assert(output == 0);
    // Feed a decoded manual command through Controller and the actual wheel mailbox.
    reservation = false; testNowMs = 0; failDriver = false;
    power::Config manualPower{};
    manualPower.maximumActivityMs[0] = Controller::commandTimeoutMs + 500U;
    wheel::Config manualWheel{};
    manualWheel.maximumRequestMs = Controller::commandTimeoutMs;
    power::init(manualPower); wheel::init(manualWheel);
    power::setMotionAllowed(true); wheel::setPermission(true, 1);
    Controller controller;
    assert(controller.handleCommand({static_cast<std::uint8_t>(cubeSatLink::CmdId::SetMode), 2, 0}, 0, 0));
    assert(controller.handleCommand({static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualYaw), 0, 100}, 1, 100));
    const auto yaw = controller.readManualYaw(100);
    assert(yaw);
    testNowMs = 100;
    assert(wheel::submit({yaw->dutyPermille, yaw->receivedAtMs, yaw->validForMs, 1}));
    runCycle(100); assert(output == 50);
    runCycle(Controller::commandTimeoutMs); assert(output == 100);
    runCycle(Controller::commandTimeoutMs + 1U); assert(output == 0); // expires from decode, not forwarding time

    const auto next = Controller::commandTimeoutMs + 102U;
    assert(controller.handleCommand({static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualYaw), 0, 100}, next, next));
    auto fresh = controller.readManualYaw(next);
    testNowMs = next;
    assert(wheel::submit({fresh->dutyPermille, fresh->receivedAtMs, fresh->validForMs, 1}));
    runCycle(next); assert(output == 50);
    assert(controller.handleCommand({static_cast<std::uint8_t>(cubeSatLink::CmdId::ManualYaw), 0, 0}, next, next + 1U));
    fresh = controller.readManualYaw(next + 1U);
    testNowMs = next + 1U;
    assert(wheel::submit({fresh->dutyPermille, fresh->receivedAtMs, fresh->validForMs, 1}));
    runCycle(next + 1U); assert(output == 0); // equal-timestamp explicit stop is honored

    // Soft ramp-down keeps power reservation until duty reaches zero, while emergency/permission still cut immediately.
    const wheel::Config softConfig{{true, 400, 60}, 100, 500, 25};
    reservation = false; power::init(); wheel::init(softConfig);
    power::setMotionAllowed(true); wheel::setPermission(true, 1);
    testNowMs = 0;
    assert(wheel::submit({100, 0, 40, 1, 0, true}));
    runCycle(0); assert(output == 100 && power::getStatus().activeMask == 1);
    runCycle(40); assert(output == 75 && wheel::getStatus().commandExpired && power::getStatus().activeMask == 1);
    runCycle(60); assert(output == 50 && power::getStatus().activeMask == 1);
    runCycle(80); assert(output == 25 && power::getStatus().activeMask == 1);
    runCycle(100); assert(output == 0 && power::getStatus().activeMask == 0);

    testNowMs = 200;
    assert(wheel::submit({100, 200, 500, 1, 0, true}));
    runCycle(200); assert(output == 100 && power::getStatus().activeMask == 1);
    testNowMs = 220;
    assert(wheel::submit({0, 220, 500, 1, 0, true}));
    runCycle(220); assert(output == 75 && power::getStatus().activeMask == 1);
    wheel::emergencyDisable();
    assert(output == 0 && power::getStatus().activeMask == 0);

    wheel::setPermission(false, 2); assert(wheel::clearFault());
    wheel::setPermission(true, 3);
    testNowMs = 350;
    assert(wheel::submit({100, 350, 500, 3, 0, true}));
    runCycle(350); assert(output == 100 && power::getStatus().activeMask == 1);
    testNowMs = 370;
    assert(wheel::submit({0, 370, 500, 3, 0, true}));
    runCycle(370); assert(output == 75 && power::getStatus().activeMask == 1);
    wheel::setPermission(false, 4);
    assert(output == 0 && power::getStatus().activeMask == 0);
}
