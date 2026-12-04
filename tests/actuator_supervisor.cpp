#include "Actuators.hpp"
#include "PanelDriver.hpp"
#include "task.h"
#include <cassert>

namespace {
int wheelOutput;
std::array<bool, 2> panelOutput{};
std::array<int, 2> panelAngle{};
}
bool WheelDriver::init(const Config& config) noexcept { mConfig = config; mReady = config.enabled; wheelOutput = 0; return mReady; }
bool WheelDriver::setDrive(std::int16_t duty) noexcept { assert(criticalDepth); wheelOutput = duty; return true; }
void WheelDriver::disable() noexcept { wheelOutput = 0; }
bool PanelDriver::init(const panels::Config& config) noexcept { mConfig = config; mReady = true; panelOutput = {}; panelAngle = {}; return true; }
bool PanelDriver::setPosition(panels::Panel panel, std::int16_t angle) noexcept {
    assert(criticalDepth); const auto i = static_cast<unsigned>(panel); panelOutput[i] = true; panelAngle[i] = angle; return true;
}
bool PanelDriver::setContinuousDrive(panels::Panel panel, std::int8_t direction) noexcept {
    assert(criticalDepth);
    if (direction < -1 || direction > 1) return false;
    panelOutput[static_cast<unsigned>(panel)] = true;
    return true;
}
void PanelDriver::disableChannel(panels::Panel panel) noexcept { panelOutput[static_cast<unsigned>(panel)] = false; }
void PanelDriver::disable() noexcept { panelOutput = {}; }

namespace {
using cubeSatLink::CmdId;
using Mode = Controller::Mode;
void reset() {
    taskCount = 0; testNowMs = 0;
    auto config = actuators::calibratedConfig();
    assert(config.power.policy == power::Policy::Staggered && config.wheel.driver.enabled);
    assert(config.panels.calibration[1].reversed);
    // This fixture exercises positional holding and staggered settling.
    config.panels.calibration[0].mode = panels::Mode::Positional;
    power::init(config.power); wheel::init(config.wheel); panels::init(config.panels);
}
bool send(actuators::Supervisor& supervisor, CmdId id, std::uint32_t now, std::uint8_t arg0 = 0, std::int16_t arg1 = 0) {
    testNowMs = now;
    return supervisor.handleCommand({static_cast<std::uint8_t>(id), arg0, arg1}, now, now);
}
void cycle(actuators::Supervisor& supervisor, std::uint32_t now) {
    testNowMs = now; supervisor.poll(now); runTask("wheel"); runTask("panels"); supervisor.poll(now);
}
void stopAndRecovery() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, 0, 2));
    assert(send(supervisor, CmdId::ManualYaw, 1, 0, 400));
    cycle(supervisor, 20); assert(wheelOutput == 200);
    assert(send(supervisor, CmdId::ManualPanel, 21, 0, 1000));
    cycle(supervisor, 40); assert(!panelOutput[0]);
    assert(send(supervisor, CmdId::StopMotion, 41));
    assert(controller.getMode() == Mode::Manual && wheelOutput == 0);
    assert(!supervisor.handleCommand({0x13, 0, 100}, 40, 41));
    assert(!send(supervisor, CmdId::ManualYaw, 41, 0, 100));
    cycle(supervisor, 60); assert(!panelOutput[0] && !wheelOutput);
    assert(send(supervisor, CmdId::ManualPanel, 61, 0, 1000));
    cycle(supervisor, 160); assert(panelOutput[0] && panelAngle[0] == 1000);
    assert(send(supervisor, CmdId::ManualPanel, 161, 0, 4000));
    cycle(supervisor, 180); assert(panelAngle[0] == 1200);
    assert(send(supervisor, CmdId::StopMotion, 181));
    assert(panelOutput[0] && panelAngle[0] == 1200);
    cycle(supervisor, 200); assert(power::getStatus().activeMask == 2);
    cycle(supervisor, 380); assert(power::getStatus().activeMask == 0);
    assert(panelAngle[0] == 1200 && panelOutput[0]);
    assert(!send(supervisor, CmdId::ClearFaults, 381)); // Manual recovery refused
    assert(send(supervisor, CmdId::EmergencyDisable, 382));
    assert(!panelOutput[0] && !wheelOutput && controller.getMode() == Mode::Safe);
    assert(!send(supervisor, CmdId::ClearFaults, 382)); // must be decoded after estop
    assert(send(supervisor, CmdId::GetStatus, 382)); // same-tick query allowed
    assert(send(supervisor, CmdId::EmergencyDisable, 382)); // repeated emergency never lost
    cycle(supervisor, 400);
    auto status = actuators::getStatus();
    assert(status.mode == Mode::Safe && status.wheel.fault == wheel::Fault::Emergency);
    assert(status.panels[0].fault == panels::Fault::Emergency);
    const auto wire = cubeSatLink::encodeActuatorStatus(actuators::diagnostics(status));
    const auto decoded = cubeSatLink::decodeActuatorStatus(std::as_bytes(std::span(wire)));
    assert(decoded && decoded->mode == 0 && decoded->wheelFault == 1 && decoded->panels[0].fault == 1);
    assert(send(supervisor, CmdId::ClearFaults, 401));
    cycle(supervisor, 420); assert(controller.getMode() == Mode::Safe && !wheelOutput && !panelOutput[0]);
    assert(!supervisor.handleCommand({0x10, 2, 0}, 400, 420)); // queued old activation rejected
    assert(send(supervisor, CmdId::SetMode, 421, 2)); cycle(supervisor, 440);
    assert(!wheelOutput && !panelOutput[0]);
    assert(send(supervisor, CmdId::ManualYaw, 441, 0, -400)); cycle(supervisor, 460); assert(!wheelOutput);
    cycle(supervisor, 500); assert(wheelOutput == -200); // emergency release also observes the shared gap
}
void powerFaultAndRefusals() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(!send(supervisor, CmdId::StopMotion, 0, 1));
    assert(!send(supervisor, CmdId::EmergencyDisable, 0, 0, 1));
    assert(!send(supervisor, CmdId::GetStatus, 0, 1));
    assert(!supervisor.handleCommand({0x16, 0, 0}, 1, 0)); // future
    assert(!supervisor.handleCommand({0x16, 0, 0}, 0, Controller::commandTimeoutMs)); // stale
    assert(send(supervisor, CmdId::SetMode, 0, 2));
    const auto maxActivityMs = actuators::calibratedConfig().power.maximumActivityMs[0];
    for (unsigned now = 1; now < 1U + maxActivityMs; now += 20) {
        assert(send(supervisor, CmdId::ManualYaw, now, 0, 100)); cycle(supervisor, now);
    }
    cycle(supervisor, 1U + maxActivityMs); assert(controller.getMode() == Mode::Safe);
    assert(power::getStatus().fault == power::Fault::ActivityTimeout && !wheelOutput);
    assert(send(supervisor, CmdId::ClearFaults, 2U + maxActivityMs));
    cycle(supervisor, 20U + maxActivityMs); assert(power::getStatus().fault == power::Fault::None);
    assert(controller.getMode() == Mode::Safe && !wheelOutput);

    reset(); Controller heldController; actuators::Supervisor held(heldController);
    assert(send(held, CmdId::SetMode, 0, 2)); assert(send(held, CmdId::ManualPanel, 1, 0, 0)); cycle(held, 20);
    assert(send(held, CmdId::SetMode, 21, 0)); cycle(held, 40);
    assert(!send(held, CmdId::ClearFaults, 41)); // settling slot must drain
    cycle(held, 220); assert(send(held, CmdId::ClearFaults, 221)); // healthy holding PWM retained
    assert(panelOutput[0] && heldController.getMode() == Mode::Safe);
    cycle(held, 240); const auto s = actuators::getStatus();
    assert(s.power.activeMask == 0 && s.panels[0].outputActive);

    auto invalidBudget = actuators::calibratedConfig().power;
    invalidBudget.maximumActivityMs[0] = 0;
    power::init(invalidBudget);
    assert(!send(held, CmdId::ClearFaults, 241)); // configuration faults require a configuration fix
}
void automaticYaw() {
    reset();
    Controller controller;
    actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, 10, 1));
    light::Sample sample{};
    sample.estimate.valid = true;
    sample.estimate.coarseDirection = light::Direction::Right;
    const auto stepAuto = [&](std::uint32_t now, std::uint32_t captured) {
        testNowMs = now;
        sample.capturedAtMs = captured;
        supervisor.poll(now, &sample);
        runTask("wheel");
        return actuators::getStatus().autoYawState;
    };
    assert(stepAuto(20, 10) == AutoYawState::Inhibited && !wheelOutput);
    assert(stepAuto(40, 30) == AutoYawState::Acquiring && wheelOutput > 0);
    assert(!send(supervisor, CmdId::ManualYaw, 41, 0, -100));
    assert(stepAuto(89, 30) == AutoYawState::Acquiring && wheelOutput > 0);
    testNowMs = 90;
    runTask("wheel");
    assert(!wheelOutput); // The original frame expires even without another supervisor poll.
    assert(stepAuto(90, 30) == AutoYawState::Inhibited && !wheelOutput);
    assert(stepAuto(290, 285) == AutoYawState::Acquiring && wheelOutput > 0);
    assert(send(supervisor, CmdId::StopMotion, 291));
    assert(stepAuto(310, 305) == AutoYawState::Inhibited && !wheelOutput);
    assert(send(supervisor, CmdId::SetMode, 320, 1));
    assert(stepAuto(330, 315) == AutoYawState::Inhibited && !wheelOutput);
    assert(stepAuto(400, 395) == AutoYawState::Acquiring && wheelOutput > 0);
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.estimate.frontUsable = true;
    assert(stepAuto(420, 415) == AutoYawState::Aligned && !wheelOutput);
    const auto diagnostics = actuators::diagnostics(actuators::getStatus());
    assert((diagnostics.wheelFlags >> cubeSatLink::autoYawStateShift) ==
           static_cast<unsigned>(AutoYawState::Aligned));
    assert(send(supervisor, CmdId::SetMode, 421, 3));
    assert(stepAuto(440, 435) == AutoYawState::Inactive && !wheelOutput);
}
void fusedYaw() {
    reset();
    Controller controller;
    actuators::Supervisor supervisor(
        controller, actuators::calibratedAutoPanelConfig(actuators::calibratedConfig().panels), true);
    assert(send(supervisor, CmdId::SetMode, 10, 1));
    light::Sample sample{};
    sample.estimate.valid = true;
    sample.estimate.frontUsable = true;
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.capturedAtMs = 19;
    YawRateSample rate{10, -2000};
    testNowMs = 20;
    supervisor.poll(20, &sample, &rate);
    runTask("wheel");
    assert(!wheelOutput && actuators::getStatus().autoYawState == AutoYawState::Inhibited);
    rate.capturedAtMs = 39;
    testNowMs = 40;
    supervisor.poll(40, &sample, &rate);
    runTask("wheel");
    assert(wheelOutput > 0 && actuators::getStatus().autoYawState == AutoYawState::Acquiring);
    testNowMs = 79;
    runTask("wheel");
    assert(!wheelOutput); // The older light scan expires before the gyro sample.
}
void automaticPanels() {
    reset();
    Controller controller;
    auto config = actuators::calibratedAutoPanelConfig(actuators::calibratedConfig().panels);
    config.mountingOffsetsCdeg[1] = -100;
    actuators::Supervisor supervisor(controller, config);
    assert(send(supervisor, CmdId::SetMode, 10, 1));
    light::Sample sample{};
    sample.estimate.valid = true;
    sample.estimate.frontUsable = true;
    sample.estimate.coarseDirection = light::Direction::Front;
    sample.estimate.verticalPermille = 600;
    const auto stepPanels = [&](std::uint32_t now, std::uint32_t captured) {
        testNowMs = now;
        sample.capturedAtMs = captured;
        supervisor.poll(now, &sample);
        runTask("panels");
    };
    stepPanels(20, 10);
    assert(!panelOutput[0] && !panelOutput[1]); // Frame must postdate arming.
    stepPanels(40, 35);
    assert(!wheelOutput && (panelOutput[0] != panelOutput[1]));
    const unsigned first = panelOutput[0] ? 0 : 1;
    const unsigned waiting = 1 - first;
    assert(panelAngle[first] == (first == 0 ? 1500 : 1400));
    // Drain settling and the power gap without another supervisor poll.
    testNowMs = 240;
    runTask("panels");
    testNowMs = 340;
    runTask("panels");
    assert(!panelOutput[waiting] && panels::getStatus(static_cast<panels::Panel>(waiting)).commandExpired);
    stepPanels(360, 355);
    assert(panelAngle[waiting] == (waiting == 0 ? 1500 : 1400) && panelOutput[waiting]);
    sample.estimate.verticalPermille = -600;
    stepPanels(380, 375);
    const auto held = panelAngle;
    assert(send(supervisor, CmdId::StopMotion, 381));
    stepPanels(400, 395);
    assert(panelAngle == held && panelOutput[0] && panelOutput[1]);
    assert(send(supervisor, CmdId::SetMode, 410, 1));
    stepPanels(420, 415);
    assert(panels::getStatus(panels::Panel::Left).targetAngleCdeg == -1500);
    assert(panels::getStatus(panels::Panel::Right).targetAngleCdeg == -1600);
    sample.estimate.horizontalPermille = 100;
    const auto beforeYaw = panelAngle;
    stepPanels(440, 435);
    assert(panelAngle == beforeYaw);
}
void yawWaitsForPanel() {
    reset();
    Controller controller;
    actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, 1, 1));
    light::Sample sample{};
    sample.estimate.valid = true;
    sample.estimate.frontUsable = true;
    sample.estimate.coarseDirection = light::Direction::Front;
    const auto step = [&](std::uint32_t now) {
        testNowMs = now;
        sample.capturedAtMs = now - 1;
        supervisor.poll(now, &sample);
        runTask("wheel");
        runTask("panels");
    };
    step(20);
    assert(panelOutput[0] != panelOutput[1]);

    // The lamp moves while the first panel owns its settling reservation.
    sample.estimate.horizontalPermille = 120;
    for (std::uint32_t now = 40; now < 320; now += 20) {
        step(now);
        const auto status = wheel::getStatus();
        assert(!wheelOutput && status.waitingForPower && !status.driveStartedAtMs);
    }
    step(320);
    assert(wheelOutput && wheel::getStatus().driveStartedAtMs == 320);
    for (std::uint32_t now = 340; now < 620; now += 20) {
        step(now);
        assert(wheelOutput && wheel::getStatus().driveStartedAtMs == 320);
    }
    step(620);
    assert(!wheelOutput);
}
void wrap() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, UINT32_MAX - 20, 2));
    assert(send(supervisor, CmdId::ManualYaw, UINT32_MAX - 10, 0, 100));
    cycle(supervisor, UINT32_MAX - 5); assert(wheelOutput);
    assert(send(supervisor, CmdId::StopMotion, UINT32_MAX - 4)); assert(!wheelOutput);
    assert(!supervisor.handleCommand({0x13, 0, 100}, UINT32_MAX - 5, 0));
    assert(send(supervisor, CmdId::ManualYaw, 1, 0, 100)); cycle(supervisor, 100); assert(wheelOutput);
}
void manualYawRateStop() {
    for (const bool explicitZero : {false, true}) {
        reset();
        Controller controller;
        actuators::Supervisor supervisor(
            controller, actuators::calibratedAutoPanelConfig(actuators::calibratedConfig().panels), true);
        const auto tick = [&](std::uint32_t now, const YawRateSample* rate) {
            testNowMs = now;
            supervisor.poll(now, nullptr, rate);
            runTask("wheel");
        };
        assert(send(supervisor, CmdId::SetMode, 0, 2));
        const std::int16_t turn = explicitZero ? 850 : -850;
        assert(send(supervisor, CmdId::ManualYaw, 1, 0, turn));
        tick(20, nullptr);
        assert(wheelOutput * turn > 0);

        const std::uint32_t stoppedAt = explicitZero ? 100 : 501;
        if (explicitZero) assert(send(supervisor, CmdId::ManualYaw, stoppedAt, 0, 0));
        // A pre-stop sample cannot drive the correction. The shared power gap starts at release.
        YawRateSample rate{stoppedAt - 1, turn > 0 ? -1000 : 1000};
        tick(stoppedAt, &rate);
        assert(!wheelOutput);
        for (auto now = stoppedAt + 20; now <= stoppedAt + 100; now += 20) {
            rate.capturedAtMs = now;
            tick(now, &rate);
        }
        assert(wheelOutput * turn > 0); // Opposes the measured reverse motion.
        rate = {stoppedAt + 120, 0};
        tick(stoppedAt + 120, &rate);
        assert(!wheelOutput);
        rate = {stoppedAt + 220, turn > 0 ? -1000 : 1000};
        tick(rate.capturedAtMs, &rate);
        assert(wheelOutput * turn > 0);

        if (explicitZero) {
            assert(send(supervisor, CmdId::StopMotion, stoppedAt + 221));
            rate.capturedAtMs = stoppedAt + 340;
            tick(rate.capturedAtMs, &rate);
            assert(!wheelOutput);
        } else {
            rate.capturedAtMs = stoppedAt + 380;
            tick(rate.capturedAtMs, &rate);
            assert(wheelOutput);
            testNowMs = stoppedAt + 400;
            runTask("wheel"); // The window expires independently of the supervisor.
            assert(!wheelOutput);
            rate.capturedAtMs = stoppedAt + 420;
            tick(rate.capturedAtMs, &rate);
            assert(!wheelOutput);
        }
    }
}
void manualSoftRampDown() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, 0, 2));

    // Manual yaw 0 ramps down by 10 permille per 20 ms and releases power at 0.
    assert(send(supervisor, CmdId::ManualYaw, 1, 0, 100));
    cycle(supervisor, 20); assert(wheelOutput == 100);
    assert(send(supervisor, CmdId::ManualYaw, 21, 0, 0));
    for (int expected = 90, now = 40; expected > 0; expected -= 10, now += 20) {
        cycle(supervisor, static_cast<std::uint32_t>(now));
        assert(wheelOutput == expected && power::getStatus().activeMask == 1);
    }
    cycle(supervisor, 220);
    assert(wheelOutput == 0 && power::getStatus().activeMask == 0);

    // A full-duty command expires after 500 ms and completes ramp-down without ActivityTimeout.
    assert(send(supervisor, CmdId::ManualYaw, 350, 0, 1000));
    for (std::uint32_t now = 360; now <= 440; now += 20) cycle(supervisor, now);
    assert(wheelOutput == 1000);
    cycle(supervisor, 840); assert(wheelOutput == 1000);
    for (int expected = 990, now = 860; expected > 0; expected -= 10, now += 20) {
        cycle(supervisor, static_cast<std::uint32_t>(now));
        assert(wheelOutput == expected);
        assert(power::getStatus().activeMask == 1 && power::getStatus().fault == power::Fault::None);
    }
    cycle(supervisor, 2840);
    assert(wheelOutput == 0 && power::getStatus().activeMask == 0);
    assert(controller.getMode() == Mode::Manual && power::getStatus().fault == power::Fault::None);

    // StopMotion and mode changes still cut output immediately mid-ramp-down.
    assert(send(supervisor, CmdId::ManualYaw, 5500, 0, 200));
    cycle(supervisor, 5520); assert(wheelOutput == 200);
    assert(send(supervisor, CmdId::ManualYaw, 5521, 0, 0));
    cycle(supervisor, 5540); assert(wheelOutput == 190);
    assert(send(supervisor, CmdId::StopMotion, 5541));
    assert(wheelOutput == 0 && power::getStatus().activeMask == 0);

    assert(send(supervisor, CmdId::ManualYaw, 5700, 0, 200));
    cycle(supervisor, 5720); assert(wheelOutput == 200);
    assert(send(supervisor, CmdId::ManualYaw, 5721, 0, 0));
    cycle(supervisor, 5740); assert(wheelOutput == 190);
    assert(send(supervisor, CmdId::SetMode, 5741, 3));
    assert(wheelOutput == 0 && power::getStatus().activeMask == 0);
}
}
int main() {
    automaticYaw();
    fusedYaw();
    automaticPanels();
    yawWaitsForPanel();
    stopAndRecovery();
    powerFaultAndRefusals();
    wrap();
    manualSoftRampDown();
    manualYawRateStop();
}
