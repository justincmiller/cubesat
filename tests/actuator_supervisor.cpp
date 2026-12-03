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
void PanelDriver::disable() noexcept { panelOutput = {}; }

namespace {
using cubeSatLink::CmdId;
using Mode = Controller::Mode;
void reset() {
    taskCount = 0; testNowMs = 0;
    const auto config = actuators::calibratedConfig();
    assert(config.power.policy == power::Policy::Staggered && config.wheel.driver.enabled);
    assert(config.panels.calibration[1].reversed);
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
    assert(send(supervisor, CmdId::ManualYaw, 1, 0, 100));
    cycle(supervisor, 20); assert(wheelOutput == 50);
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
    assert(send(supervisor, CmdId::ManualYaw, 441, 0, -100)); cycle(supervisor, 460); assert(!wheelOutput);
    cycle(supervisor, 500); assert(wheelOutput == -50); // emergency release also observes the shared gap
}
void powerFaultAndRefusals() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(!send(supervisor, CmdId::StopMotion, 0, 1));
    assert(!send(supervisor, CmdId::EmergencyDisable, 0, 0, 1));
    assert(!send(supervisor, CmdId::GetStatus, 0, 1));
    assert(!supervisor.handleCommand({0x16, 0, 0}, 1, 0)); // future
    assert(!supervisor.handleCommand({0x16, 0, 0}, 0, 500)); // stale
    assert(send(supervisor, CmdId::SetMode, 0, 2));
    for (unsigned now = 1; now < 1001; now += 20) {
        assert(send(supervisor, CmdId::ManualYaw, now, 0, 100)); cycle(supervisor, now);
    }
    cycle(supervisor, 1001); assert(controller.getMode() == Mode::Safe);
    assert(power::getStatus().fault == power::Fault::ActivityTimeout && !wheelOutput);
    assert(send(supervisor, CmdId::ClearFaults, 1002));
    cycle(supervisor, 1020); assert(power::getStatus().fault == power::Fault::None);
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
void wrap() {
    reset(); Controller controller; actuators::Supervisor supervisor(controller);
    assert(send(supervisor, CmdId::SetMode, UINT32_MAX - 20, 2));
    assert(send(supervisor, CmdId::ManualYaw, UINT32_MAX - 10, 0, 100));
    cycle(supervisor, UINT32_MAX - 5); assert(wheelOutput);
    assert(send(supervisor, CmdId::StopMotion, UINT32_MAX - 4)); assert(!wheelOutput);
    assert(!supervisor.handleCommand({0x13, 0, 100}, UINT32_MAX - 5, 0));
    assert(send(supervisor, CmdId::ManualYaw, 1, 0, 100)); cycle(supervisor, 100); assert(wheelOutput);
}
}
int main() { stopAndRecovery(); powerFaultAndRefusals(); wrap(); }
