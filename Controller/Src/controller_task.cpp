/**
 * @file controller_task.cpp
 * @brief Controller task for mode selection, manual command state and bench telemetry.
 */
#include "controller_task.h"

#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"
#include "comms_task.h"
#include "Controller.hpp"
#include "light_detection.h"
#include "power_guard.h"
#include "wheel_task.h"
#include "panel_task.h"
#include "Actuators.hpp"
#include "main.h"
#include "task.h"

#include <cstdint>

#ifdef CUBESAT_IMU_ENABLED
#include <cstdio>
#include "ImuMath.hpp"
#include "imu.h"
#include "usart.h"
#endif

namespace {

#ifdef CUBESAT_IMU_ENABLED
constexpr auto stackWords = 512U;
constexpr std::uint32_t imuReportDivisor = 25U; // Report every 500 ms.
constexpr std::uint32_t uartTimeoutMs = 25;

void reportImu(const imu::Sample &sample, bool valid) {
    char line[160];
    int length;
    if (valid) {
        const auto &a = sample.accelCounts;
        const auto &g = sample.gyroCounts;
        const auto &q = sample.quaternionQ30;
        length = std::snprintf(line, sizeof(line),
                               "IMU %s n=%lu t_ms=%lu accel=%d,%d,%d gyro=%d,%d,%d q30=%ld,%ld,%ld,%ld\r\n",
                               sample.hasQuaternion ? "dmp" : "raw",
                               static_cast<unsigned long>(sample.sequence),
                               static_cast<unsigned long>(sample.dataReadyMs),
                               a[0], a[1], a[2], g[0], g[1], g[2],
                               static_cast<long>(q[0]), static_cast<long>(q[1]),
                               static_cast<long>(q[2]), static_cast<long>(q[3]));
    } else {
        imu::Diagnostic diag{};
        imu::getDiagnostic(diag);
        length = std::snprintf(
            line, sizeof(line),
            "IMU waiting stage=%s id68=0x%02X id69=0x%02X i2cErr=0x%lX drv=%d irq=%lu\r\n",
            diag.stage ? diag.stage : "?", static_cast<unsigned>(diag.whoAmI68),
            static_cast<unsigned>(diag.whoAmI69), static_cast<unsigned long>(diag.i2cError),
            diag.driverCode, static_cast<unsigned long>(diag.irqCount));
    }
    if (length > 0 && static_cast<unsigned>(length) < sizeof(line)) {
        HAL_UART_Transmit(&huart2, reinterpret_cast<const std::uint8_t *>(line),
                          static_cast<std::uint16_t>(length), uartTimeoutMs);
    }
}
#else
constexpr auto stackWords = 384U;
#endif

constexpr UBaseType_t priority = 24U;
constexpr UBaseType_t maxCommandsPerCycle = 16U;
constexpr TickType_t loopPeriod = pdMS_TO_TICKS(20U);
constexpr std::uint32_t telemetryDivisor = 5U; // 100 ms snapshot
constexpr std::uint32_t ledDivisor = 50U; // 1 s heartbeat

void runController(void*) {
    Controller controller;
    cubeSatLink::TelemetryPayload telem{};

    std::uint32_t loopCount = 0U;
#ifdef CUBESAT_IMU_ENABLED
    actuators::Supervisor supervisor(controller,
        actuators::calibratedAutoPanelConfig(actuators::calibratedConfig().panels), true);
#else
    actuators::Supervisor supervisor(controller);
#endif
    auto nextWake = xTaskGetTickCount();

    for (;;) {
        bool statusRequested = false;
        // Bound command processing so a sustained RX stream cannot starve the heartbeat.
        for (UBaseType_t i = 0; i < maxCommandsPerCycle; ++i) {
            const auto cmd = commsTask::receiveCommand(0U);
            if (!cmd) {
                break;
            }
            const bool accepted = supervisor.handleCommand(cmd->payload, cmd->decodedAtMs, HAL_GetTick());
            const auto id = static_cast<cubeSatLink::CmdId>(cmd->payload.cmdId);
            if (id == cubeSatLink::CmdId::SetMode ||
                id == cubeSatLink::CmdId::StopMotion || id == cubeSatLink::CmdId::EmergencyDisable ||
                id == cubeSatLink::CmdId::ClearFaults || id == cubeSatLink::CmdId::GetStatus) {
                (void)commsTask::publishCommandResult(cmd->payload.cmdId, accepted);
                if (accepted && id == cubeSatLink::CmdId::GetStatus) statusRequested = true;
            }
            if (accepted) HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }
        light::setActive(controller.getMode() == Controller::Mode::Auto ||
                         controller.getMode() == Controller::Mode::Manual);
        light::Sample lightSample{};
        bool lightValid = light::readLatest(lightSample);
        const YawRateSample* yawRate = nullptr;
#ifdef CUBESAT_IMU_ENABLED
        imu::Sample imuSample{};
        const bool imuValid = imu::readLatest(imuSample);
        // Provisional mounting: sensor +Z measures rightward body yaw.
        constexpr unsigned yawGyroAxis = 2;
        constexpr int rightYawGyroSign = 1;
        constexpr std::int32_t gyroFullScaleCdegPerSec = 200000;
        constexpr std::int32_t gyroCountsPerFullScale = 32768;
        // Reduce the scale first so the fixed-point multiplication fits in int32_t.
        const auto rightRate = rightYawGyroSign * imuSample.gyroCounts[yawGyroAxis] *
                               (gyroFullScaleCdegPerSec / 32) / (gyroCountsPerFullScale / 32);
        const YawRateSample rateSample{imuSample.dataReadyMs, rightRate};
        if (imuValid) yawRate = &rateSample;
#endif
        supervisor.poll(HAL_GetTick(), lightValid ? &lightSample : nullptr, yawRate);
        if (controller.getMode() == Controller::Mode::Safe) {
            light::setActive(false);
            lightValid = false;
        }
        if (statusRequested) {
            (void)commsTask::publishActuatorStatus(cubeSatLink::encodeActuatorStatus(actuators::diagnostics(actuators::getStatus())));
        }
        if ((loopCount % telemetryDivisor) == 0U) {
            telem.mode = static_cast<std::uint8_t>(controller.getMode());
#ifdef CUBESAT_IMU_ENABLED
            imu::EulerAnglesCdeg angles{};
            if (imuValid && imuSample.hasQuaternion &&
                imu::quaternionQ30ToEulerCdeg(imuSample.quaternionQ30, angles)) {
                telem.pitchCdeg = angles.pitchCdeg;
                telem.rollCdeg = angles.rollCdeg;
                telem.yawCdeg = angles.yawCdeg;
            } else {
                telem.pitchCdeg = 0;
                telem.rollCdeg = 0;
                telem.yawCdeg = 0;
            }
#else
            const auto manual = controller.readManualSetpoints(HAL_GetTick());
            telem.rollCdeg = manual ? manual->rollCdeg : 0;
            telem.pitchCdeg = manual ? manual->pitchCdeg : 0;
            telem.yawCdeg = 0; // No measured yaw is available in this build.
#endif

            // Existing wire format has no validity field. Zero represents unavailable/dark;
            // control consumers must use readLatest and frontUsable instead.
            for (unsigned i = 0; i < cubeSatLink::numLDR; ++i)
                telem.ldrFront[i] = lightValid ? lightSample.raw.counts[i] : 0;

            (void)commsTask::publishTelemetry(telem);

#ifdef CUBESAT_IMU_ENABLED
            // Leave synchronous USART2 bench logging out of the Auto control cadence.
            if (controller.getMode() != Controller::Mode::Auto && (loopCount % imuReportDivisor) == 0U) {
                reportImu(imuSample, imuValid);
            }
#endif
        }
        ++loopCount;
        if ((loopCount % ledDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        const auto tick = xTaskGetTickCount();
        if (tick - nextWake >= loopPeriod) nextWake = tick;
        vTaskDelayUntil(&nextWake, loopPeriod);
    }
}

} // namespace

extern "C" void Controller_Init(void) {
    const auto config = actuators::calibratedConfig();
    power::init(config.power);
    wheel::init(config.wheel);
    panels::init(config.panels);
    light::init();
#ifdef CUBESAT_IMU_ENABLED
    imu::init();
#endif
    if (xTaskCreate(runController, "controller", stackWords, nullptr, priority, nullptr) != pdPASS) {
        Error_Handler();
    }
}
