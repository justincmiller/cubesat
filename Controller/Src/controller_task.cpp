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
#include "main.h"
#include "task.h"

#include <cstdint>

#ifdef CUBESAT_IMU_ENABLED
#include <cstdio>
#include "imu.h"
#include "usart.h"
#endif

namespace {

#ifdef CUBESAT_IMU_ENABLED
constexpr auto stackWords = 384U;
constexpr std::uint32_t imuReportDivisor = 5U; // Report every 500 ms.
constexpr std::uint32_t uartTimeoutMs = 25;

void reportImu() {
    imu::Sample sample{};
    char line[160];
    int length;
    if (imu::readLatest(sample)) {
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
        length = std::snprintf(line, sizeof(line), "IMU waiting for a fresh frame\r\n");
    }
    if (length > 0 && static_cast<unsigned>(length) < sizeof(line)) {
        HAL_UART_Transmit(&huart2, reinterpret_cast<const std::uint8_t *>(line),
                          static_cast<std::uint16_t>(length), uartTimeoutMs);
    }
}
#else
constexpr auto stackWords = 256U;
#endif

constexpr UBaseType_t priority = 24U;
constexpr UBaseType_t maxCommandsPerCycle = 16U;
constexpr TickType_t loopPeriod    = pdMS_TO_TICKS(100U);
constexpr std::uint32_t ledDivisor = 10U; // 10 * 100 ms = 1 s heartbeat blink

void runController(void*) {
    Controller controller;
    cubeSatLink::TelemetryPayload telem{};
    telem.busMv = 3300U;

    std::uint32_t loopCount = 0U;
    std::uint32_t modeGeneration = 0U;
    std::optional<Controller::ManualYawSetpoint> forwardedYaw;
    auto nextWake = xTaskGetTickCount();

    for (;;) {
        // Bound command processing so a sustained RX stream cannot starve the heartbeat.
        for (UBaseType_t i = 0; i < maxCommandsPerCycle; ++i) {
            const auto cmd = commsTask::receiveCommand(0U);
            if (!cmd) {
                break;
            }
            const auto oldMode = controller.getMode();
            if (controller.handleCommand(cmd->payload, cmd->decodedAtMs, HAL_GetTick())) {
                if (controller.getMode() != oldMode) {
                    wheel::setPermission(false, ++modeGeneration);
                    power::setMotionAllowed(false);
                }
                HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            }
        }

        power::poll();
        if (power::getStatus().fault != power::Fault::None || wheel::getStatus().fault != wheel::Fault::None) {
            if (controller.getMode() != Controller::Mode::Safe) {
                wheel::setPermission(false, ++modeGeneration);
                power::setMotionAllowed(false);
                controller.enterSafe(HAL_GetTick());
            }
        }
        power::setMotionAllowed(controller.getMode() == Controller::Mode::Auto ||
                                controller.getMode() == Controller::Mode::Manual);
        wheel::setPermission(controller.getMode() == Controller::Mode::Auto ||
                             controller.getMode() == Controller::Mode::Manual, modeGeneration);
        const auto yaw = controller.readManualYaw(HAL_GetTick());
        if (!yaw) forwardedYaw.reset();
        else if (!forwardedYaw || forwardedYaw->receivedAtMs != yaw->receivedAtMs ||
                 forwardedYaw->dutyPermille != yaw->dutyPermille) {
            // Forward once; preserve reception time, including while waiting for a slot.
            (void)wheel::submit({yaw->dutyPermille, yaw->receivedAtMs, yaw->validForMs, modeGeneration});
            forwardedYaw = yaw;
        }
        const auto manual = controller.readManualSetpoints(HAL_GetTick());
        telem.mode = static_cast<std::uint8_t>(controller.getMode());
        telem.rollCdeg = manual ? manual->rollCdeg : 0;
        telem.pitchCdeg = manual ? manual->pitchCdeg : 0;

        light::setActive(controller.getMode() == Controller::Mode::Auto ||
                         controller.getMode() == Controller::Mode::Manual);
        light::Sample lightSample{};
        const bool lightValid = light::readLatest(lightSample);
        // Existing wire format has no validity field. Zero represents unavailable/dark;
        // control consumers must use readLatest and frontUsable instead.
        for (unsigned i = 0; i < 4; ++i)
            telem.ldrFront[i] = lightValid ? lightSample.raw.counts[i] : 0;
        telem.yawCdeg = 0; // No measured yaw is available in this build.

        (void)commsTask::publishTelemetry(telem);

#ifdef CUBESAT_IMU_ENABLED
        if ((loopCount % imuReportDivisor) == 0U) {
            reportImu();
        }
#endif
        ++loopCount;
        if ((loopCount % ledDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        vTaskDelayUntil(&nextWake, loopPeriod);
    }
}

} // namespace

extern "C" void Controller_Init(void) {
    power::init(); // One actuator at a time, with a settling gap.
    wheel::init(); // Command-driven PWM, bounded by the shared activity scheduler.
    light::init();
#ifdef CUBESAT_IMU_ENABLED
    imu::init();
#endif
    if (xTaskCreate(runController, "controller", stackWords, nullptr, priority, nullptr) != pdPASS) {
        Error_Handler();
    }
}
