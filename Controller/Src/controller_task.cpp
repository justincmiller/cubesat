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
constexpr auto kStackWords = 384U;
constexpr std::uint32_t kImuReportDivisor = 5U; // Report every 500 ms.
constexpr std::uint32_t uart_timeout_ms = 25;

void ReportImu() {
    imu::Sample sample{};
    char line[160];
    int length;
    if (imu::ReadLatest(sample)) {
        const auto &a = sample.accel_counts;
        const auto &g = sample.gyro_counts;
        const auto &q = sample.quaternion_q30;
        length = std::snprintf(line, sizeof(line),
                               "IMU %s n=%lu t_ms=%lu accel=%d,%d,%d gyro=%d,%d,%d q30=%ld,%ld,%ld,%ld\r\n",
                               sample.has_quaternion ? "dmp" : "raw",
                               static_cast<unsigned long>(sample.sequence),
                               static_cast<unsigned long>(sample.data_ready_ms),
                               a[0], a[1], a[2], g[0], g[1], g[2],
                               static_cast<long>(q[0]), static_cast<long>(q[1]),
                               static_cast<long>(q[2]), static_cast<long>(q[3]));
    } else {
        length = std::snprintf(line, sizeof(line), "IMU waiting for a fresh frame\r\n");
    }
    if (length > 0 && static_cast<unsigned>(length) < sizeof(line)) {
        HAL_UART_Transmit(&huart2, reinterpret_cast<const std::uint8_t *>(line),
                          static_cast<std::uint16_t>(length), uart_timeout_ms);
    }
}
#else
constexpr auto kStackWords = 256U;
#endif

constexpr UBaseType_t kPriority = 24U;
constexpr UBaseType_t kMaxCommandsPerCycle = 16U;
constexpr TickType_t kLoopPeriod    = pdMS_TO_TICKS(100U);
constexpr std::uint32_t kLedDivisor = 10U; // 10 * 100 ms = 1 s heartbeat blink

void RunController(void*) {
    Controller controller;
    CubeSatLink::TelemetryPayload telem{};
    telem.bus_mv = 3300U;

    std::uint32_t loop_count = 0U;
    std::uint32_t mode_generation = 0U;
    auto next_wake = xTaskGetTickCount();

    for (;;) {
        // Bound command processing so a sustained RX stream cannot starve the heartbeat.
        for (UBaseType_t i = 0; i < kMaxCommandsPerCycle; ++i) {
            const auto cmd = CommsTask::receive_command(0U);
            if (!cmd) {
                break;
            }
            const auto old_mode = controller.GetMode();
            if (controller.HandleCommand(cmd->payload, cmd->decoded_at_ms, HAL_GetTick())) {
                if (controller.GetMode() != old_mode) {
                    wheel::SetPermission(false, ++mode_generation);
                    power::SetMotionAllowed(false);
                }
                HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
            }
        }

        power::Poll();
        if (power::GetStatus().fault != power::Fault::None || wheel::GetStatus().fault != wheel::Fault::None) {
            if (controller.GetMode() != Controller::Mode::Safe) {
                wheel::SetPermission(false, ++mode_generation);
                power::SetMotionAllowed(false);
                controller.EnterSafe(HAL_GetTick());
            }
        }
        power::SetMotionAllowed(controller.GetMode() == Controller::Mode::Auto ||
                                controller.GetMode() == Controller::Mode::Manual);
        wheel::SetPermission(controller.GetMode() == Controller::Mode::Auto ||
                             controller.GetMode() == Controller::Mode::Manual, mode_generation);
        const auto manual = controller.ReadManualSetpoints(HAL_GetTick());
        telem.mode = static_cast<std::uint8_t>(controller.GetMode());
        telem.roll_cdeg = manual ? manual->roll_cdeg : 0;
        telem.pitch_cdeg = manual ? manual->pitch_cdeg : 0;

        light::SetActive(controller.GetMode() == Controller::Mode::Auto ||
                         controller.GetMode() == Controller::Mode::Manual);
        light::Sample light_sample{};
        const bool light_valid = light::ReadLatest(light_sample);
        // Existing wire format has no validity field. Zero represents unavailable/dark;
        // control consumers must use ReadLatest and front_usable instead.
        for (unsigned i = 0; i < 4; ++i)
            telem.ldr_front[i] = light_valid ? light_sample.raw.counts[i] : 0;
        telem.yaw_cdeg = 0; // No measured yaw is available in this build.

        (void)CommsTask::publish_telemetry(telem);

#ifdef CUBESAT_IMU_ENABLED
        if ((loop_count % kImuReportDivisor) == 0U) {
            ReportImu();
        }
#endif
        ++loop_count;
        if ((loop_count % kLedDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        vTaskDelayUntil(&next_wake, kLoopPeriod);
    }
}

} // namespace

extern "C" void Controller_Init(void) {
    power::Init(); // One actuator at a time, with a settling gap.
    wheel::Init(); // Command-driven PWM, bounded by the shared activity scheduler.
    light::Init();
#ifdef CUBESAT_IMU_ENABLED
    imu::Init();
#endif
    if (xTaskCreate(RunController, "controller", kStackWords, nullptr, kPriority, nullptr) != pdPASS) {
        Error_Handler();
    }
}
