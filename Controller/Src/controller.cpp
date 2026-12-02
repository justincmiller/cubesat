#include "controller.h"

#include "main.h"
#include "FreeRTOS.h"
#include "task.h"

#ifdef CUBESAT_IMU_ENABLED
#include <cstdio>
#include "imu.h"
#include "usart.h"
#endif

namespace {
#ifdef CUBESAT_IMU_ENABLED
constexpr auto stack_depth = 384U;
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
constexpr auto stack_depth = 256U;
#endif
constexpr UBaseType_t priority = 24; // Matches the CubeMX CMSIS-RTOS2 normal priority.

void RunController(void *) {
    // Half a second in kernel ticks, rounded up to a whole tick.
    constexpr auto delay_ticks = (configTICK_RATE_HZ + 1U) / 2U;

    auto next_wake = xTaskGetTickCount();
    while (true) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
#ifdef CUBESAT_IMU_ENABLED
        ReportImu();
#endif
        vTaskDelayUntil(&next_wake, delay_ticks);
    }
}
} // namespace

extern "C" void Controller_Init(void) {
#ifdef CUBESAT_IMU_ENABLED
    imu::Init();
#endif
    if (xTaskCreate(RunController, "controller", stack_depth, nullptr, priority, nullptr) != pdPASS) {
        Error_Handler();
    }
}
