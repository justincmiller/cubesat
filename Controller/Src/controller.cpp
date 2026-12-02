/**
 * @file controller.cpp
 * @brief Link-test controller task: handles ground commands and publishes observable telemetry.
 */
#include "controller.h"

#include "CubeSatLink_defs.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "comms_task.h"
#include "main.h"
#include "task.h"

#include <cstdint>

namespace {

constexpr UBaseType_t kStackWords   = 256U;
constexpr UBaseType_t kPriority     = static_cast<UBaseType_t>(osPriorityNormal);
constexpr TickType_t kLoopPeriod    = pdMS_TO_TICKS(100U);
constexpr std::uint32_t kLedDivisor = 10U; // 10 * 100 ms = 1 s heartbeat blink

void RunController(void*) {
    CubeSatLink::TelemetryPayload telem{};
    telem.mode   = static_cast<std::uint8_t>(CubeSatLink::SatMode::Safe);
    telem.bus_mv = 3300U;

    std::uint32_t loop_count = 0U;

    for (;;) {
        // Drain all queued commands from CommsTask and reflect them in telemetry + LD2.
        while (auto cmd = CommsTask::receive_command(0U)) {
            switch (static_cast<CubeSatLink::CmdId>(cmd->cmd_id)) {
                case CubeSatLink::CmdId::SetMode:
                    if (cmd->arg0 <= static_cast<std::uint8_t>(CubeSatLink::SatMode::Hibernation)) {
                        telem.mode = cmd->arg0;
                        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
                    }
                    break;

                case CubeSatLink::CmdId::ManualCtrl:
                    telem.roll_cdeg  = static_cast<std::int16_t>(cmd->arg0);
                    telem.pitch_cdeg = cmd->arg1;
                    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
                    break;

                case CubeSatLink::CmdId::Ping:
                    // Ping is answered directly by CommsTask with MsgType::Ack.
                    break;
            }
        }

        // Publish changing link/heartbeat counters so live telemetry is easy to verify.
        const CommsTask::Stats stats = CommsTask::get_stats();
        telem.yaw_cdeg     = static_cast<std::int16_t>(loop_count & 0x7FFFU);
        telem.ldr_front[0] = static_cast<std::uint16_t>(stats.rx_cmds);
        telem.ldr_front[1] = static_cast<std::uint16_t>(stats.tx_ok);
        telem.ldr_front[2] = static_cast<std::uint16_t>(stats.uart_errors);
        telem.ldr_front[3] = static_cast<std::uint16_t>(stats.rx_dropped_cmds);

        (void)CommsTask::publish_telemetry(telem);

        ++loop_count;
        if ((loop_count % kLedDivisor) == 0U) {
            HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        }

        vTaskDelay(kLoopPeriod);
    }
}

} // namespace

extern "C" void Controller_Init(void) {
    if (xTaskCreate(RunController, "controller", kStackWords, nullptr, kPriority, nullptr) != pdPASS) {
        Error_Handler();
    }
}
