#include "imu.h"

#include <type_traits>

#include "FreeRTOS.h"
#include "main.h"
#include "motion_driver.h"
#include "queue.h"
#include "task.h"

namespace {
constexpr auto stack_depth = 384U;
constexpr UBaseType_t priority = 26;
constexpr auto stale_ms = 60U;
constexpr auto retry_ticks = pdMS_TO_TICKS(1000);

static_assert(std::is_trivially_copyable_v<imu::Sample>);
StaticTask_t task_control;
StackType_t task_stack[stack_depth];
TaskHandle_t imu_task;
StaticQueue_t sample_queue_control;
std::uint8_t sample_queue_storage[sizeof(imu::Sample)];
QueueHandle_t sample_queue;

void ReadFrames(std::uint32_t &sequence) {
    auto last_frame_ms = HAL_GetTick();
    xTaskNotifyWait(0, 0, nullptr, 0);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_INT_Pin);
    HAL_NVIC_ClearPendingIRQ(IMU_INT_EXTI_IRQn);
    HAL_NVIC_EnableIRQ(IMU_INT_EXTI_IRQn);

    std::uint32_t data_ready_ms{};
    while (xTaskNotifyWait(0, 0, &data_ready_ms, pdMS_TO_TICKS(stale_ms)) == pdTRUE) {
        if (HAL_GetTick() - data_ready_ms >= stale_ms) {
            return;
        }
        imu::Sample sample{};
        switch (imu::motion_driver::ReadNewest(sample)) {
        case imu::motion_driver::ReadResult::ready:
            if (HAL_GetTick() - data_ready_ms >= stale_ms) {
                return;
            }
            sample.data_ready_ms = data_ready_ms;
            sample.sequence = ++sequence;
            last_frame_ms = data_ready_ms;
            xQueueOverwrite(sample_queue, &sample);
            break;
        case imu::motion_driver::ReadResult::empty:
            if (HAL_GetTick() - last_frame_ms >= stale_ms) {
                return;
            }
            break;
        case imu::motion_driver::ReadResult::fault:
            return;
        }
    }
}

void RunImu(void *) {
    std::uint32_t sequence{};
    while (true) {
        if (imu::motion_driver::Start()) {
            ReadFrames(sequence);
        }
        HAL_NVIC_DisableIRQ(IMU_INT_EXTI_IRQn);
        xQueueReset(sample_queue);
        vTaskDelay(retry_ticks);
    }
}
} // namespace

namespace imu {

void Init() {
    // CubeMX enables this vector at priority 5. Arm it from the running sensor task.
    HAL_NVIC_DisableIRQ(IMU_INT_EXTI_IRQn);
    sample_queue = xQueueCreateStatic(1, sizeof(Sample), sample_queue_storage, &sample_queue_control);
    imu_task = xTaskCreateStatic(RunImu, "imu", stack_depth, nullptr, priority, task_stack, &task_control);
    if (sample_queue == nullptr || imu_task == nullptr) {
        Error_Handler();
    }
}

bool ReadLatest(Sample &sample) {
    if (xQueuePeek(sample_queue, &sample, 0) == pdPASS && HAL_GetTick() - sample.data_ready_ms < stale_ms) {
        return true;
    }
    sample = {};
    return false;
}

} // namespace imu

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pin) {
    if (pin == IMU_INT_Pin && imu_task != nullptr) {
        BaseType_t higher_priority_woken = pdFALSE;
        xTaskNotifyFromISR(imu_task, HAL_GetTick(), eSetValueWithOverwrite, &higher_priority_woken);
        portYIELD_FROM_ISR(higher_priority_woken);
    }
}
