#include "imu.h"

#include <type_traits>

#include "FreeRTOS.h"
#include "main.h"
#include "motion_driver.h"
#include "queue.h"
#include "task.h"

namespace {
constexpr auto stackDepth = 384U;
constexpr UBaseType_t priority = 26;
constexpr auto staleMs = 60U;
constexpr auto retryTicks = pdMS_TO_TICKS(1000);

static_assert(std::is_trivially_copyable_v<imu::Sample>);
StaticTask_t taskControl;
StackType_t taskStack[stackDepth];
TaskHandle_t imuTask;
StaticQueue_t sampleQueueControl;
std::uint8_t sampleQueueStorage[sizeof(imu::Sample)];
QueueHandle_t sampleQueue;

void readFrames(std::uint32_t &sequence) {
    auto lastFrameMs = HAL_GetTick();
    xTaskNotifyWait(0, 0, nullptr, 0);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_INT_Pin);
    HAL_NVIC_ClearPendingIRQ(IMU_INT_EXTI_IRQn);
    HAL_NVIC_EnableIRQ(IMU_INT_EXTI_IRQn);

    std::uint32_t dataReadyMs{};
    while (xTaskNotifyWait(0, 0, &dataReadyMs, pdMS_TO_TICKS(staleMs)) == pdTRUE) {
        if (HAL_GetTick() - dataReadyMs >= staleMs) {
            return;
        }
        imu::Sample sample{};
        switch (imu::motionDriver::readNewest(sample)) {
        case imu::motionDriver::ReadResult::ready:
            if (HAL_GetTick() - dataReadyMs >= staleMs) {
                return;
            }
            sample.dataReadyMs = dataReadyMs;
            sample.sequence = ++sequence;
            lastFrameMs = dataReadyMs;
            xQueueOverwrite(sampleQueue, &sample);
            break;
        case imu::motionDriver::ReadResult::empty:
            if (HAL_GetTick() - lastFrameMs >= staleMs) {
                return;
            }
            break;
        case imu::motionDriver::ReadResult::fault:
            return;
        }
    }
}

void runImu(void *) {
    std::uint32_t sequence{};
    while (true) {
        if (imu::motionDriver::start()) {
            readFrames(sequence);
        }
        HAL_NVIC_DisableIRQ(IMU_INT_EXTI_IRQn);
        xQueueReset(sampleQueue);
        vTaskDelay(retryTicks);
    }
}
} // namespace

namespace imu {

void init() {
    // CubeMX enables this vector at priority 5. Arm it from the running sensor task.
    HAL_NVIC_DisableIRQ(IMU_INT_EXTI_IRQn);
    sampleQueue = xQueueCreateStatic(1, sizeof(Sample), sampleQueueStorage, &sampleQueueControl);
    imuTask = xTaskCreateStatic(runImu, "imu", stackDepth, nullptr, priority, taskStack, &taskControl);
    if (sampleQueue == nullptr || imuTask == nullptr) {
        Error_Handler();
    }
}

bool readLatest(Sample &sample) {
    if (xQueuePeek(sampleQueue, &sample, 0) == pdPASS && HAL_GetTick() - sample.dataReadyMs < staleMs) {
        return true;
    }
    sample = {};
    return false;
}

} // namespace imu

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pin) {
    if (pin == IMU_INT_Pin && imuTask != nullptr) {
        BaseType_t higherPriorityWoken = pdFALSE;
        xTaskNotifyFromISR(imuTask, HAL_GetTick(), eSetValueWithOverwrite, &higherPriorityWoken);
        portYIELD_FROM_ISR(higherPriorityWoken);
    }
}
