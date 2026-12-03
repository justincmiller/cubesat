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
imu::Diagnostic latestDiag{"init", 0, 0, 0, 0, 0};
std::uint32_t isrIrqCount{};

void publishDiag(const imu::Diagnostic &diag) {
    taskENTER_CRITICAL();
    latestDiag = diag;
    latestDiag.irqCount = isrIrqCount;
    taskEXIT_CRITICAL();
}

void readFrames(std::uint32_t &sequence, imu::Diagnostic &diag) {
    constexpr unsigned maxConsecutiveFaults = 3U;
    auto lastFrameMs = HAL_GetTick();
    unsigned consecutiveFaults = 0U;
    xTaskNotifyWait(0, 0, nullptr, 0);
    __HAL_GPIO_EXTI_CLEAR_IT(IMU_INT_Pin);
    HAL_NVIC_ClearPendingIRQ(IMU_INT_EXTI_IRQn);
    HAL_NVIC_EnableIRQ(IMU_INT_EXTI_IRQn);

    std::uint32_t dataReadyMs{};
    while (xTaskNotifyWait(0, 0, &dataReadyMs, pdMS_TO_TICKS(staleMs)) == pdTRUE) {
        if (HAL_GetTick() - dataReadyMs >= staleMs) {
            diag.stage = "irq_stale";
            publishDiag(diag);
            return;
        }
        imu::Sample sample{};
        switch (imu::motionDriver::readNewest(sample, diag)) {
        case imu::motionDriver::ReadResult::ready:
            if (HAL_GetTick() - dataReadyMs >= staleMs) {
                diag.stage = "read_stale";
                publishDiag(diag);
                return;
            }
            consecutiveFaults = 0U;
            sample.dataReadyMs = dataReadyMs;
            sample.sequence = ++sequence;
            lastFrameMs = dataReadyMs;
            xQueueOverwrite(sampleQueue, &sample);
            diag.stage = "streaming";
            publishDiag(diag);
            break;
        case imu::motionDriver::ReadResult::empty:
            if (HAL_GetTick() - lastFrameMs >= staleMs) {
                diag.stage = "fifo_empty_timeout";
                publishDiag(diag);
                return;
            }
            break;
        case imu::motionDriver::ReadResult::fault:
            ++consecutiveFaults;
            publishDiag(diag);
            if (consecutiveFaults >= maxConsecutiveFaults ||
                HAL_GetTick() - lastFrameMs >= staleMs) {
                return;
            }
            break;
        }
    }
    diag.stage = "irq_timeout";
    publishDiag(diag);
}

void runImu(void *) {
    std::uint32_t sequence{};
    imu::Diagnostic diag{"starting", 0, 0, 0, 0, 0};
    while (true) {
        if (imu::motionDriver::start(diag)) {
            publishDiag(diag);
            readFrames(sequence, diag);
        } else {
            publishDiag(diag);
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

void getDiagnostic(Diagnostic &diag) {
    taskENTER_CRITICAL();
    diag = latestDiag;
    diag.irqCount = isrIrqCount;
    taskEXIT_CRITICAL();
}

} // namespace imu

extern "C" void HAL_GPIO_EXTI_Callback(std::uint16_t pin) {
    if (pin == IMU_INT_Pin && imuTask != nullptr) {
        ++isrIrqCount;
        BaseType_t higherPriorityWoken = pdFALSE;
        xTaskNotifyFromISR(imuTask, HAL_GetTick(), eSetValueWithOverwrite, &higherPriorityWoken);
        portYIELD_FROM_ISR(higherPriorityWoken);
    }
}
