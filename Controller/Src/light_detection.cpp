#include "light_detection.h"
#include "FreeRTOS.h"
#include "adc.h"
#include "main.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <type_traits>

namespace {
constexpr unsigned stackWords = 384;
StaticTask_t taskControl;
StackType_t taskStack[stackWords];
StaticQueue_t queueControl;
std::uint8_t queueStorage[sizeof(light::Sample)];
QueueHandle_t samples;
TaskHandle_t sensorTask;
StaticSemaphore_t wakeControl;
SemaphoreHandle_t wakeSignal;
// Access only inside task critical sections. Generation cancels scans across transitions.
bool active;
std::uint32_t generation;
static_assert(std::is_trivially_copyable_v<light::Sample>);

alignas(4) light::Readings dmaBuffer;
TaskHandle_t adcOwner;
constexpr std::uint32_t adcComplete = 1, adcFault = 2;

void notifyAdc(ADC_HandleTypeDef* adc, std::uint32_t flags) {
    if (adc != &hadc1 || adcOwner == nullptr) {
        return;
    }
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(adcOwner, flags, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}

void stopAdc() {
    HAL_ADC_Stop_DMA(&hadc1);
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_ClearPendingIRQ(ADC_IRQn);
}

bool acquireFrame(light::RawLightFrame& frame) {
    // Clear stale ADC notifications before arming DMA.
    std::uint32_t ignored;
    xTaskNotifyWait(0, UINT32_MAX, &ignored, 0);
    if (HAL_ADC_Start_DMA(&hadc1, reinterpret_cast<std::uint32_t*>(dmaBuffer.data()),
            light::ChannelCount) != HAL_OK) {
        stopAdc();
        return false;
    }

    std::uint32_t flags = 0;
    const bool ready = xTaskNotifyWait(0, UINT32_MAX, &flags, pdMS_TO_TICKS(5)) == pdTRUE;
    // Stop DMA on every path before the task reads the completed buffer.
    stopAdc();
    frame = {};
    if (!ready || flags != adcComplete || HAL_ADC_GetError(&hadc1) != HAL_ADC_ERROR_NONE) {
        return false;
    }
    frame.counts = dmaBuffer;
    frame.presentMask = CUBESAT_LIGHT_TOP ? 0xff : light::requiredChannels;
    return true;
}

void run(void*) {
    adcOwner = xTaskGetCurrentTaskHandle();
    MX_ADC1_Init();
    light::LightProcessor processor;
    std::uint32_t sequence = 0;
    std::uint32_t previousGeneration = UINT32_MAX;
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        const bool enabled = active;
        const auto epoch = generation;
        taskEXIT_CRITICAL();
        if (!enabled) {
            processor.reset();
            // Use a separate semaphore so a mode wakeup cannot look like DMA completion.
            xSemaphoreTake(wakeSignal, portMAX_DELAY);
            wake = xTaskGetTickCount();
            continue;
        }
        if (epoch != previousGeneration) {
            processor.reset();
        }
        previousGeneration = epoch;
        light::Sample sample{};
        sample.capturedAtMs = HAL_GetTick();
        const bool acquired = acquireFrame(sample.raw);
        if (acquired) {
            sample.estimate = processor.process(sample.raw);
            sample.sequence = ++sequence;
        } else {
            processor.reset();
        }
        taskENTER_CRITICAL();
        if (active && generation == epoch && acquired && light::isFresh(HAL_GetTick(), sample.capturedAtMs)) {
            xQueueOverwrite(samples, &sample);
        } else {
            xQueueReset(samples);
        }
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}
} // namespace

namespace light {
void init() {
    wakeSignal = xSemaphoreCreateBinaryStatic(&wakeControl);
    samples = xQueueCreateStatic(1, sizeof(Sample), queueStorage, &queueControl);
    sensorTask = xTaskCreateStatic(run, "light", stackWords, nullptr, 26, taskStack, &taskControl);
    if (!samples || !sensorTask) {
        Error_Handler();
    }
}

void setActive(bool enabled) {
    taskENTER_CRITICAL();
    const bool changed = active != enabled;
    if (changed) {
        active = enabled;
        ++generation;
        xQueueReset(samples);
    }
    taskEXIT_CRITICAL();
    if (changed && enabled) {
        xSemaphoreGive(wakeSignal);
    }
}

bool readLatest(Sample& sample) {
    taskENTER_CRITICAL();
    const bool ok = active && xQueuePeek(samples, &sample, 0) == pdPASS &&
        sample.estimate.valid && isFresh(HAL_GetTick(), sample.capturedAtMs);
    taskEXIT_CRITICAL();
    if (!ok) {
        sample = {};
    }
    return ok;
}
} // namespace light

extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* adc) {
    notifyAdc(adc, adcComplete);
}

extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* adc) {
    notifyAdc(adc, adcFault);
}
