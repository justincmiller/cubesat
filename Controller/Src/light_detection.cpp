#include "light_detection.h"
#include "light_adc.h"
#include "FreeRTOS.h"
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
void run(void*) {
    light::adc::init();
    light::LightProcessor processor;
    std::uint32_t sequence = 0, previousGeneration = UINT32_MAX;
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        const bool enabled = active;
        const auto epoch = generation;
        taskEXIT_CRITICAL();
        if (!enabled) {
            processor.reset();
            // Resume is latched by FreeRTOS even if it occurs before this take.
            xSemaphoreTake(wakeSignal, portMAX_DELAY);
            wake = xTaskGetTickCount();
            continue;
        }
        if (epoch != previousGeneration) processor.reset();
        previousGeneration = epoch;
        light::Sample sample{};
        sample.capturedAtMs = HAL_GetTick();
        const bool started = light::adc::startFrame();
        const bool acquired = started && light::adc::finishFrame(sample.raw);
        if (!started) light::adc::stop();
        if (acquired) {
            sample.estimate = processor.process(sample.raw);
            sample.sequence = ++sequence;
        } else processor.reset();
        taskENTER_CRITICAL();
        if (active && generation == epoch && acquired && light::isFresh(HAL_GetTick(), sample.capturedAtMs))
            xQueueOverwrite(samples, &sample);
        else xQueueReset(samples);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}
}
namespace light {
void init() {
    wakeSignal = xSemaphoreCreateBinaryStatic(&wakeControl);
    samples = xQueueCreateStatic(1, sizeof(Sample), queueStorage, &queueControl);
    sensorTask = xTaskCreateStatic(run, "light", stackWords, nullptr, 26, taskStack, &taskControl);
    if (!samples || !sensorTask) Error_Handler();
}
void setActive(bool enabled) {
    taskENTER_CRITICAL();
    const bool changed = active != enabled;
    if (changed) { active = enabled; ++generation; xQueueReset(samples); }
    taskEXIT_CRITICAL();
    if (changed && enabled) xSemaphoreGive(wakeSignal);
}
bool readLatest(Sample& sample) {
    taskENTER_CRITICAL();
    const bool ok = active && xQueuePeek(samples, &sample, 0) == pdPASS &&
                    sample.estimate.valid && isFresh(HAL_GetTick(), sample.capturedAtMs);
    taskEXIT_CRITICAL();
    if (!ok) sample = {};
    return ok;
}
}
