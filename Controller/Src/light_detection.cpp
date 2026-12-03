#include "light_detection.h"
#include "light_adc.h"
#include "FreeRTOS.h"
#include "main.h"
#include "queue.h"
#include "semphr.h"
#include "task.h"
#include <type_traits>

namespace {
constexpr unsigned stack_words = 384;
StaticTask_t task_control;
StackType_t task_stack[stack_words];
StaticQueue_t queue_control;
std::uint8_t queue_storage[sizeof(light::Sample)];
QueueHandle_t samples;
TaskHandle_t sensor_task;
StaticSemaphore_t wake_control;
SemaphoreHandle_t wake_signal;
// Access only inside task critical sections. Generation cancels scans across transitions.
bool active;
std::uint32_t generation;
static_assert(std::is_trivially_copyable_v<light::Sample>);
void Run(void*) {
    light::adc::Init();
    light::LightProcessor processor;
    std::uint32_t sequence = 0, previous_generation = UINT32_MAX;
    auto wake = xTaskGetTickCount();
    for (;;) {
        taskENTER_CRITICAL();
        const bool enabled = active;
        const auto epoch = generation;
        taskEXIT_CRITICAL();
        if (!enabled) {
            processor.Reset();
            // Resume is latched by FreeRTOS even if it occurs before this take.
            xSemaphoreTake(wake_signal, portMAX_DELAY);
            wake = xTaskGetTickCount();
            continue;
        }
        if (epoch != previous_generation) processor.Reset();
        previous_generation = epoch;
        light::Sample sample{};
        sample.captured_at_ms = HAL_GetTick();
        const bool started = light::adc::StartFrame();
        const bool acquired = started && light::adc::FinishFrame(sample.raw);
        if (!started) light::adc::Stop();
        if (acquired) {
            sample.estimate = processor.Process(sample.raw);
            sample.sequence = ++sequence;
        } else processor.Reset();
        taskENTER_CRITICAL();
        if (active && generation == epoch && acquired && light::IsFresh(HAL_GetTick(), sample.captured_at_ms))
            xQueueOverwrite(samples, &sample);
        else xQueueReset(samples);
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));
    }
}
}
namespace light {
void Init() {
    wake_signal = xSemaphoreCreateBinaryStatic(&wake_control);
    samples = xQueueCreateStatic(1, sizeof(Sample), queue_storage, &queue_control);
    sensor_task = xTaskCreateStatic(Run, "light", stack_words, nullptr, 26, task_stack, &task_control);
    if (!samples || !sensor_task) Error_Handler();
}
void SetActive(bool enabled) {
    taskENTER_CRITICAL();
    const bool changed = active != enabled;
    if (changed) { active = enabled; ++generation; xQueueReset(samples); }
    taskEXIT_CRITICAL();
    if (changed && enabled) xSemaphoreGive(wake_signal);
}
bool ReadLatest(Sample& sample) {
    taskENTER_CRITICAL();
    const bool ok = active && xQueuePeek(samples, &sample, 0) == pdPASS &&
                    sample.estimate.valid && IsFresh(HAL_GetTick(), sample.captured_at_ms);
    taskEXIT_CRITICAL();
    if (!ok) sample = {};
    return ok;
}
}
