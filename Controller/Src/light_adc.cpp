#include "light_adc.h"
#include "adc.h"
#include "FreeRTOS.h"
#include "task.h"

namespace {
alignas(4) light::Readings buffer;
TaskHandle_t owner;
constexpr std::uint32_t complete = 1, fault = 2;
void Notify(ADC_HandleTypeDef* adc, std::uint32_t bits) {
    if (adc != &hadc1 || owner == nullptr) return;
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(owner, bits, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}
}
namespace light::adc {
void Init() { owner = xTaskGetCurrentTaskHandle(); MX_ADC1_Init(); }
void Stop() {
    HAL_ADC_Stop_DMA(&hadc1);
    HAL_NVIC_ClearPendingIRQ(DMA2_Stream0_IRQn);
    HAL_NVIC_ClearPendingIRQ(ADC_IRQn);
}
bool StartFrame() {
    std::uint32_t ignored;
    xTaskNotifyWait(0, UINT32_MAX, &ignored, 0);
    return HAL_ADC_Start_DMA(&hadc1, reinterpret_cast<std::uint32_t*>(buffer.data()), ChannelCount) == HAL_OK;
}
bool FinishFrame(RawLightFrame& frame) {
    std::uint32_t flags = 0;
    const bool ready = xTaskNotifyWait(0, UINT32_MAX, &flags, pdMS_TO_TICKS(5)) == pdTRUE;
    Stop();
    frame = {};
    if (!ready || flags != complete || HAL_ADC_GetError(&hadc1) != HAL_ADC_ERROR_NONE) return false;
    frame.counts = buffer;
    frame.present_mask = CUBESAT_LIGHT_TOP ? 0xff : kRequiredChannels;
    return true;
}
}
extern "C" void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef* adc) { Notify(adc, complete); }
extern "C" void HAL_ADC_ErrorCallback(ADC_HandleTypeDef* adc) { Notify(adc, fault); }
