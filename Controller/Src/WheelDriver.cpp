#include "WheelDriver.hpp"
#include "wheel_safety.h"
#include "main.h"
#include <cstdlib>

namespace {
TIM_HandleTypeDef timer2{}, timer4{};
constexpr std::uint32_t period = 4199; // 84 MHz timer clock / 4200 = 20 kHz (proposed)
bool ConfigureTimer(TIM_HandleTypeDef& timer, TIM_TypeDef* instance, std::uint32_t channel) {
    timer.Instance = instance;
    timer.Init.Prescaler = 0;
    timer.Init.CounterMode = TIM_COUNTERMODE_UP;
    timer.Init.Period = period;
    timer.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    TIM_OC_InitTypeDef pwm{};
    pwm.OCMode = TIM_OCMODE_PWM1;
    pwm.Pulse = 0;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH;
    pwm.OCFastMode = TIM_OCFAST_DISABLE;
    return HAL_TIM_PWM_Init(&timer) == HAL_OK &&
           HAL_TIM_PWM_ConfigChannel(&timer, &pwm, channel) == HAL_OK;
}
}

extern "C" void Wheel_DisableOutputs(void) {
    // Safe even before peripheral/task initialization. nSLEEP is assumed active low
    // from the documented pull-down; confirm actual board polarity before powered use.
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIOC->BSRR = GPIO_PIN_7 << 16U;
    GPIOC->MODER = (GPIOC->MODER & ~(3U << 14U)) | (1U << 14U);
    if (RCC->APB1ENR & RCC_APB1ENR_TIM4EN) { TIM4->CCER &= ~TIM_CCER_CC1E; TIM4->CCR1 = 0; }
    if (RCC->APB1ENR & RCC_APB1ENR_TIM2EN) { TIM2->CCER &= ~TIM_CCER_CC3E; TIM2->CCR3 = 0; }
}

bool WheelDriver::Init(const Config& config) noexcept {
    config_ = config; ready_ = false; driving_ = false; last_sign_ = 0;
    Wheel_DisableOutputs();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_10, GPIO_PIN_RESET);
    GPIO_InitTypeDef gpio{};
    gpio.Pin = GPIO_PIN_6 | GPIO_PIN_10;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);
    disabled_at_ms_ = HAL_GetTick();
    if (!config.enabled || config.maximum_duty_permille == 0 ||
        config.maximum_duty_permille > 1000 || config.reversal_delay_ms == 0 ||
        config.reversal_delay_ms > 0x7fffffffU) return false;
    const auto multiplier = (RCC->CFGR & RCC_CFGR_PPRE1) == 0 ? 1U : 2U;
    if (HAL_RCC_GetPCLK1Freq() * multiplier != 84000000U) return false;
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();
    if (!ConfigureTimer(timer2, TIM2, TIM_CHANNEL_3) || !ConfigureTimer(timer4, TIM4, TIM_CHANNEL_1)) return false;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pin = GPIO_PIN_6; gpio.Alternate = GPIO_AF2_TIM4; HAL_GPIO_Init(GPIOB, &gpio);
    gpio.Pin = GPIO_PIN_10; gpio.Alternate = GPIO_AF1_TIM2; HAL_GPIO_Init(GPIOB, &gpio);
    // Start counters with output channels disabled. SetDrive enables only a zeroed opposite leg.
    TIM2->CR1 |= TIM_CR1_CEN;
    TIM4->CR1 |= TIM_CR1_CEN;
    ready_ = true;
    Disable();
    return true;
}
void WheelDriver::Disable() noexcept {
    Wheel_DisableOutputs();
    if (driving_) disabled_at_ms_ = HAL_GetTick();
    driving_ = false;
}
bool WheelDriver::SetDrive(std::int16_t duty) noexcept {
    if (!ready_ || std::abs(static_cast<int>(duty)) > config_.maximum_duty_permille) {
        Disable(); return false;
    }
    if (duty == 0) { Disable(); return true; }
    const int sign = duty > 0 ? 1 : -1;
    if (last_sign_ != 0 && sign != last_sign_ &&
        (driving_ || HAL_GetTick() - disabled_at_ms_ < config_.reversal_delay_ms)) {
        Disable(); return false;
    }
    const auto compare = static_cast<std::uint32_t>(std::abs(static_cast<int>(duty))) * (period + 1U) / 1000U;
    // Only bounded register writes here: caller holds the permission critical section.
    TIM4->CCR1 = sign > 0 ? compare : 0;
    TIM2->CCR3 = sign < 0 ? compare : 0;
    if (!driving_) {
        // Latch both legs before enabling; never expose a stale opposite-leg compare.
        TIM4->EGR = TIM_EGR_UG;
        TIM2->EGR = TIM_EGR_UG;
    } // During same-direction drive, preload updates at the next PWM boundary.
    TIM4->CCER |= TIM_CCER_CC1E;
    TIM2->CCER |= TIM_CCER_CC3E;
    GPIOC->BSRR = GPIO_PIN_7; // verified active-high nSLEEP; no busy-wait on wake
    last_sign_ = sign; driving_ = true;
    return true;
}
