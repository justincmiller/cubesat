#include "PanelDriver.hpp"
#include "panel_safety.h"
#include "main.h"

namespace { TIM_HandleTypeDef timer3{}; }
extern "C" void Panel_DisableOutputs(void) {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    if (RCC->APB1ENR & RCC_APB1ENR_TIM3EN) {
        TIM3->CCER &= ~(TIM_CCER_CC1E | TIM_CCER_CC2E);
        TIM3->CCR1 = 0; TIM3->CCR2 = 0;
        TIM3->EGR = TIM_EGR_UG;
    }
    GPIOA->BSRR = (GPIO_PIN_6 | GPIO_PIN_7) << 16U;
    GPIOA->MODER = (GPIOA->MODER & ~((3U << 12U) | (3U << 14U))) | (1U << 12U) | (1U << 14U);
}
bool PanelDriver::init(const panels::Config& config) noexcept {
    mReady = false; mConfig = config; disable();
    if (!panels::validConfig(config)) return false;
    const auto multiplier = (RCC->CFGR & RCC_CFGR_PPRE1) == 0 ? 1U : 2U;
    if (HAL_RCC_GetPCLK1Freq() * multiplier != 84000000U) return false;
    __HAL_RCC_TIM3_CLK_ENABLE();
    timer3.Instance = TIM3;
    timer3.Init.Prescaler = 83; // 1 MHz counter, 50 Hz PWM
    timer3.Init.CounterMode = TIM_COUNTERMODE_UP;
    timer3.Init.Period = 19999;
    timer3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    timer3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    TIM_OC_InitTypeDef pwm{};
    pwm.OCMode = TIM_OCMODE_PWM1; pwm.Pulse = 0;
    pwm.OCPolarity = TIM_OCPOLARITY_HIGH; pwm.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_Init(&timer3) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&timer3, &pwm, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_ConfigChannel(&timer3, &pwm, TIM_CHANNEL_2) != HAL_OK) return false;
    TIM3->CR1 |= TIM_CR1_CEN;
    mReady = true; return true; // pins remain low GPIO until a permitted command
}
void PanelDriver::writePulse(unsigned i, std::uint16_t pulse) noexcept {
    // Caller's permission critical section covers bounded register writes only.
    const auto enable = i == 0 ? TIM_CCER_CC1E : TIM_CCER_CC2E;
    const unsigned pin = i == 0 ? 6U : 7U;
    const unsigned modeShift = pin * 2U;
    const unsigned alternateShift = pin * 4U;
    if (i == 0) TIM3->CCR1 = pulse; else TIM3->CCR2 = pulse;
    if (!(TIM3->CCER & enable)) {
        // Preloaded compare takes effect at the next frame boundary. Do not reset
        // the shared counter here: that would disturb the other panel's holding pulse.
        GPIOA->AFR[0] = (GPIOA->AFR[0] & ~(15U << alternateShift)) | (2U << alternateShift);
        GPIOA->MODER = (GPIOA->MODER & ~(3U << modeShift)) | (2U << modeShift);
        TIM3->CCER |= enable;
    }
}
bool PanelDriver::setPosition(panels::Panel panel, std::int16_t angle) noexcept {
    const auto i = static_cast<unsigned>(panel);
    if (!mReady || i >= 2) return false;
    const auto& c = mConfig.calibration[i];
    if (c.mode != panels::Mode::Positional || angle < c.minimumAngleCdeg || angle > c.maximumAngleCdeg) return false;
    writePulse(i, panels::pulseForAngle(c, angle));
    return true;
}
bool PanelDriver::setContinuousDrive(panels::Panel panel, std::int8_t direction) noexcept {
    const auto i = static_cast<unsigned>(panel);
    if (!mReady || i >= 2) return false;
    const auto& c = mConfig.calibration[i];
    if (c.mode != panels::Mode::Continuous || direction < -1 || direction > 1) return false;
    writePulse(i, panels::pulseForContinuousDrive(c, direction));
    return true;
}
void PanelDriver::disableChannel(panels::Panel panel) noexcept {
    const auto i = static_cast<unsigned>(panel);
    if (i >= 2) return;
    if (RCC->APB1ENR & RCC_APB1ENR_TIM3EN) {
        if (i == 0) {
            TIM3->CCER &= ~TIM_CCER_CC1E;
            TIM3->CCR1 = 0;
        } else {
            TIM3->CCER &= ~TIM_CCER_CC2E;
            TIM3->CCR2 = 0;
        }
    }
    const auto pinMask = i == 0 ? GPIO_PIN_6 : GPIO_PIN_7;
    const unsigned modeShift = (i == 0 ? 6U : 7U) * 2U;
    GPIOA->BSRR = pinMask << 16U;
    GPIOA->MODER = (GPIOA->MODER & ~(3U << modeShift)) | (1U << modeShift);
}
void PanelDriver::disable() noexcept { Panel_DisableOutputs(); }
