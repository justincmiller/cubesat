#include "PanelDriver.hpp"
#include "panel_safety.h"
#include "main.h"
#include <cassert>

int main() {
    RCC->CFGR = 0x1000; // APB1 /2: 42 MHz bus, 84 MHz timer clock
    PanelDriver driver;
    assert(driver.init({}));
    assert(capturedTimer.Instance == TIM3 && capturedTimer.Init.Prescaler == 83 && capturedTimer.Init.Period == 19999);
    assert(channelCount == 2 && TIM3->CCER == 0 && TIM3->CCR1 == 0 && TIM3->CCR2 == 0);
    assert((GPIOA->MODER & (15U << 12U)) == (5U << 12U));
    assert(TIM3->CR1 & TIM_CR1_CEN);
    assert(!driver.setPosition(static_cast<panels::Panel>(2), 0));
    assert(!driver.setPosition(panels::Panel::Left, -9001));
    assert(!driver.setPosition(panels::Panel::Left, 9001));
    assert(TIM3->CCER == 0);
    TIM3->EGR = 0;
    assert(driver.setPosition(panels::Panel::Left, 9000));
    assert(TIM3->CCR1 == 2500 && TIM3->CCER == TIM_CCER_CC1E);
    assert((GPIOA->AFR[0] & (15U << 24U)) == (2U << 24U));
    assert((GPIOA->MODER & (3U << 12U)) == (2U << 12U));
    assert(TIM3->EGR == 0); // no shared-frame reset while either servo holds
    assert(driver.setPosition(panels::Panel::Right, 9000));
    assert(TIM3->CCR2 == 500 && TIM3->CCR1 == 2500);
    assert((GPIOA->AFR[0] & (15U << 28U)) == (2U << 28U));
    assert(TIM3->EGR == 0);
    assert(driver.setPosition(panels::Panel::Left, -9000)); assert(TIM3->CCR1 == 500);
    assert(driver.setPosition(panels::Panel::Right, 0)); assert(TIM3->CCR2 == 1500);
    Panel_DisableOutputs();
    assert(TIM3->CCER == 0 && TIM3->CCR1 == 0 && TIM3->CCR2 == 0);
    assert(GPIOA->BSRR == ((GPIO_PIN_6 | GPIO_PIN_7) << 16U));
    assert((GPIOA->MODER & (15U << 12U)) == (5U << 12U));
    auto invalid = panels::Config{}; invalid.calibration[0].maximumPulseUs = 3000;
    assert(!driver.init(invalid)); assert(!driver.setPosition(panels::Panel::Left, 0));
    pclk1 = 40000000; assert(!driver.init({})); assert(TIM3->CCER == 0);
    pclk1 = 42000000; failTimer = true; assert(!driver.init({}));
    failTimer = false; failChannel = true; assert(!driver.init({}));
    assert(!driver.setPosition(panels::Panel::Left, 0));
    failChannel = false; assert(driver.init({})); driver.disable(); assert(TIM3->CCER == 0);
}
