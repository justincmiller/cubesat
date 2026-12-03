#include "WheelDriver.hpp"
#include "wheel_safety.h"
#include "main.h"
#include <cassert>

void AssertDisabled() {
    assert(GPIOC->BSRR == GPIO_PIN_7 << 16U);
    assert(!(TIM2->CCER & TIM_CCER_CC3E));
    assert(!(TIM4->CCER & TIM_CCER_CC1E));
}
int main() {
    WheelDriver driver;
    assert(!driver.Init({false, 250, 100})); AssertDisabled();
    assert(!driver.SetDrive(100)); AssertDisabled();
    assert(!driver.Init({true, 1001, 60}));
    assert(!driver.Init({true, 400, 0}));
    pclk1 = 24000000;
    assert(!driver.Init({true, 400, 60})); AssertDisabled();
    pclk1 = 42000000; RCC->CFGR = RCC_CFGR_PPRE1;
    fail_timer = true; assert(!driver.Init({true, 400, 60})); AssertDisabled();
    fail_timer = false;
    assert(driver.Init({true, 400, 60})); AssertDisabled();
    assert(driver.SetDrive(400));
    assert(TIM4->CCR1 == 1680 && TIM2->CCR3 == 0);
    assert(GPIOC->BSRR == GPIO_PIN_7);
    assert(!driver.SetDrive(-400)); AssertDisabled(); // direct reversal rejected
    driver_now = 59; assert(!driver.SetDrive(-400)); AssertDisabled();
    driver_now = 60; assert(driver.SetDrive(-400));
    assert(TIM4->CCR1 == 0 && TIM2->CCR3 == 1680);
    assert(!driver.SetDrive(-401)); AssertDisabled(); // bounds violation disables drive
    assert(driver.SetDrive(-200));
    Wheel_DisableOutputs(); AssertDisabled(); // fatal path does not require a task or HAL
    driver.Disable();
    assert(driver.SetDrive(0)); AssertDisabled();
    assert(driver.Init({})); AssertDisabled(); // default is ready for fresh commands
    assert(driver.SetDrive(250));
    assert(!driver.SetDrive(251)); AssertDisabled();
}
