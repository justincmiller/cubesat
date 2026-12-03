#include "WheelDriver.hpp"
#include "wheel_safety.h"
#include "main.h"
#include <cassert>

void assertDisabled() {
    assert(GPIOC->BSRR == GPIO_PIN_7 << 16U);
    assert(!(TIM2->CCER & TIM_CCER_CC3E));
    assert(!(TIM4->CCER & TIM_CCER_CC1E));
}
int main() {
    WheelDriver driver;
    assert(!driver.init({false, 250, 100})); assertDisabled();
    assert(!driver.setDrive(100)); assertDisabled();
    assert(!driver.init({true, 1001, 60}));
    assert(!driver.init({true, 400, 0}));
    pclk1 = 24000000;
    assert(!driver.init({true, 400, 60})); assertDisabled();
    pclk1 = 42000000; RCC->CFGR = RCC_CFGR_PPRE1;
    failTimer = true; assert(!driver.init({true, 400, 60})); assertDisabled();
    failTimer = false;
    assert(driver.init({true, 400, 60})); assertDisabled();
    assert(driver.setDrive(400));
    assert(TIM4->CCR1 == 1680 && TIM2->CCR3 == 0);
    assert(GPIOC->BSRR == GPIO_PIN_7);
    assert(!driver.setDrive(-400)); assertDisabled(); // direct reversal rejected
    driverNow = 59; assert(!driver.setDrive(-400)); assertDisabled();
    driverNow = 60; assert(driver.setDrive(-400));
    assert(TIM4->CCR1 == 0 && TIM2->CCR3 == 1680);
    assert(!driver.setDrive(-401)); assertDisabled(); // bounds violation disables drive
    assert(driver.setDrive(-200));
    Wheel_DisableOutputs(); assertDisabled(); // fatal path does not require a task or HAL
    driver.disable();
    assert(driver.setDrive(0)); assertDisabled();
    assert(driver.init({})); assertDisabled(); // default is ready for fresh commands
    assert(driver.setDrive(250));
    assert(!driver.setDrive(251)); assertDisabled();
}
