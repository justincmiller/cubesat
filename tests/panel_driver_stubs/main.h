#pragma once
#include <cstdint>
struct TIM_TypeDef { std::uint32_t CR1{}, CCER{}, CCR1{}, CCR2{}, EGR{}; };
struct GPIO_TypeDef { std::uint32_t BSRR{}, MODER{}, AFR[2]{}; };
struct RCC_TypeDef { std::uint32_t APB1ENR{}, CFGR{}; };
inline TIM_TypeDef tim3;
inline GPIO_TypeDef gpioA;
inline RCC_TypeDef rcc;
inline auto TIM3 = &tim3;
inline auto GPIOA = &gpioA;
inline auto RCC = &rcc;
constexpr std::uint32_t GPIO_PIN_6 = 1U << 6, GPIO_PIN_7 = 1U << 7;
constexpr std::uint32_t RCC_APB1ENR_TIM3EN = 2, RCC_CFGR_PPRE1 = 0x1c00;
constexpr std::uint32_t TIM_CCER_CC1E = 1, TIM_CCER_CC2E = 16, TIM_CR1_CEN = 1, TIM_EGR_UG = 1;
constexpr unsigned TIM_COUNTERMODE_UP = 0, TIM_CLOCKDIVISION_DIV1 = 0, TIM_AUTORELOAD_PRELOAD_DISABLE = 0;
constexpr unsigned TIM_OCMODE_PWM1 = 6, TIM_OCPOLARITY_HIGH = 0, TIM_OCFAST_DISABLE = 0;
constexpr unsigned TIM_CHANNEL_1 = 0, TIM_CHANNEL_2 = 4;
struct TimerInit { unsigned Prescaler{}, CounterMode{}, Period{}, ClockDivision{}, AutoReloadPreload{}; };
struct TIM_HandleTypeDef { TIM_TypeDef* Instance{}; TimerInit Init{}; };
struct TIM_OC_InitTypeDef { unsigned OCMode{}, Pulse{}, OCPolarity{}, OCFastMode{}; };
constexpr int HAL_OK = 0;
inline bool failTimer, failChannel;
inline unsigned channelCount;
inline TIM_HandleTypeDef capturedTimer;
inline std::uint32_t pclk1 = 42000000;
inline std::uint32_t HAL_RCC_GetPCLK1Freq() { return pclk1; }
inline int HAL_TIM_PWM_Init(TIM_HandleTypeDef* timer) { capturedTimer = *timer; return failTimer ? 1 : HAL_OK; }
inline int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef*, TIM_OC_InitTypeDef* pwm, unsigned channel) {
    ++channelCount;
    if (channel == TIM_CHANNEL_1) TIM3->CCR1 = pwm->Pulse; else TIM3->CCR2 = pwm->Pulse;
    return failChannel ? 1 : HAL_OK;
}
inline void __HAL_RCC_GPIOA_CLK_ENABLE() {}
inline void __HAL_RCC_TIM3_CLK_ENABLE() { RCC->APB1ENR |= RCC_APB1ENR_TIM3EN; }
