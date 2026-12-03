#pragma once
#include <cstdint>
struct TIM_TypeDef { std::uint32_t CR1{}, CCER{}, CCR1{}, CCR3{}, EGR{}; };
struct GPIO_TypeDef { std::uint32_t BSRR{}, MODER{}; };
struct RCC_TypeDef { std::uint32_t APB1ENR{}, CFGR{}; };
inline TIM_TypeDef tim2, tim4;
inline GPIO_TypeDef gpio_b, gpio_c;
inline RCC_TypeDef rcc;
inline auto TIM2 = &tim2;
inline auto TIM4 = &tim4;
inline auto GPIOB = &gpio_b;
inline auto GPIOC = &gpio_c;
inline auto RCC = &rcc;
constexpr std::uint32_t GPIO_PIN_6 = 1U << 6, GPIO_PIN_7 = 1U << 7, GPIO_PIN_10 = 1U << 10;
constexpr std::uint32_t RCC_APB1ENR_TIM2EN = 1, RCC_APB1ENR_TIM4EN = 4, RCC_CFGR_PPRE1 = 0x1c00;
constexpr std::uint32_t TIM_CCER_CC1E = 1, TIM_CCER_CC3E = 256, TIM_CR1_CEN = 1, TIM_EGR_UG = 1;
constexpr unsigned TIM_COUNTERMODE_UP = 0, TIM_CLOCKDIVISION_DIV1 = 0, TIM_AUTORELOAD_PRELOAD_DISABLE = 0;
constexpr unsigned TIM_OCMODE_PWM1 = 6, TIM_OCPOLARITY_HIGH = 0, TIM_OCFAST_DISABLE = 0;
constexpr unsigned TIM_CHANNEL_1 = 0, TIM_CHANNEL_3 = 8;
constexpr unsigned GPIO_MODE_OUTPUT_PP = 1, GPIO_MODE_AF_PP = 2, GPIO_PULLDOWN = 2, GPIO_SPEED_FREQ_LOW = 0;
constexpr unsigned GPIO_AF2_TIM4 = 2, GPIO_AF1_TIM2 = 1, GPIO_PIN_RESET = 0;
struct TimerInit { unsigned Prescaler{}, CounterMode{}, Period{}, ClockDivision{}, AutoReloadPreload{}; };
struct TIM_HandleTypeDef { TIM_TypeDef* Instance{}; TimerInit Init{}; };
struct TIM_OC_InitTypeDef { unsigned OCMode{}, Pulse{}, OCPolarity{}, OCFastMode{}; };
struct GPIO_InitTypeDef { unsigned Pin{}, Mode{}, Pull{}, Speed{}, Alternate{}; };
constexpr int HAL_OK = 0;
inline bool fail_timer;
inline std::uint32_t driver_now, pclk1 = 42000000;
inline std::uint32_t HAL_GetTick() { return driver_now; }
inline std::uint32_t HAL_RCC_GetPCLK1Freq() { return pclk1; }
inline int HAL_TIM_PWM_Init(TIM_HandleTypeDef*) { return fail_timer ? 1 : HAL_OK; }
inline int HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef*, TIM_OC_InitTypeDef*, unsigned) { return HAL_OK; }
inline void HAL_GPIO_Init(GPIO_TypeDef*, GPIO_InitTypeDef*) {}
inline void HAL_GPIO_WritePin(GPIO_TypeDef*, unsigned, unsigned) {}
inline void __HAL_RCC_GPIOB_CLK_ENABLE() {}
inline void __HAL_RCC_GPIOC_CLK_ENABLE() {}
inline void __HAL_RCC_TIM2_CLK_ENABLE() { RCC->APB1ENR |= RCC_APB1ENR_TIM2EN; }
inline void __HAL_RCC_TIM4_CLK_ENABLE() { RCC->APB1ENR |= RCC_APB1ENR_TIM4EN; }
