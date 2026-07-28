//## File: bdshot/src/pwm.c
#include "stm32f4xx.h"
#include "pwm.h"

// PWM constants
#define PWM_TIMER_FREQ 84000000UL  // TIM4 clock: 84 MHz (APB1 timer clock)
#define PWM_TARGET_TICK_FREQ 1000000UL  // 1 MHz for 1 µs resolution
#define PWM_PSC (PWM_TIMER_FREQ / PWM_TARGET_TICK_FREQ - 1)  // 83
#define PWM_PERIOD_TICKS 20000  // 20 ms period at 1 µs/tick
#define PWM_ARR (PWM_PERIOD_TICKS - 1)  // 19999
#define PWM_MIN_PULSE 977  // Min pulse width in µs
#define PWM_MAX_PULSE 2000  // Max pulse width in µs
#define PWM_RANGE 1023  // Input value range: 0-1023

void setup_pwm(void) {
    // Enable TIM4 clock (APB1)
    RCC->APB1ENR |= RCC_APB1ENR_TIM4EN;

    // Configure PB6 as alternate function (AF2 for TIM4_CH1)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;  // Ensure GPIOB clock enabled
    GPIOB->MODER &= ~GPIO_MODER_MODER6;  // Clear mode
    GPIOB->MODER |= GPIO_MODER_MODER6_1;  // Alternate function mode (10)
    GPIOB->AFR[0] &= ~GPIO_AFRL_AFSEL6;  // Clear AF for PB6
    GPIOB->AFR[0] |= (2 << GPIO_AFRL_AFSEL6_Pos);  // AF2: TIM4_CH1
    GPIOB->OSPEEDR |= GPIO_OSPEEDER_OSPEEDR6;  // High speed
    GPIOB->PUPDR &= ~GPIO_PUPDR_PUPDR6;  // No pull-up/down

    // Configure TIM4 for PWM mode on CH1
    TIM4->CR1 = 0;  // Reset CR1
    TIM4->PSC = PWM_PSC;  // Prescaler for 1 µs tick
    TIM4->ARR = PWM_ARR;  // Period: 20 ms
    TIM4->CCMR1 = (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1) |  // PWM mode 1 (110)
                  TIM_CCMR1_OC1PE;  // Preload enable
    TIM4->CCER = TIM_CCER_CC1E;  // Enable CH1 output
    TIM4->BDTR = TIM_BDTR_MOE;  // Main output enable (for advanced timers, but TIM4 is general-purpose; harmless)
    TIM4->EGR = TIM_EGR_UG;  // Update generation
    TIM4->CR1 |= TIM_CR1_CEN;  // Enable timer

    // Initial value: 523 for 1500 µs (test)
    update_pwm_1(523);
}

void update_pwm_1(uint16_t value) {
    // Clamp value to 0-1023
    if (value > PWM_RANGE) {
        value = PWM_RANGE;
    }
    // Map to pulse width: 977 + value (977-2000 µs)
    uint16_t pulse = PWM_MIN_PULSE + value;
    TIM4->CCR1 = pulse;  // Set pulse width in ticks (µs)
}