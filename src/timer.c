#include "stm32h5xx.h"
#include "timer.h"

static uint64_t global_time = 0;

void delay_micro(uint16_t delay_time)
{
    uint64_t t = get_global_time();
    while (get_global_time() - t < delay_time)
    {
        ;
    }
}

uint64_t get_global_time()
{
    // gives time in [us] with accuracy of 1 [us]
    return (global_time + TIM5->CNT);
}

void TIM5_IRQHandler()
{
    if (TIM_SR_UIF & TIM5->SR)
    {
        TIM5->SR &= ~TIM_SR_UIF;
        global_time += (TIM5->ARR + 1);
    }
}

void setup_TIM5(void)
{
    // enable TIM5 clock:
    RCC->APB1LENR |= RCC_APB1LENR_TIM5EN;
    // Timer clock is 240 [MHz] (APB1 @ 120MHz x2 timer-clock-doubling rule)
    // 32bit cnt register
    // register is buffered and only overflow generate interrupt:
    TIM5->CR1 |= TIM_CR1_ARPE | TIM_CR1_URS;

    TIM5->PSC = 240 - 1;      // every 1 us 1 count
    TIM5->ARR = 10000000 - 1; // 1 period is 10 [s] long

    //	interrupt enable:
    TIM5->DIER |= TIM_DIER_UIE;

    //	TIM5 enabling:
    TIM5->EGR |= TIM_EGR_UG;
    TIM5->CR1 |= TIM_CR1_CEN;

    //	nvic interrupt interrupt enable (TIM5 interrupt);
    NVIC_EnableIRQ(TIM5_IRQn);
    NVIC_SetPriority(TIM5_IRQn, 7);
}