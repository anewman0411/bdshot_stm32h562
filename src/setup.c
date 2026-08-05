#include "stm32h5xx.h"
#include "global_constants.h"
#include "global_variables.h"
#include "bdshot.h"
#include "setup.h"
#include "serial.h"
//#include "pwm.h"
#include "kiss_telemetry.h"
#include <stddef.h>
#include <string.h>

/* IMPORTANT:
 AHB clock = 240 [MHz]
 APB1/APB2 max frequency is 120 [MHz], 240 [MHz] only for timers (x2 rule)
 See global_constants.h for why 240MHz was chosen over the 250MHz max.
 */

static void setup_HSE(void);
static void setup_PLL(void);
static void setup_GPIOA(void);
static void setup_GPIOB(void);
static void setup_kiss_rx_pin(void);
static void setup_bitbanging(void);
static void setup_DMA(void);
static volatile uint32_t systick_ms = 0;

void setup_SysTick(void) {
    // SysTick runs at 240 MHz (system clock)
    // For 1ms tick: 240,000,000 / 1000 = 240,000
    SysTick->LOAD = 240000 - 1;
    SysTick->VAL = 0;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

uint32_t HAL_GetTick(void) {
    return systick_ms;
}

void SysTick_Handler(void) {
    systick_ms++;
    watchdog_check();
}

void setup() {
    setup_HSE();
    setup_PLL();
    setup_GPIOA();
    setup_GPIOB();
    setup_kiss_rx_pin();
    setup_bitbanging();
    setup_DMA();
    setup_USART3();
    //setup_pwm();
    setup_kiss_dma();
    setup_SysTick();
}

static void setup_HSE(void) {
    // Ensure HSI is the system clock before touching HSE/PLL:
    RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW) | (0x0 << RCC_CFGR1_SW_Pos);
    while ((RCC->CFGR1 & RCC_CFGR1_SWS) != (0x0 << RCC_CFGR1_SWS_Pos));

    RCC->CR |= RCC_CR_HSEON;
    while (0 == (RCC->CR & RCC_CR_HSERDY));

    // VOS0 (highest performance range) is required for 240MHz operation.
    // Unlike F4, H5's PWR block has no RCC clock-enable bit (no APB1ENR_PWREN
    // equivalent exists in this device's RCC - it's always clocked).
    PWR->VOSCR = (PWR->VOSCR & ~PWR_VOSCR_VOS) | (0x3 << PWR_VOSCR_VOS_Pos);
    while (!(PWR->VOSSR & PWR_VOSSR_VOSRDY));

    // Bus prescalers for 240MHz SYSCLK:
    //   AHB  = SYSCLK / 1 = 240 MHz
    //   APB1 = SYSCLK / 2 = 120 MHz (TIM5/USART3 kernel: APB1*2 = 240MHz)
    //   APB2 = SYSCLK / 2 = 120 MHz (TIM1/TIM8 kernel: APB2*2 = 240MHz)
    //   APB3 = SYSCLK / 2 = 120 MHz
    RCC->CFGR2 = 0; // AHB prescaler = 1 (default)
    RCC->CFGR2 |= (0x4 << RCC_CFGR2_PPRE1_Pos);
    RCC->CFGR2 |= (0x4 << RCC_CFGR2_PPRE2_Pos);
    RCC->CFGR2 |= (0x4 << RCC_CFGR2_PPRE3_Pos);
}

static void setup_PLL(void) {
    if ((RCC->CFGR1 & RCC_CFGR1_SWS) == (0x3 << RCC_CFGR1_SWS_Pos)) {
        RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW) | (0x0 << RCC_CFGR1_SW_Pos);
        while ((RCC->CFGR1 & RCC_CFGR1_SWS) != (0x0 << RCC_CFGR1_SWS_Pos));
    }
    RCC->CR &= (uint32_t)(~RCC_CR_PLL1ON);
    while ((RCC->CR & RCC_CR_PLL1RDY) != 0);

    // Flash: RM0481 requires 5 wait states for 190MHz < HCLK <= 250MHz at
    // VOS0. WRHIGHFREQ (not touched here) only affects in-application flash
    // programming timing, not code fetch - irrelevant until a bootloader
    // that writes flash is added.
    FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_5WS;
    while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_5WS);
    FLASH->ACR |= FLASH_ACR_PRFTEN;
    ICACHE->CR |= ICACHE_CR_EN;

    // PLL1 source = HSE:
    RCC->PLL1CFGR = (RCC->PLL1CFGR & ~(RCC_PLL1CFGR_PLL1SRC | RCC_PLL1CFGR_PLL1M))
                   | (0x3 << RCC_PLL1CFGR_PLL1SRC_Pos);

#if HSE_VALUE == 8
    // PLL1: HSE(8MHz)/M1 * N60 / P2 -> VCO 480MHz -> SYSCLK 240MHz exactly.
    // Chosen (not the 250MHz max) so DShot600's 600,000 Hz bit clock divides
    // evenly into SYSCLK - see global_constants.h SYSCLK_FREQ comment.
    // NOTE: SYSCLK is driven by the PLL1P output, not PLL1R - confirmed via
    // ES0565 (STM32H562xx/563xx/573xx errata) erratum 2.2.27, which describes
    // "pll1_p_ck" as the sys_ck source when SW=0b11. PLL1R was previously
    // configured/enabled here instead of PLL1P, so pll1_p_ck never ran and
    // the SW->SWS switch below hung forever (reproduced identically at
    // 240/120/30MHz, since R was never actually driving SYSCLK).
    RCC->PLL1CFGR |= (1 << RCC_PLL1CFGR_PLL1M_Pos); // PLLM=1 -> 8MHz VCO input
    // VCO input range: 8MHz falls in the "4-8MHz" range (RCC_PLL1_VCIRANGE_2):
    RCC->PLL1CFGR = (RCC->PLL1CFGR & ~RCC_PLL1CFGR_PLL1RGE) | (0x2 << RCC_PLL1CFGR_PLL1RGE_Pos);
    RCC->PLL1DIVR = ((60 - 1) << RCC_PLL1DIVR_PLL1N_Pos)   // PLLN=60 -> VCO=480MHz
                   | ((2  - 1) << RCC_PLL1DIVR_PLL1P_Pos)   // PLLP=2  -> 240MHz (-> SYSCLK)
                   | ((2  - 1) << RCC_PLL1DIVR_PLL1R_Pos);  // PLLR=2  -> 240MHz (unused by SYSCLK, kept for any kernel clocks that select it)
#else
    #error "This PLL1 recipe is only derived for HSE_VALUE == 8. Recompute PLLM/PLLN/PLLP for a different crystal."
#endif

    RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1VCOSEL; // wide VCO range (128-560MHz)
    RCC->PLL1CFGR |= RCC_PLL1CFGR_PLL1PEN;     // enable PLL1P output (-> SYSCLK, see note above)
    RCC->PLL1CFGR |= RCC_PLL1CFGR_PLL1REN;     // enable PLL1R output (kept for other kernel clocks)
    RCC->PLL1CFGR &= ~RCC_PLL1CFGR_PLL1FRACEN; // no fractional mode

    RCC->CR |= RCC_CR_PLL1ON;
    while ((RCC->CR & RCC_CR_PLL1RDY) == 0);

    RCC->CFGR1 = (RCC->CFGR1 & ~RCC_CFGR1_SW) | (0x3 << RCC_CFGR1_SW_Pos);
    while ((RCC->CFGR1 & RCC_CFGR1_SWS) != (0x3 << RCC_CFGR1_SWS_Pos));
}

static void setup_GPIOA(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOAEN;
    GPIOA->OSPEEDR |= (GPIO_OSPEEDR_OSPEED2 | GPIO_OSPEEDR_OSPEED3);
}

static void setup_GPIOB(void) {
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    GPIOB->OSPEEDR |= (GPIO_OSPEEDR_OSPEED0 | GPIO_OSPEEDR_OSPEED1);

    // USART3 TX on PB10, alternate function 7. RX is configured separately -
    // see setup_kiss_rx_pin() - because it may live on PC11 instead.
    //
    // MODER MUST be cleared before it is set. This was a bare |= carried over
    // from the F405 build, where MODER resets to 0x00000000 (input) so OR-ing
    // in 0b10 correctly selects alternate function. On the H5 MODER resets to
    // ALL ONES (analog), so 0b11 | 0b10 == 0b11 and both pins stayed in analog
    // mode: input buffer disconnected, IDR permanently 0, pull-ups disabled.
    //
    // The effect was that USART3 was never actually connected to its pins -
    // KISS telemetry could never be received and the debug console never
    // transmitted a byte. The latter went unnoticed because it needs an FTDI
    // adapter to observe.
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE10) | GPIO_MODER_MODE10_1;
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~GPIO_AFRH_AFSEL10)
                  | (7UL << GPIO_AFRH_AFSEL10_Pos);
    GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED10;
}

/*
 * USART3 RX - the pad the ESC's telemetry wire lands on. Selected by
 * KISS_RX_PIN in global_constants.h; both options are AF7 and pin 11, so only
 * the port differs. Pull-up enabled either way: a UART line idles high, and
 * without it an unconnected pin floats and the line probe cannot tell "nothing
 * connected" from "held low".
 */
static void setup_kiss_rx_pin(void) {
#if KISS_RX_PIN == KISS_RX_ON_PC11
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOCEN;
    GPIOC->MODER = (GPIOC->MODER & ~GPIO_MODER_MODE11) | GPIO_MODER_MODE11_1;
    GPIOC->AFR[1] = (GPIOC->AFR[1] & ~GPIO_AFRH_AFSEL11)
                  | (7UL << GPIO_AFRH_AFSEL11_Pos);
    GPIOC->OSPEEDR |= GPIO_OSPEEDR_OSPEED11;
    GPIOC->PUPDR = (GPIOC->PUPDR & ~GPIO_PUPDR_PUPD11) | GPIO_PUPDR_PUPD11_0;
#else
    RCC->AHB2ENR |= RCC_AHB2ENR_GPIOBEN;
    GPIOB->MODER = (GPIOB->MODER & ~GPIO_MODER_MODE11) | GPIO_MODER_MODE11_1;
    GPIOB->AFR[1] = (GPIOB->AFR[1] & ~GPIO_AFRH_AFSEL11)
                  | (7UL << GPIO_AFRH_AFSEL11_Pos);
    GPIOB->OSPEEDR |= GPIO_OSPEEDR_OSPEED11;
    GPIOB->PUPDR = (GPIOB->PUPDR & ~GPIO_PUPDR_PUPD11) | GPIO_PUPDR_PUPD11_0;
#endif
}

static void setup_bitbanging(void) {
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    TIM1->CR1 = 0x0;
    TIM1->CR1 |= TIM_CR1_ARPE | TIM_CR1_URS;
#if defined(BIT_BANGING_V1)
    TIM1->DIER |= TIM_DIER_CC1DE;
    TIM1->PSC = (SYSCLK_FREQ / (DSHOT_MODE * 1000 * DSHOT_BB_FRAME_LENGTH)) - 1;
    TIM1->ARR = (DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS) - 1;
#endif
    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;

    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    TIM8->CR1 = 0x0;
    TIM8->CR1 |= TIM_CR1_ARPE | TIM_CR1_URS;
#if defined(BIT_BANGING_V1)
    TIM8->DIER |= TIM_DIER_CC1DE;
    TIM8->PSC = (SYSCLK_FREQ / (DSHOT_MODE * 1000 * DSHOT_BB_FRAME_LENGTH)) - 1;
    TIM8->ARR = (DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS) - 1;
#endif
    TIM8->EGR |= TIM_EGR_UG;
    TIM8->CR1 |= TIM_CR1_CEN;
}

// Word-size (32-bit) TX-direction-ready config for the two motor GPDMA
// channels: source (memory bit-bang buffer) increments, destination (fixed
// GPIOx->BSRR) does not; CTR2.DREQ paces the destination side. CSAR/CDAR/
// CBR1/EN are set at runtime in bdshot.c's update_motors()/IRQ handlers,
// same split as the original F4 DMA2_Stream6/2 code.
static void setup_gpdma_motor_channel(DMA_Channel_TypeDef *ch, uint32_t reqsel) {
    ch->CCR = 0x0;
    while (ch->CCR & DMA_CCR_EN);
    ch->CLBAR = 0x0;
    ch->CLLR = 0x0; // no linked list, single-block transfers
    ch->CTR1 = (2UL << DMA_CTR1_SDW_LOG2_Pos) | (2UL << DMA_CTR1_DDW_LOG2_Pos)
             | DMA_CTR1_SINC; // word-sized, source increments (TX-ready)
    ch->CTR2 = (reqsel << DMA_CTR2_REQSEL_Pos) | DMA_CTR2_DREQ; // dest-paced
    ch->CCR |= DMA_CCR_TCIE | DMA_CCR_PRIO_0;
}

static void setup_DMA(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPDMA1EN;

    setup_gpdma_motor_channel(GPDMA1_Channel0, GPDMA1_REQUEST_TIM1_CH1); // motors 1&4 (GPIOA)
    setup_gpdma_motor_channel(GPDMA1_Channel1, GPDMA1_REQUEST_TIM8_CH1); // motors 2&3 (GPIOB)
}

void setup_NVIC(void) {
    NVIC_EnableIRQ(GPDMA1_Channel0_IRQn);
    NVIC_SetPriority(GPDMA1_Channel0_IRQn, 13);
    NVIC_EnableIRQ(GPDMA1_Channel1_IRQn);
    NVIC_SetPriority(GPDMA1_Channel1_IRQn, 14);

    NVIC_EnableIRQ(GPDMA1_Channel2_IRQn);
    NVIC_SetPriority(GPDMA1_Channel2_IRQn, 11);

    // LOWEST priority of anything here, below the motor channels at 13/14 as
    // well as the KISS channel at 11. This was 12, which preempted the motor
    // handlers - and those must re-arm for the BDShot response within ~33us of
    // transmit-complete. Delaying one of them made its capture window close
    // unserviced, so motors_ready_N never got set and the main loop hung for
    // good. Nothing in the telemetry path is time-critical enough to justify
    // ever preempting a motor channel.
    NVIC_EnableIRQ(USART3_IRQn);
    NVIC_SetPriority(USART3_IRQn, 15);
}

void setup_USART3(void) {
    RCC->APB1LENR |= RCC_APB1LENR_USART3EN;
    // Kernel clock is PCLK1 (CCIPR1 USART3SEL left at its 0b000 reset value),
    // and PCLK1 is 120MHz - the x2 rule in setup_HSE() applies to timers only,
    // not to the USART. 120e6/115200 = 1041 -> 115274 baud, +0.06% error.
    USART3->BRR = (120 * 1000000) / DEBUG_SERIAL_BAUD_RATE;
    // IDLEIE: the inter-frame gap is what realigns the KISS receive DMA - see
    // USART3_IRQHandler() in kiss_telemetry.c.
    USART3->CR1 = USART_CR1_TE | USART_CR1_RE | USART_CR1_UE | USART_CR1_IDLEIE;
}

void USART3_SendChar(char c) {
    while (!(USART3->ISR & USART_ISR_TXE));
    USART3->TDR = c;
}

void USART3_SendString(const char* str) {
    while (*str) USART3_SendChar(*str++);
    USART3_SendChar('\r');
    USART3_SendChar('\n');
}
