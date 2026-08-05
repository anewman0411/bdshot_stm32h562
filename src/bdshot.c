#include "stm32h5xx.h"
#include "global_constants.h"
#include "global_variables.h"
#include "bdshot.h"
#include "telemetry.h" // Added for telemetry processing
#include "kiss_telemetry.h" // For the pending DShot telemetry-bit request
#include "timer.h" // For get_global_time (bounded waits)
#include <string.h> // For memcpy


static void fill_bb_buffer(uint16_t m1_value, uint16_t m2_value, uint16_t m3_value, uint16_t m4_value);
static uint16_t prepare_package(uint16_t value, bool telemetry_request);
static uint16_t calculate_checksum(uint16_t value_12bit);
static uint16_t pack_telemetry_bit_to_value(uint16_t throttle_value, bool telemetry_request);

#if BDSHOT
// flags for reception or transmission:
static bool bdshot_reception_1 = true;
static bool bdshot_reception_2 = true;
#endif

// GPDMA1_Channel0 replaces DMA2_Stream6 (motors 1&4, GPIOA, TIM1_CH1 request).
void GPDMA1_Channel0_IRQHandler(void)
{
    if (GPDMA1_Channel0->CSR & DMA_CSR_TCF)
    {
        GPDMA1_Channel0->CFCR |= DMA_CFCR_TCF;

#if BDSHOT
        if (bdshot_reception_1)
        {
            // set GPIOs as inputs:
            GPIOA->MODER &= ~GPIO_MODER_MODE2;
            GPIOA->MODER &= ~GPIO_MODER_MODE3;
            // set pull up for those pins:
            GPIOA->PUPDR |= GPIO_PUPDR_PUPD2_0 | GPIO_PUPDR_PUPD3_0;

            // set timer:
            TIM1->ARR = DSHOT_BB_FRAME_LENGTH * DSHOT_MODE / BDSHOT_RESPONSE_BITRATE / BDSHOT_RESPONSE_OVERSAMPLING - 1;
            TIM1->CCR1 = DSHOT_BB_FRAME_LENGTH * DSHOT_MODE / BDSHOT_RESPONSE_BITRATE / BDSHOT_RESPONSE_OVERSAMPLING;

            // RX direction: source (GPIOA->IDR) fixed, destination (buffer)
            // increments; CTR2.DREQ=0 paces the source side.
            GPDMA1_Channel0->CTR1 = (2UL << DMA_CTR1_SDW_LOG2_Pos) | (2UL << DMA_CTR1_DDW_LOG2_Pos)
                                   | DMA_CTR1_DINC;
            GPDMA1_Channel0->CTR2 = (GPDMA1_REQUEST_TIM1_CH1 << DMA_CTR2_REQSEL_Pos);
            GPDMA1_Channel0->CSAR = (uint32_t)(&(GPIOA->IDR));
            GPDMA1_Channel0->CDAR = (uint32_t)(dshot_bb_buffer_1_4_r);
            // Main idea:
            // After sending DShot frame to ESC start receiving GPIO values.
            // Capture data (probing longer than ESC response).
            // There is ~33 [us] gap before the response so it is necessary to add more samples.
            // CBR1.BNDT is in BYTES (word transfers -> x4 the item count):
            GPDMA1_Channel0->CBR1 = BDSHOT_RESPONSE_BUFFER_SIZE * 4;

            GPDMA1_Channel0->CCR |= DMA_CCR_EN;
            bdshot_reception_1 = false;
        }
        else
        {
            motors_ready_1 = true;  // Set ready after reception completes
        }
#else
        motors_ready_1 = true;  // Set ready after send completes (normal DShot)
#endif
    }

    if (GPDMA1_Channel0->CSR & DMA_CSR_HTF) GPDMA1_Channel0->CFCR |= DMA_CFCR_HTF;
    if (GPDMA1_Channel0->CSR & DMA_CSR_DTEF) GPDMA1_Channel0->CFCR |= DMA_CFCR_DTEF;
    if (GPDMA1_Channel0->CSR & DMA_CSR_USEF) GPDMA1_Channel0->CFCR |= DMA_CFCR_USEF;
    if (GPDMA1_Channel0->CSR & DMA_CSR_ULEF) GPDMA1_Channel0->CFCR |= DMA_CFCR_ULEF;
}

// GPDMA1_Channel1 replaces DMA2_Stream2 (motors 2&3, GPIOB, TIM8_CH1 request).
void GPDMA1_Channel1_IRQHandler(void)
{
    if (GPDMA1_Channel1->CSR & DMA_CSR_TCF)
    {
        GPDMA1_Channel1->CFCR |= DMA_CFCR_TCF;

#if BDSHOT
        if (bdshot_reception_2)
        {
            // set GPIOs as inputs:
            GPIOB->MODER &= ~GPIO_MODER_MODE0;
            GPIOB->MODER &= ~GPIO_MODER_MODE1;
            // set pull up for these pins:
            GPIOB->PUPDR |= GPIO_PUPDR_PUPD0_0 | GPIO_PUPDR_PUPD1_0;

            // set timer:
            TIM8->ARR = DSHOT_BB_FRAME_LENGTH * DSHOT_MODE / BDSHOT_RESPONSE_BITRATE / BDSHOT_RESPONSE_OVERSAMPLING - 1;
            TIM8->CCR1 = DSHOT_BB_FRAME_LENGTH * DSHOT_MODE / BDSHOT_RESPONSE_BITRATE / BDSHOT_RESPONSE_OVERSAMPLING;

            // RX direction: source (GPIOB->IDR) fixed, destination (buffer)
            // increments; CTR2.DREQ=0 paces the source side.
            GPDMA1_Channel1->CTR1 = (2UL << DMA_CTR1_SDW_LOG2_Pos) | (2UL << DMA_CTR1_DDW_LOG2_Pos)
                                   | DMA_CTR1_DINC;
            GPDMA1_Channel1->CTR2 = (GPDMA1_REQUEST_TIM8_CH1 << DMA_CTR2_REQSEL_Pos);
            GPDMA1_Channel1->CSAR = (uint32_t)(&(GPIOB->IDR));
            GPDMA1_Channel1->CDAR = (uint32_t)(dshot_bb_buffer_2_3_r);
            // Main idea:
            // After sending DShot frame to ESC start receiving GPIO values.
            // Capture data (probing longer than ESC response).
            // There is ~33 [us] gap before the response so it is necessary to add more samples.
            // CBR1.BNDT is in BYTES (word transfers -> x4 the item count):
            GPDMA1_Channel1->CBR1 = BDSHOT_RESPONSE_BUFFER_SIZE * 4;

            GPDMA1_Channel1->CCR |= DMA_CCR_EN;
            bdshot_reception_2 = false;
        }
        else
        {
            motors_ready_2 = true;  // Set ready after reception completes
        }
#else
        motors_ready_2 = true;  // Set ready after send completes (normal DShot)
#endif
    }

    if (GPDMA1_Channel1->CSR & DMA_CSR_HTF) GPDMA1_Channel1->CFCR |= DMA_CFCR_HTF;
    if (GPDMA1_Channel1->CSR & DMA_CSR_DTEF) GPDMA1_Channel1->CFCR |= DMA_CFCR_DTEF;
    if (GPDMA1_Channel1->CSR & DMA_CSR_USEF) GPDMA1_Channel1->CFCR |= DMA_CFCR_USEF;
    if (GPDMA1_Channel1->CSR & DMA_CSR_ULEF) GPDMA1_Channel1->CFCR |= DMA_CFCR_ULEF;
}

// Set only while send_dshot_command_all() is running - see update_motors().
static volatile bool force_telem_bit = false;

/*
 * Send a DShot special command to all four motors.
 *
 * Commands live in the 1..47 range of the same 11-bit field as throttle, which
 * is why anything below 48 is not a throttle. Two things make a command stick,
 * and the ESC ignores it without them: the telemetry request bit must be set,
 * and the command must be repeated - the EDT spec asks for at least 6 of
 * command 13 in a row, so callers should pass a comfortable margin.
 *
 * Throttle is forced to the command value here and restored on exit, so this
 * must only run with the motors disarmed. Each repeat waits for the BDShot
 * cycle (bounded) and then leaves a 1ms gap, matching the disarm loop in
 * main() that this sits next to.
 */
void send_dshot_command_all(uint16_t command, uint8_t repeats)
{
    if (command == 0 || command > 47) return;   // not a command value
    if (!motor_1_value_pointer || !motor_2_value_pointer
        || !motor_3_value_pointer || !motor_4_value_pointer) return;

    const uint16_t saved_1 = *motor_1_value_pointer;
    const uint16_t saved_2 = *motor_2_value_pointer;
    const uint16_t saved_3 = *motor_3_value_pointer;
    const uint16_t saved_4 = *motor_4_value_pointer;

    *motor_1_value_pointer = command;
    *motor_2_value_pointer = command;
    *motor_3_value_pointer = command;
    *motor_4_value_pointer = command;
    force_telem_bit = true;

    for (uint8_t i = 0; i < repeats; i++) {
        update_motors();
        uint64_t t0 = get_global_time();
        while (!(motors_ready_1 && motors_ready_2)) {
            if (get_global_time() - t0 > 10000) break;   // 10 ms cap per cycle
        }
        delay_micro(1000);
    }

    force_telem_bit = false;

    *motor_1_value_pointer = saved_1;
    *motor_2_value_pointer = saved_2;
    *motor_3_value_pointer = saved_3;
    *motor_4_value_pointer = saved_4;
}

void update_motors()
{
    /*
     * Wait for the previous transaction to complete - BOUNDED.
     *
     * This was an unbounded spin, which made a single missed BDShot cycle
     * permanent and fatal: if either channel's response capture never
     * completed, its motors_ready flag never got set and this loop never
     * exited. That took down everything the main loop drives - DShot output,
     * host feedback, and the DFU-entry poll, so ./flash_dfu.sh could not even
     * recover the board and it needed a BOOT0 tap.
     *
     * The caller in main() already caps its own wait at 10ms; match it here so
     * a lost cycle costs one frame and the system carries on. The flags are
     * cleared unconditionally below either way, so the next cycle starts clean.
     */
    uint64_t t_wait = get_global_time();
    while (!motors_ready_1 || !motors_ready_2) {
        if (get_global_time() - t_wait > 10000) break;   // 10 ms
    }
    motors_ready_1 = false;
    motors_ready_2 = false;

    // prepare for sending:
#if BDSHOT
    process_telemetry();
#endif

    // KISS telemetry is requested by setting the DShot telemetry bit, and that
    // bit is the only way to ask for it - an ESC that never sees it never
    // transmits on its telemetry pad. Consumed here so the bit is raised on
    // exactly one frame per request, matching Betaflight's esc_sensor. The
    // eRPM response on the signal wire is unaffected either way: bidirectional
    // DShot sends that back regardless of the request bit.
    //
    // force_telem_bit overrides all of that while a DShot command is being
    // sent: commands are only honoured when the telemetry bit is set on every
    // repeat. See send_dshot_command_all().
    const uint8_t telem_req = kiss_consume_telemetry_request();
    const bool t1 = force_telem_bit || DSHOT_TELEMETRY_BIT || (telem_req & (1u << 0));
    const bool t2 = force_telem_bit || DSHOT_TELEMETRY_BIT || (telem_req & (1u << 1));
    const bool t3 = force_telem_bit || DSHOT_TELEMETRY_BIT || (telem_req & (1u << 2));
    const bool t4 = force_telem_bit || DSHOT_TELEMETRY_BIT || (telem_req & (1u << 3));

    fill_bb_buffer(prepare_package(*motor_1_value_pointer, t1),
                   prepare_package(*motor_2_value_pointer, t2),
                   prepare_package(*motor_3_value_pointer, t3),
                   prepare_package(*motor_4_value_pointer, t4));

#if BDSHOT
    bdshot_reception_1 = true;
    bdshot_reception_2 = true;
#endif

#if BDSHOT
    // NEW: Set ODR high for motor pins before switching to output (ensures idle high)
    GPIOA->ODR |= (1 << MOTOR_1) | (1 << MOTOR_4);  // PA3 and PA2
    GPIOB->ODR |= (1 << MOTOR_2) | (1 << MOTOR_3);  // PB0 and PB1
#else
    // Set ODR low for motor pins before switching to output (ensures idle low)
    GPIOA->ODR &= ~((1 << MOTOR_1) | (1 << MOTOR_4));
    GPIOB->ODR &= ~((1 << MOTOR_2) | (1 << MOTOR_3));
#endif

    // set GPIOs as output:
    GPIOB->MODER |= GPIO_MODER_MODE0_0;
    GPIOB->MODER |= GPIO_MODER_MODE1_0;
    GPIOA->MODER |= GPIO_MODER_MODE2_0;
    GPIOA->MODER |= GPIO_MODER_MODE3_0;

    // TX direction: source (buffer) increments, destination (BSRR) fixed;
    // CTR2.DREQ=1 paces the destination side.
    GPDMA1_Channel0->CTR1 = (2UL << DMA_CTR1_SDW_LOG2_Pos) | (2UL << DMA_CTR1_DDW_LOG2_Pos)
                           | DMA_CTR1_SINC;
    GPDMA1_Channel0->CTR2 = (GPDMA1_REQUEST_TIM1_CH1 << DMA_CTR2_REQSEL_Pos) | DMA_CTR2_DREQ;
    GPDMA1_Channel0->CSAR = (uint32_t)(dshot_bb_buffer_1_4);
    GPDMA1_Channel0->CDAR = (uint32_t)(&(GPIOA->BSRR));
    GPDMA1_Channel0->CBR1 = (DSHOT_BB_BUFFER_LENGTH * DSHOT_BB_FRAME_SECTIONS) * 4; // bytes

    GPDMA1_Channel1->CTR1 = (2UL << DMA_CTR1_SDW_LOG2_Pos) | (2UL << DMA_CTR1_DDW_LOG2_Pos)
                           | DMA_CTR1_SINC;
    GPDMA1_Channel1->CTR2 = (GPDMA1_REQUEST_TIM8_CH1 << DMA_CTR2_REQSEL_Pos) | DMA_CTR2_DREQ;
    GPDMA1_Channel1->CSAR = (uint32_t)(dshot_bb_buffer_2_3);
    GPDMA1_Channel1->CDAR = (uint32_t)(&(GPIOB->BSRR));
    GPDMA1_Channel1->CBR1 = (DSHOT_BB_BUFFER_LENGTH * DSHOT_BB_FRAME_SECTIONS) * 4; // bytes

#if defined(BIT_BANGING_V1)

    // Main idea:
    // Every bit frame is divided in sections and for each section DMA request is generated.
    // After some sections (at beginning, after 0-bit time and after 1-bit time) to GPIO register can be sent value to set 1 or to set 0.
    // For rest of the sections 0x0 is sent so GPIOs don't change values.
    // It uses only 1 CCR on each timer.
    // Idea for reception is the same.

    //	TIM1 setup:
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->ARR = DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS - 1;
    TIM1->CCR1 = DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS;

    // TIM8 setup:
    TIM8->CR1 &= ~TIM_CR1_CEN; // Fixed typo from original (TIM1->CR1 was repeated)
    TIM8->CCR1 = DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS;
    TIM8->ARR = DSHOT_BB_FRAME_LENGTH / DSHOT_BB_FRAME_SECTIONS - 1;

    //  send:
    GPDMA1_Channel0->CCR |= DMA_CCR_EN;
    GPDMA1_Channel1->CCR |= DMA_CCR_EN;

    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
    TIM8->EGR |= TIM_EGR_UG;
    TIM8->CR1 |= TIM_CR1_CEN;

#elif defined(BIT_BANGING_V2)

    // Main idea:
    // DMA requests generated at beginning, after 0-bit time and after 1-bit time
    // for each bit there is only 3 sections -> buffers are much smaller than in version 1
    // but uses 3 CCR for each timer (probably not big deal)
    // It works for transferring but for reception it is not useful

    //	TIM1 setup:
    TIM1->CCR1 = 0;
    TIM1->CCR2 = DSHOT_BB_0_LENGTH;
    TIM1->CCR3 = DSHOT_BB_1_LENGTH;
    TIM1->ARR = DSHOT_BB_FRAME_LENGTH - 1;

    // TIM8 setup:
    TIM8->CCR1 = 0;
    TIM8->CCR2 = DSHOT_BB_0_LENGTH;
    TIM8->CCR3 = DSHOT_BB_1_LENGTH;
    TIM8->ARR = DSHOT_BB_FRAME_LENGTH - 1;

    //  send:
    TIM1->EGR |= TIM_EGR_UG;
    TIM1->CR1 |= TIM_CR1_CEN;
    TIM8->EGR |= TIM_EGR_UG;
    TIM8->CR1 |= TIM_CR1_CEN;

    GPDMA1_Channel0->CCR |= DMA_CCR_EN;
    GPDMA1_Channel1->CCR |= DMA_CCR_EN;
#endif
}

#if defined(BIT_BANGING_V1)

void preset_bb_buffers()
{
    // these values are constant so they should be set once in the setup routine:
    for (uint16_t i = 0; i < DSHOT_BB_BUFFER_LENGTH * DSHOT_BB_FRAME_SECTIONS; i++)
    {
        // set all bits to 0x00. after that state of GPIOs outputs will stay the same:
        dshot_bb_buffer_1_4[i] = 0x00;
        dshot_bb_buffer_2_3[i] = 0x00;
    }
    for (uint8_t i = 0; i < DSHOT_BB_BUFFER_LENGTH - 3; i++)
    {
        // 2 last bit will stay always high (it is for ESC to capture dshot frame to the end) + 1 extra high at front
        // each bit is starting with lowering edge and after DSHOT_BB_1_LENGTH is rising (for 0-bit it rises earlier but always is high after 1-bit time)
#if BDSHOT
        // set low edge at the beginning of each bit (shifted by +1 for extra high at front):
        dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BR0 << MOTOR_1 | GPIO_BSRR_BR0 << MOTOR_4;
        dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BR0 << MOTOR_2 | GPIO_BSRR_BR0 << MOTOR_3;
        // set high after 1-bit length:
        dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_1_LENGTH - 1] = GPIO_BSRR_BS0 << MOTOR_1 | GPIO_BSRR_BS0 << MOTOR_4;
        dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_1_LENGTH - 1] = GPIO_BSRR_BS0 << MOTOR_2 | GPIO_BSRR_BS0 << MOTOR_3;
#else
        // set high edge at the beginning of each bit (shifted by +1 for extra low at front):
        dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BS0 << MOTOR_1 | GPIO_BSRR_BS0 << MOTOR_4;
        dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BS0 << MOTOR_2 | GPIO_BSRR_BS0 << MOTOR_3;
        // set low after 1-bit length:
        dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_1_LENGTH - 1] = GPIO_BSRR_BR0 << MOTOR_1 | GPIO_BSRR_BR0 << MOTOR_4;
        dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_1_LENGTH - 1] = GPIO_BSRR_BR0 << MOTOR_2 | GPIO_BSRR_BR0 << MOTOR_3;
#endif
    }
}

static void fill_bb_buffer(uint16_t m1_value, uint16_t m2_value, uint16_t m3_value,
                           uint16_t m4_value)
{
    // For each bit DMA is transferring DSHOT_BB_FRAME_SECTION times data into GPIO register. But we need to decide only about 3 values (beginning, 0-bit time, 1-bit time).
    // For rest values we send 0x0 into register so GPIOs stay the same.
    // Moreover each bit is preset (lowering edge at first and rising edge after DSHOT_1_length rest values are 0x0 so there will be no changes in GPIO output registers).
    // Now it is needed to only decide about rising edge after DSHOT_0_length (if bit is 0) or setting 0 so LOW state will stay until DSHOT_1_length.
    // In addition 2 last bits are set always high (ESC needs time for proper signal detection and those high values define end of the transmission).
    // NEW: Extra high bit at front (positions shifted by +1; first bit all 0x00 to stay high).

    for (uint8_t i = 0; i < DSHOT_BB_BUFFER_LENGTH - 3; i++) // for 16 data bits (i=0 to 15)
    {
#if BDSHOT
        if (1 << (15 - i) & m1_value) // MSB first (decoupled from buffer length)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = 0x00;
        }
        else
        {
            // if bit is zero set rising edge after DSHOT_0_length:
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = GPIO_BSRR_BS0 << MOTOR_1;
        }
        if (1 << (15 - i) & m2_value)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = 0x00;
        }
        else
        {
            // if bit is zero set rising edge after DSHOT_0_length:
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = GPIO_BSRR_BS0 << MOTOR_2;
        }
        if (1 << (15 - i) & m3_value)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= 0x00;
        }
        else
        {
            // if bit is zero set rising edge after DSHOT_0_length:
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= GPIO_BSRR_BS0 << MOTOR_3;
        }
        if (1 << (15 - i) & m4_value)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= 0x00;
        }
        else
        {
            // if bit is zero set rising edge after DSHOT_0_length:
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= GPIO_BSRR_BS0 << MOTOR_4;
        }
#else
        if (1 << (15 - i) & m1_value) // if bit is one (long high)
        {
            // send 0x00 so no change (stay high until 1_length)
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = 0x00;
        }
        else // bit is zero (short high)
        {
            // set falling edge after DSHOT_0_length
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = GPIO_BSRR_BR0 << MOTOR_1;
        }
        if (1 << (15 - i) & m2_value)
        {
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = 0x00;
        }
        else
        {
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] = GPIO_BSRR_BR0 << MOTOR_2;
        }
        if (1 << (15 - i) & m3_value)
        {
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= 0x00;
        }
        else
        {
            dshot_bb_buffer_2_3[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= GPIO_BSRR_BR0 << MOTOR_3;
        }
        if (1 << (15 - i) & m4_value)
        {
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= 0x00;
        }
        else
        {
            dshot_bb_buffer_1_4[(i + 1) * DSHOT_BB_FRAME_SECTIONS + DSHOT_BB_0_LENGTH - 1] |= GPIO_BSRR_BR0 << MOTOR_4;
        }
#endif
    }
}

#elif defined(BIT_BANGING_V2)

void preset_bb_buffers()
{

    // this values are constant so they can be set once in the setup rutine:

    // make 2 high frames after Dshot frame:
    for (uint8_t i = 0; i < DSHOT_BB_FRAME_SECTIONS * 2; i++)
    {
#if BDSHOT
        dshot_bb_buffer_1_4[(DSHOT_BUFFER_LENGTH)*DSHOT_BB_FRAME_SECTIONS - i - 1] = GPIO_BSRR_BS0 << MOTOR_1 | GPIO_BSRR_BS0 << MOTOR_4;
        dshot_bb_buffer_2_3[(DSHOT_BUFFER_LENGTH)*DSHOT_BB_FRAME_SECTIONS - i - 1] = GPIO_BSRR_BS0 << MOTOR_2 | GPIO_BSRR_BS0 << MOTOR_3;
#else
        dshot_bb_buffer_1_4[(DSHOT_BUFFER_LENGTH)*DSHOT_BB_FRAME_SECTIONS - i - 1] = GPIO_BSRR_BR0 << MOTOR_1 | GPIO_BSRR_BR0 << MOTOR_4;
        dshot_bb_buffer_2_3[(DSHOT_BUFFER_LENGTH)*DSHOT_BB_FRAME_SECTIONS - i - 1] = GPIO_BSRR_BR0 << MOTOR_2 | GPIO_BSRR_BR0 << MOTOR_3;
#endif
    }
    for (uint8_t i = 0; i < (DSHOT_BB_BUFFER_LENGTH - 2); i++) // last 2 bits are always high (logic 0)
    {
#if BDSHOT
        //  first section always lower edge:
        dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BR0 << MOTOR_1 | GPIO_BSRR_BR0 << MOTOR_4;
        dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BR0 << MOTOR_2 | GPIO_BSRR_BR0 << MOTOR_3;

        // last section always rise edge:
        dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 2] = GPIO_BSRR_BS0 << MOTOR_1 | GPIO_BSRR_BS0 << MOTOR_4;
        dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 2] = GPIO_BSRR_BS0 << MOTOR_2 | GPIO_BSRR_BS0 << MOTOR_3;
#else
        // first section always rise edge:
        dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BS0 << MOTOR_1 | GPIO_BSRR_BS0 << MOTOR_4;
        dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS] = GPIO_BSRR_BS0 << MOTOR_2 | GPIO_BSRR_BS0 << MOTOR_3;

        // last section always lower edge:
        dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 2] = GPIO_BSRR_BR0 << MOTOR_1 | GPIO_BSRR_BR0 << MOTOR_4;
        dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 2] = GPIO_BSRR_BR0 << MOTOR_2 | GPIO_BSRR_BR0 << MOTOR_3;
#endif
    }
}

static void fill_bb_buffer(uint16_t m1_value, uint16_t m2_value, uint16_t m3_value,
                           uint16_t m4_value)
{
    // each bite frame is divided in sections where slope can vary:
    for (uint8_t i = 0; i < (DSHOT_BB_BUFFER_LENGTH - 2); i++) // last 2 bits are always high (logic 0)
    {
#if BDSHOT
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m1_value)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] = 0x00;
        }
        else
        {
            // if bit is zero set high:
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] = GPIO_BSRR_BS0 << MOTOR_1;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m2_value)
        {
            // if bit is one send 0x00 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] = 0x00;
        }
        else
        {
            // if bit is zero set high:
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] = GPIO_BSRR_BS0 << MOTOR_2;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m3_value)
        {
            // if bit is one send 0 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] |= 0x00;
        }
        else
        {
            // if bit is zero set high:
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] |= GPIO_BSRR_BS0 << MOTOR_3;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m4_value)
        {
            // if bit is one send 0 so that GPIOs output will not change (will stay low):
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] |= 0x00;
        }
        else
        {
            // if bit is zero set high:
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] |= GPIO_BSRR_BS0 << MOTOR_4;
        }
#else
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m1_value)
        {
            // if bit is one (long high) send 0x00 no change (stay high)
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] = 0x00;
        }
        else
        {
            // if bit is zero set low:
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] = GPIO_BSRR_BR0 << MOTOR_1;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m2_value)
        {
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] = 0x00;
        }
        else
        {
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] = GPIO_BSRR_BR0 << MOTOR_2;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m3_value)
        {
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] |= 0x00;
        }
        else
        {
            dshot_bb_buffer_2_3[i * DSHOT_BB_FRAME_SECTIONS + 1] |= GPIO_BSRR_BR0 << MOTOR_3;
        }
        if ((1 << (DSHOT_BB_BUFFER_LENGTH - 3 - i)) & m4_value)
        {
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] |= 0x00;
        }
        else
        {
            dshot_bb_buffer_1_4[i * DSHOT_BB_FRAME_SECTIONS + 1] |= GPIO_BSRR_BR0 << MOTOR_4;
        }
#endif
    }
}
#endif

#if BDSHOT
static uint16_t calculate_checksum(uint16_t value_12bit)
{
    uint16_t crc = value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8);
    crc = ~crc;
    return crc & 0x0F;
}
#else
static uint16_t calculate_checksum(uint16_t value_12bit)
{
    uint16_t crc = value_12bit ^ (value_12bit >> 4) ^ (value_12bit >> 8);
    return crc & 0x0F;
}
#endif

// packs throttle + telemetry bit into 12-bit payload
static uint16_t pack_telemetry_bit_to_value(uint16_t throttle_value, bool telemetry_request)
{
    if (throttle_value > 2047) {
        return 0; // or handle error
    }
    uint16_t telem_bit = telemetry_request ? 1 : 0;
    return (throttle_value << 1) | telem_bit;
}


static uint16_t prepare_package(uint16_t value, bool telemetry_request)
{
    if (value > 2047) {
        return 0;
    }

    // Pack 11-bit throttle + 1-bit telemetry request (0 = no request)
    uint16_t value_12bit = pack_telemetry_bit_to_value(value, telemetry_request);

    // Calculate correct 4-bit inverted XOR checksum
    uint16_t checksum = calculate_checksum(value_12bit);

    // Final 16-bit frame: [12-bit payload][4-bit CRC]
    return (value_12bit << 4) | checksum;
}