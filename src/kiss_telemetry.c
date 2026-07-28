#include "kiss_telemetry.h"
#include "stm32h5xx.h"
#include "global_constants.h"  // For MOTORS_COUNT
#include "timer.h"            // For delay_micro
#include "setup.h"            // For USART3_SendString
#include <stdio.h>            // For sprintf (printing)
#include "global_variables.h"
#include <math.h>             // For fabsf
#include "filters.h"

// Definitions with "kiss_" prefix
uint8_t kiss_rx_buffer[10] = {0};
float kiss_temp = 0.0f;
float kiss_volt = 0.0f;
float kiss_curr = 0.0f;
float kiss_consumption = 0.0f;

// CRC8 functions from KISS protocol PDF (unchanged)
static uint8_t update_crc8(uint8_t crc, uint8_t crc_seed) {
    uint8_t crc_u = crc ^ crc_seed;
    for (uint8_t i = 0; i < 8; i++) {
        crc_u = (crc_u & 0x80) ? 0x7 ^ (crc_u << 1) : (crc_u << 1);
    }
    return crc_u;
}

static uint8_t get_crc8(uint8_t *Buf, uint8_t BufLen) {
    uint8_t crc = 0;
    for (uint8_t i = 0; i < BufLen; i++) {
        crc = update_crc8(Buf[i], crc);
    }
    return crc;
}

// Request KISS telemetry by sending a 30µs high pulse on the specified motor's signal pin
// Saves and restores pin mode to avoid interfering with BDShot operations
void kiss_request_telemetry(uint8_t motor) {
    if (motor >= MOTORS_COUNT) return;

    uint8_t pin_num;
    GPIO_TypeDef *gpio;
    switch (motor) {
        case 0: gpio = GPIOA; pin_num = MOTOR_1; break;  // PA3
        case 1: gpio = GPIOB; pin_num = MOTOR_2; break;  // PB0
        case 2: gpio = GPIOB; pin_num = MOTOR_3; break;  // PB1
        case 3: gpio = GPIOA; pin_num = MOTOR_4; break;  // PA2
        default: return;
    }

    // Stop DMA. Unlike the completion-triggered restarts elsewhere, this can
    // interrupt a transfer that's still armed/mid-wait, so GPDMA needs the
    // real abort sequence (confirmed against ST's HAL_DMA_Abort): suspend,
    // wait for the suspend-complete flag, then reset - just clearing EN is
    // not guaranteed to stop it cleanly.
    GPDMA1_Channel2->CCR |= DMA_CCR_SUSP;
    while (!(GPDMA1_Channel2->CSR & DMA_CSR_SUSPF));
    GPDMA1_Channel2->CCR |= DMA_CCR_RESET;
    GPDMA1_Channel2->CFCR = DMA_CFCR_TCF | DMA_CFCR_HTF | DMA_CFCR_DTEF
                           | DMA_CFCR_ULEF | DMA_CFCR_USEF | DMA_CFCR_SUSPF | DMA_CFCR_TOF;

    // Clear USART error flags and drain RX if any data
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    while (USART3->ISR & USART_ISR_RXNE) {
        (void)USART3->RDR;
    }

    // Save current MODER
    uint32_t saved_moder = gpio->MODER;

    // Set to output mode (01)
    gpio->MODER = (saved_moder & ~(3UL << (pin_num * 2))) | (1UL << (pin_num * 2));

    // Set high
    gpio->BSRR = (1UL << pin_num);

    // Wait 30µs
    delay_micro(30);

    // Set low
    gpio->BSRR = (1UL << (pin_num + 16));

    // Restore original MODER
    gpio->MODER = saved_moder;

    // Small delay to allow ESC to start sending
    delay_micro(20);

    // Restart DMA fresh
    GPDMA1_Channel2->CDAR = (uint32_t)kiss_rx_buffer;
    GPDMA1_Channel2->CBR1 = 10; // bytes (byte-sized transfers, no x4 needed here)
    GPDMA1_Channel2->CCR |= DMA_CCR_EN;
}

// Setup GPDMA1_Channel2 for USART3 RX (KISS telemetry input on PB11) -
// replaces DMA1_Stream1/channel4 on the F405.
void setup_kiss_dma(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPDMA1EN;

    GPDMA1_Channel2->CCR = 0x0;
    while (GPDMA1_Channel2->CCR & DMA_CCR_EN);
    GPDMA1_Channel2->CLBAR = 0x0;
    GPDMA1_Channel2->CLLR = 0x0; // no linked list, single-block transfers

    // Byte-sized, peripheral(USART3->RDR, fixed) -> memory(kiss_rx_buffer, increments):
    GPDMA1_Channel2->CTR1 = (0UL << DMA_CTR1_SDW_LOG2_Pos) | (0UL << DMA_CTR1_DDW_LOG2_Pos)
                           | DMA_CTR1_DINC;
    // Source-paced (RX direction, DREQ=0):
    GPDMA1_Channel2->CTR2 = (GPDMA1_REQUEST_USART3_RX << DMA_CTR2_REQSEL_Pos);

    GPDMA1_Channel2->CSAR = (uint32_t)&(USART3->RDR);
    GPDMA1_Channel2->CDAR = (uint32_t)kiss_rx_buffer;
    GPDMA1_Channel2->CBR1 = 10; // 10 bytes for KISS packet

    GPDMA1_Channel2->CCR |= DMA_CCR_TCIE | DMA_CCR_PRIO_0;

    // Enable DMA receiver in USART3
    USART3->CR3 |= USART_CR3_DMAR;

    // Start DMA
    GPDMA1_Channel2->CCR |= DMA_CCR_EN;
}

// DMA IRQ for KISS telemetry reception (processes packet, validates CRC, stores values, prints on debug serial)
void GPDMA1_Channel2_IRQHandler(void) {
    if (GPDMA1_Channel2->CSR & DMA_CSR_TCF) {
        GPDMA1_Channel2->CFCR |= DMA_CFCR_TCF;

        // Validate CRC (over first 9 bytes)
        uint8_t computed_crc = get_crc8(kiss_rx_buffer, 9);
        if (computed_crc == kiss_rx_buffer[9]) {
            // Parse KISS packet (independent of EDT/BDShot telemetry)
            float new_temp = (int8_t)kiss_rx_buffer[0];  // Temperature in °C
            float new_volt = ((kiss_rx_buffer[1] << 8) | kiss_rx_buffer[2]) * 0.01f;  // Voltage in V
            float new_curr = ((kiss_rx_buffer[3] << 8) | kiss_rx_buffer[4]) * 0.01f;  // Current in A
            float new_consumption = (kiss_rx_buffer[5] << 8) | kiss_rx_buffer[6];    // Consumption in mAh (no filter, cumulative)

            last_kiss_time = get_global_time();

            bool volt_valid = (new_volt > 0.0f && new_volt <= 27.0f);
            bool update_volt = volt_valid;

            if (voltage_calibrated) {
                if (fabsf(new_volt - kiss_volt) > 0.5f) {
                    update_volt = false;
                }
            } else {
                if (calib_sample_count == 0) {
                    calib_start_time = last_kiss_time;
                }
                if (volt_valid && calib_sample_count < MAX_CALIB_SAMPLES) {
                    calib_volt_samples[calib_sample_count++] = new_volt;
                }
                if (last_kiss_time - calib_start_time >= CALIB_WINDOW_US && calib_sample_count >= MIN_CALIB_SAMPLES) {
                    float median = get_float_median(calib_volt_samples, calib_sample_count);
                    if (median > 0.0f && median <= 27.0f) {
                        kiss_volt = median;
                        voltage_calibrated = true;
                    }
                    calib_sample_count = 0;
                }
                update_volt = false;
            }

            if (volt_valid) {
                // Apply EMA filtering for accuracy
                kiss_temp = EMA_ALPHA * new_temp + (1 - EMA_ALPHA) * kiss_temp;
                kiss_curr = EMA_ALPHA * new_curr + (1 - EMA_ALPHA) * kiss_curr;
                kiss_consumption = new_consumption;  // Update consumption only if valid

                if (update_volt) {
                    kiss_volt = EMA_ALPHA * new_volt + (1 - EMA_ALPHA) * kiss_volt;
                }

                new_kiss_data = true;

                // Print on debug serial (PB10, USART3 TX)
                // char buf[128];
                // sprintf(buf, "T:%.1f V:%.2f C:%.2f A:%.0f",
                //         kiss_temp, kiss_volt, kiss_curr, kiss_consumption);
                // USART3_SendString(buf);
            }
        } else {
            // Optional: Print invalid CRC for debugging
            // char invalid_buf[64];
            // sprintf(invalid_buf, "Invalid CRC: Computed %02X, Received %02X", computed_crc, kiss_rx_buffer[9]);
            // USART3_SendString(invalid_buf);
        }
    }

    // Clear other flags
    if (GPDMA1_Channel2->CSR & DMA_CSR_HTF) GPDMA1_Channel2->CFCR |= DMA_CFCR_HTF;
    if (GPDMA1_Channel2->CSR & DMA_CSR_DTEF) GPDMA1_Channel2->CFCR |= DMA_CFCR_DTEF;
    if (GPDMA1_Channel2->CSR & DMA_CSR_ULEF) GPDMA1_Channel2->CFCR |= DMA_CFCR_ULEF;
    if (GPDMA1_Channel2->CSR & DMA_CSR_USEF) GPDMA1_Channel2->CFCR |= DMA_CFCR_USEF;

    // Clear USART errors and drain RX
    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    while (USART3->ISR & USART_ISR_RXNE) {
        (void)USART3->RDR;
    }

    // Restart DMA for next packet (previous transfer already completed, TC
    // fired above - a plain EN clear/re-set is safe here, no SUSP/RESET
    // abort needed, same as the bdshot.c motor channels).
    GPDMA1_Channel2->CCR &= ~DMA_CCR_EN;
    while (GPDMA1_Channel2->CCR & DMA_CCR_EN);
    GPDMA1_Channel2->CDAR = (uint32_t)kiss_rx_buffer;
    GPDMA1_Channel2->CBR1 = 10;
    GPDMA1_Channel2->CCR |= DMA_CCR_EN;
}
