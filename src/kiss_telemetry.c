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

// Diagnostic counters. These exist to answer the one question that is otherwise
// impossible to answer from the host: when the GUI shows zeros, is the ESC
// sending nothing at all, or sending packets that fail CRC? Readable over the
// host link with MSP_KISS_DIAG - see python/kiss_diag.py.
//   dma_irq  == 0  -> no bytes arriving: telemetry wire, ESC setting, or baud
//   dma_irq  >  0, crc_fail high -> bytes arriving but corrupt: baud/wiring/noise
//   ok_count >  0  -> telemetry is being decoded; any zeros are real readings
uint32_t kiss_dma_irq_count   = 0;
uint32_t kiss_rx_ok_count     = 0;
uint32_t kiss_crc_fail_count  = 0;
uint32_t kiss_idle_resync_count = 0;  // IDLE interrupts: one per inter-frame gap

// Set by USART3_IRQHandler, consumed by kiss_service_resync() in the main loop.
// The ISR must stay trivial - see the comment on USART3_IRQHandler.
volatile bool kiss_resync_pending = false;

// Verbatim copy of the most recent frame that PASSED CRC, before any scaling,
// clamping or filtering. Readable over the host link with MSP_KISS_RAW. This is
// what separates "the firmware is parsing the frame wrong" from "the ESC really
// is reporting that" - questions like a 95A reading on an unloaded bench motor
// are otherwise pure speculation from the decoded value alone.
uint8_t kiss_last_good_frame[10] = {0};

// EMA seeding: the filters start at 0, so without this the first reading shows
// only EMA_ALPHA of its true value and takes ~1s of packets to converge.
static bool kiss_seeded = false;

// Fully programs and starts GPDMA1 Channel 2 for one 10-byte packet. Defined
// below; declared here because kiss_request_telemetry() re-arms with it.
static void kiss_dma_arm(void);

// Pending telemetry requests, one bit per motor. Set by
// kiss_request_telemetry(), consumed by update_motors() in bdshot.c, which
// raises the DShot telemetry bit in that motor's next frame. Volatile: written
// from the main loop, read from update_motors() which the DShot IRQs feed.
static volatile uint8_t kiss_telem_request_mask = 0;

uint8_t kiss_consume_telemetry_request(void)
{
    uint8_t mask = kiss_telem_request_mask;
    kiss_telem_request_mask = 0;
    return mask;
}

/*
 * The telemetry RX pad, per KISS_RX_PIN in global_constants.h. Both choices are
 * pin 11 with AF7, so only the port changes. KISS_RX_PORT_ID is reported to the
 * host so python/kiss_diag.py labels its output with the pin actually in use
 * rather than a hardcoded guess.
 */
#if KISS_RX_PIN == KISS_RX_ON_PC11
  #define KISS_RX_PORT     GPIOC
  #define KISS_RX_PORT_ID  2u   // 1 = GPIOB, 2 = GPIOC
#else
  #define KISS_RX_PORT     GPIOB
  #define KISS_RX_PORT_ID  1u
#endif

/*
 * Line-activity probe on the telemetry RX pin.
 *
 * When the counters above all read zero there are two very different causes and
 * no way to tell them apart from the host: either the ESC is not transmitting,
 * or it is transmitting and the USART/DMA is not picking it up (wrong alternate
 * function, wrong baud, DMA misconfigured...).
 *
 * IDR reflects the physical pad level regardless of what MODER says, so the pin
 * can be sampled without disturbing the USART configuration at all. Counting
 * edges over a window longer than the ESC's telemetry interval answers the
 * question directly:
 *
 *   edges == 0, level high -> idle line, ESC is sending nothing
 *   edges == 0, level low  -> line held low: wiring fault or ESC not powered
 *   edges >  0             -> the ESC IS transmitting; the fault is on our side
 */
volatile bool     kiss_probe_request = false;
volatile uint32_t kiss_probe_edges   = 0;
volatile uint32_t kiss_probe_high    = 0;   // samples seen high
volatile uint32_t kiss_probe_total   = 0;   // samples taken
volatile uint32_t kiss_probe_moder   = 0;   // GPIOB MODER field for pin 11
volatile uint32_t kiss_probe_pupd    = 0;   // GPIOB PUPDR field for pin 11
volatile uint32_t kiss_probe_afr     = 0;   // GPIOB AFR  field for pin 11
volatile uint32_t kiss_probe_gpio_high  = 0;  // pass-2 (forced input) high count
volatile uint32_t kiss_probe_gpio_total = 0;  // pass-2 sample count
volatile uint32_t kiss_probe_ctrl_high  = 0;  // PB10 control: high samples (pass 1)
volatile uint32_t kiss_probe_moder2     = 0;  // MODER for pin 11 DURING pass 2
volatile uint32_t kiss_probe_drive_high  = 0; // pass-3 (driven high) high count
volatile uint32_t kiss_probe_drive_total = 0; // pass-3 sample count
volatile uint32_t kiss_probe_port        = 0; // RX port in use: 1=GPIOB 2=GPIOC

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

/*
 * Ask one ESC for a KISS telemetry packet.
 *
 * THE REQUEST IS THE DSHOT TELEMETRY BIT - nothing else. An ESC sends its
 * 10-byte KISS frame out of the telemetry pad only after it decodes a DShot
 * frame whose telemetry request bit (bit 0 of the 12-bit payload, i.e. bit 4
 * of the 16-bit frame) is set. This is what Betaflight's esc_sensor does, and
 * what AM32 looks for; it works unchanged alongside bidirectional DShot, which
 * only inverts the CRC and leaves the request bit's meaning alone.
 *
 * This function used to instead drive the motor's signal pin high as a plain
 * GPIO for 30us and then wait for a reply. That is not a protocol any ESC
 * implements - it was invented, so the ESC was never actually asked for
 * anything and the telemetry wire stayed idle forever. eRPM kept working
 * throughout because bidirectional DShot returns it on the signal wire
 * unprompted, which is exactly why the two symptoms looked unrelated: the GUI
 * showed live eRPM next to four permanently-zero KISS fields. The 30us pulse
 * was also actively harmful, briefly fighting the bit-bang DMA for control of
 * a line the ESC was still listening on.
 *
 * So all this does now is flush the receive path and flag the request; the bit
 * itself is raised by update_motors() on the next DShot frame it builds.
 */
void kiss_request_telemetry(uint8_t motor) {
    if (motor >= MOTORS_COUNT) return;

    // Raise the telemetry bit on this motor's next DShot frame. That is all -
    // see kiss_dma_resync() for why this deliberately does NOT touch the DMA.
    kiss_telem_request_mask |= (uint8_t)(1u << motor);
}

/*
 * Abort whatever the channel is doing, discard any partial frame, and re-arm
 * so the next byte received lands at kiss_rx_buffer[0].
 *
 * ONLY call this when the line is known to be idle. This used to run on every
 * telemetry request, 33 times a second, on the theory that it kept frame
 * alignment. It did the opposite. ESCs that transmit autonomously - this one
 * sends ~174 frames/s against 33 requests/s - are mid-frame roughly 15% of the
 * time, so one flush in seven chopped a frame in half. Worse, the damage
 * persisted: the re-arm resumed at whatever byte boundary the stream happened
 * to be at, so every following frame stayed shifted until the next flush 30ms
 * and ~5 frames later. That produced a steady ~18% CRC failure rate that looked
 * exactly like line noise and would have been chased with shorter cables and
 * ferrite beads forever.
 *
 * The USART's IDLE flag is the correct trigger: it means the line has been
 * quiet for a full character time, so no frame can be in progress and there is
 * nothing to cut in half.
 *
 * The suspend wait is bounded. A channel that is already idle need not raise
 * SUSPF at all, and an unbounded spin would hang - here in an ISR, and
 * previously in the main loop, taking the DShot output down with it and
 * leaving the motors at their last commanded throttle. Falling through to the
 * reset is safe either way.
 */
static void kiss_dma_resync(void) {
    GPDMA1_Channel2->CCR |= DMA_CCR_SUSP;
    for (uint32_t i = 0; i < 1000u && !(GPDMA1_Channel2->CSR & DMA_CSR_SUSPF); i++) { }
    GPDMA1_Channel2->CCR |= DMA_CCR_RESET;
    GPDMA1_Channel2->CFCR = DMA_CFCR_TCF | DMA_CFCR_HTF | DMA_CFCR_DTEF
                           | DMA_CFCR_ULEF | DMA_CFCR_USEF | DMA_CFCR_SUSPF | DMA_CFCR_TOF;

    USART3->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF;
    while (USART3->ISR & USART_ISR_RXNE) {
        (void)USART3->RDR;
    }

    // Must re-program the WHOLE channel, not just the destination and count -
    // the DMA_CCR_RESET above wiped the request selector, source address and
    // TCIE too. See kiss_dma_arm().
    kiss_dma_arm();
}

/*
 * USART3 IDLE: the ESC has stopped talking, so realign for the next frame.
 *
 * This handler does the absolute minimum and defers the actual work, because
 * running kiss_dma_resync() here BRICKED THE BOARD. It was given NVIC priority
 * 12, which preempts the motor DMA handlers at 13 and 14 - and those are
 * microsecond-critical: on transmit-complete they have to re-arm their channel
 * before the ESC's bidirectional response arrives ~33us later. The resync is
 * slow (suspend, spin, reset, drain, full re-arm), so one badly-timed
 * preemption made a motor channel miss its capture window, its TC never fired,
 * motors_ready_N was never set, and update_motors() spun forever on a wait that
 * was unbounded at the time. A single unlucky interrupt permanently killed the
 * main loop: no DShot output, no host feedback, and no DFU (that is polled from
 * the same dead loop), so only a BOOT0 tap could recover the board.
 *
 * So: flag here, resync from the main loop via kiss_service_resync(). The
 * inter-frame gap is ~4.8ms and the main loop runs far faster than that, so
 * the work still lands comfortably inside the idle window. The IRQ priority is
 * also now below the motor channels' - belt and braces.
 *
 * A complete 10-byte frame raises TC on its final byte, long before the idle
 * gap elapses, so by the time this runs the packet has already been parsed and
 * the channel re-armed - the resync is then a no-op. It only bites when fewer
 * than 10 bytes arrived (a glitch, a byte lost to noise), where it throws away
 * the runt instead of letting it prepend itself to the next frame and shift
 * every subsequent packet.
 */
void USART3_IRQHandler(void) {
    if (USART3->ISR & USART_ISR_IDLE) {
        USART3->ICR = USART_ICR_IDLECF;
        kiss_idle_resync_count++;
        kiss_resync_pending = true;
    }
}

// Main-loop half of the IDLE resync. Cheap and safe to call every iteration.
void kiss_service_resync(void) {
    if (!kiss_resync_pending) return;
    kiss_resync_pending = false;
    kiss_dma_resync();
}

// Setup GPDMA1_Channel2 for USART3 RX (KISS telemetry input on PB11) -
// replaces DMA1_Stream1/channel4 on the F405.
/*
 * Program GPDMA1 Channel 2 for one 10-byte KISS packet and start it.
 *
 * EVERY register the channel needs is written here, deliberately. This used to
 * be split: setup_kiss_dma() programmed the channel fully, but the re-arm in
 * kiss_request_telemetry() - which runs after a DMA_CCR_RESET - restored only
 * CDAR, CBR1 and EN. A channel reset returns the channel to idle/default, so
 * everything else was left cleared from the first request onwards:
 *
 *   - CTR2 lost the USART3_RX request selector, so the UART no longer
 *     triggered the channel at all;
 *   - CSAR lost the source address (&USART3->RDR);
 *   - CTR1 lost the byte width and destination increment;
 *   - CCR lost TCIE, so GPDMA1_Channel2_IRQHandler could never fire even if a
 *     transfer had completed.
 *
 * The net effect was that KISS telemetry stopped working permanently two
 * seconds after boot (the first request), with no symptom other than all four
 * values reading 0 forever. Keep this function as the single place that arms
 * the channel.
 */
static void kiss_dma_arm(void) {
    GPDMA1_Channel2->CLBAR = 0x0;
    GPDMA1_Channel2->CLLR  = 0x0; // no linked list, single-block transfers

    // Byte-sized, peripheral(USART3->RDR, fixed) -> memory(kiss_rx_buffer, increments):
    GPDMA1_Channel2->CTR1 = (0UL << DMA_CTR1_SDW_LOG2_Pos) | (0UL << DMA_CTR1_DDW_LOG2_Pos)
                           | DMA_CTR1_DINC;
    // Source-paced (RX direction, DREQ=0):
    GPDMA1_Channel2->CTR2 = (GPDMA1_REQUEST_USART3_RX << DMA_CTR2_REQSEL_Pos);

    GPDMA1_Channel2->CSAR = (uint32_t)&(USART3->RDR);
    GPDMA1_Channel2->CDAR = (uint32_t)kiss_rx_buffer;
    GPDMA1_Channel2->CBR1 = 10; // 10 bytes for KISS packet

    GPDMA1_Channel2->CCR |= DMA_CCR_TCIE | DMA_CCR_PRIO_0;
    GPDMA1_Channel2->CCR |= DMA_CCR_EN;
}

/*
 * Sample PB11 for 60 ms and count transitions. Runs from the main loop, not the
 * USB interrupt - 60 ms inside an ISR would stall enumeration. 60 ms comfortably
 * exceeds the 30 ms telemetry request interval, so a transmitting ESC cannot be
 * missed. Purely a read of GPIOB->IDR: nothing is reconfigured, so USART3 and
 * the DMA keep running normally throughout.
 */
/* Samples PB11 and, as a control, PB10 at the same time. PB10 is USART3 TX
 * with TE enabled, so an idle UART holds it HIGH. If the control also reads
 * low, the instrument is broken (GPIOB clock, wrong bit, bad read) rather than
 * the pin being genuinely low - which is exactly the kind of false accusation
 * this probe exists to avoid. */
static void probe_sample(uint32_t us, uint32_t *edges, uint32_t *high,
                         uint32_t *total, uint32_t *ctrl_high)
{
    uint32_t e = 0, h = 0, n = 0, c = 0;
    uint32_t last = (KISS_RX_PORT->IDR >> 11) & 1u;
    uint64_t t0 = get_global_time();

    while (get_global_time() - t0 < (uint64_t)us) {
        uint32_t now = (KISS_RX_PORT->IDR >> 11) & 1u;
        if (now != last) { e++; last = now; }
        h += now;
        c += (GPIOB->IDR >> 10) & 1u;   // PB10 control (always USART3 TX)
        n++;
    }
    *edges = e; *high = h; *total = n; *ctrl_high = c;
}

void kiss_run_line_probe(void) {
    uint32_t e, h, n, c;

    kiss_probe_port = KISS_RX_PORT_ID;

    // Pass 1: the pin exactly as USART3 has it configured.
    probe_sample(60000u, &e, &h, &n, &c);
    kiss_probe_ctrl_high = c;
    kiss_probe_edges = e;
    kiss_probe_high  = h;
    kiss_probe_total = n;

    // Snapshot the actual register state, so the host can verify the pin really
    // is in alternate-function mode with a pull-up rather than trusting that
    // setup_kiss_rx_pin() did what it intended.
    kiss_probe_moder = (KISS_RX_PORT->MODER >> (11 * 2)) & 0x3u;  // 0=in 1=out 2=AF 3=analog
    kiss_probe_pupd  = (KISS_RX_PORT->PUPDR >> (11 * 2)) & 0x3u;  // 0=none 1=up 2=down
    kiss_probe_afr   = (KISS_RX_PORT->AFR[1] >> ((11 - 8) * 4)) & 0xFu;

    // Pass 2: force plain GPIO input with pull-up and sample again. If the line
    // reads high here but low above, the alternate-function configuration is at
    // fault. If it reads low in BOTH, something external is genuinely holding
    // the pin down and no firmware change can help.
    uint32_t save_moder = KISS_RX_PORT->MODER;
    uint32_t save_pupdr = KISS_RX_PORT->PUPDR;

    KISS_RX_PORT->MODER = (save_moder & ~GPIO_MODER_MODE11);       // 0b00 = input
    KISS_RX_PORT->PUPDR = (save_pupdr & ~GPIO_PUPDR_PUPD11) | GPIO_PUPDR_PUPD11_0;
    for (volatile int i = 0; i < 1000; i++) { }                    // let it settle

    // Read MODER back from the register to prove the switch to input actually
    // took effect, rather than assuming the write landed.
    kiss_probe_moder2 = (KISS_RX_PORT->MODER >> (11 * 2)) & 0x3u;

    probe_sample(20000u, &e, &h, &n, &c);
    kiss_probe_gpio_high  = h;
    kiss_probe_gpio_total = n;

    /*
     * Pass 3: briefly drive the pin high as a push-pull output and read it
     * back.
     *
     * Passes 1 and 2 can only say that something holds the line below the
     * input threshold against the ~40k internal pull-up. They cannot say how
     * hard, and that distinction points at completely different faults:
     *
     *   reads HIGH while driven -> a resistive path to ground (kilohms). The
     *     pin itself is alive and the MCU wins against it. Suspect a pull-down
     *     on the line, an LED/divider to ground on the board, or a wire that
     *     lands somewhere that is not a hard ground.
     *   reads LOW while driven  -> a dead short to ground (single-digit ohms),
     *     or another push-pull driver actively holding the line low.
     *
     * Bounded to 2ms. Into a dead short the pin sources ~20mA, inside the
     * H562's 25mA per-I/O limit, and 2ms of driver contention damages nothing
     * at either end.
     */
    uint32_t save_otyper = KISS_RX_PORT->OTYPER;
    KISS_RX_PORT->OTYPER &= ~GPIO_OTYPER_OT11;                     // push-pull
    KISS_RX_PORT->BSRR    = (1UL << 11);                           // preload high
    KISS_RX_PORT->MODER   = (save_moder & ~GPIO_MODER_MODE11) | GPIO_MODER_MODE11_0;

    probe_sample(2000u, &e, &h, &n, &c);
    kiss_probe_drive_high  = h;
    kiss_probe_drive_total = n;

    // Release the pin before restoring, so it is never left driving the line.
    KISS_RX_PORT->MODER  = (save_moder & ~GPIO_MODER_MODE11);
    KISS_RX_PORT->OTYPER = save_otyper;

    KISS_RX_PORT->MODER = save_moder;
    KISS_RX_PORT->PUPDR = save_pupdr;

    kiss_probe_request = false;
}

void setup_kiss_dma(void) {
    RCC->AHB1ENR |= RCC_AHB1ENR_GPDMA1EN;

    GPDMA1_Channel2->CCR = 0x0;
    while (GPDMA1_Channel2->CCR & DMA_CCR_EN);

    // Enable DMA receiver in USART3
    USART3->CR3 |= USART_CR3_DMAR;

    kiss_dma_arm();
}

// DMA IRQ for KISS telemetry reception (processes packet, validates CRC, stores values, prints on debug serial)
void GPDMA1_Channel2_IRQHandler(void) {
    if (GPDMA1_Channel2->CSR & DMA_CSR_TCF) {
        GPDMA1_Channel2->CFCR |= DMA_CFCR_TCF;
        kiss_dma_irq_count++;   // a full 10-byte frame arrived from the ESC

        // Validate CRC (over first 9 bytes)
        uint8_t computed_crc = get_crc8(kiss_rx_buffer, 9);
        if (computed_crc == kiss_rx_buffer[9]) {
            // Snapshot before any interpretation - see kiss_last_good_frame.
            for (uint8_t i = 0; i < 10; i++) {
                kiss_last_good_frame[i] = kiss_rx_buffer[i];
            }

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

            // Temperature, current and consumption do not depend on the voltage
            // reading, so they are NOT gated on volt_valid. They used to be,
            // which meant a single out-of-range voltage (0 V, or anything above
            // the ceiling below) suppressed the entire telemetry packet and the
            // host GUI showed 0 for all four fields indefinitely.
            //
            // Seed the EMA on the first sample instead of easing up from 0:
            // with EMA_ALPHA = 0.2 the first reading would otherwise show 20% of
            // the true value and take ~1 s of packets to converge.
            if (!kiss_seeded) {
                kiss_temp = new_temp;
                kiss_curr = new_curr;
                kiss_seeded = true;
            } else {
                kiss_temp = EMA_ALPHA * new_temp + (1 - EMA_ALPHA) * kiss_temp;
                kiss_curr = EMA_ALPHA * new_curr + (1 - EMA_ALPHA) * kiss_curr;
            }
            kiss_consumption = new_consumption;   // cumulative, unfiltered

            if (volt_valid) {
                if (update_volt) {
                    kiss_volt = (kiss_volt == 0.0f)
                              ? new_volt
                              : EMA_ALPHA * new_volt + (1 - EMA_ALPHA) * kiss_volt;
                }
            }

            kiss_rx_ok_count++;
            new_kiss_data = true;
        } else {
            kiss_crc_fail_count++;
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
