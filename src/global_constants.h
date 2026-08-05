#ifndef GLOBAL_CONSTANTS_H_
#define GLOBAL_CONSTANTS_H_

#include <stdbool.h>

// ------------------------------------------------------------------
// System clock (used by all timing calculations)
// STM32H562 @ 240MHz (PLL1: HSE 8MHz /M1 *N60 /R2 -> VCO 480MHz -> 240MHz).
// 240MHz, not the 250MHz max, because it divides the DShot600 bit clock
// (600,000 Hz) exactly (240,000,000 / 600,000 = 400) - 250MHz cannot, since
// 250,000,000 = 2^7*5^9 has no factor of 3 while 600,000 = 2^6*3*5^5 does.
// ------------------------------------------------------------------
#define SYSCLK_FREQ 240000000UL

// ------------------------------------------------------------------
// Select the external crystal frequency used on your board
// Uncomment only ONE of the following lines:
// ------------------------------------------------------------------

#define HSE_VALUE    8   // For boards with 8 MHz crystal
//#define HSE_VALUE      12   // For boards with 12 MHz crystal

// ------------------------------------------------------------------
// GPDMA1 hardware request-line numbers (confirmed against ST's
// stm32h5xx_ll_dma.h). Replace F4's fixed DMA stream/channel table -
// used by setup.c, bdshot.c and kiss_telemetry.c.
// ------------------------------------------------------------------
#define GPDMA1_REQUEST_TIM1_CH1   58
#define GPDMA1_REQUEST_TIM8_CH1   65
#define GPDMA1_REQUEST_USART3_RX  25

// ------------------------------------------------------------------

// Serial constants
#define SERIAL_BAUD_RATE 921600 //921600
#define DEBUG_SERIAL_BAUD_RATE 115200 // Debug serial baud rate

/*
 * Which pad the ESC's telemetry wire lands on.
 *
 * USART3_RX is available on PB11 and PC11, both AF7, and everything downstream
 * is identical either way: same USART3, same baud, same GPDMA1 Channel 2 and
 * request selector, same parser. Only the GPIO configuration differs, so this
 * is purely a wiring choice.
 *
 * Default is PC11. PB11 is the other half of the USART3 debug console pair
 * (PB10 TX / PB11 RX), so using PC11 also frees the console to be used at the
 * same time as telemetry - previously the two contended for PB11 and you could
 * only have one.
 *
 * If you select PB11, move the wire back and re-run python/kiss_diag.py; the
 * line probe follows this setting and reports whichever pin is selected.
 */
#define KISS_RX_ON_PB11 0
#define KISS_RX_ON_PC11 1
#define KISS_RX_PIN KISS_RX_ON_PC11

// Watchdog timeout safety
#define WATCHDOG_TIMEOUT_MS 500  // 500ms watchdog timeout

//------------ESC_PROTOCOLS----------
#define BIT_BANGING_V1
#define DSHOT_MODE 600 // Works for Dshot 300 600 | not works for Dshot 150 1200 check Blheli_s firmware

#define BDSHOT 1 // 1 for BDShot (default), 0 for normal DShot
#define ESE_BRAND 1 // 1 for AM32, 0 for BLHeli_S

#define DSHOT_BUFFER_LENGTH 18 // 16 bits of Dshot and 2 for clearing
#define DSHOT_PWM_FRAME_LENGTH 35
#define DSHOT_1_LENGTH 26
#define DSHOT_0_LENGTH 13
// Baseline state of the DShot telemetry request bit. Leave at 0: KISS
// telemetry is requested on demand by kiss_request_telemetry(), which raises
// the bit for a single frame (see kiss_telemetry.c). Setting this to 1 asks
// every ESC for telemetry on every frame instead, which floods the shared
// telemetry wire - only useful for scoping the request bit itself.
#define DSHOT_TELEMETRY_BIT 0

// DShot special commands (values 1..47 of the throttle field).
#define DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE  13
#define DSHOT_CMD_EXTENDED_TELEMETRY_DISABLE 14

/*
 * How many times to repeat the EDT enable command at startup.
 *
 * EDT is what fills the per-motor temperature / voltage / current columns in
 * the GUI - they arrive as extended frames on the DShot signal wire, mixed in
 * with the eRPM frames. The ESC sends NONE of them until it receives command
 * 13; the spec requires at least 6 in succession, and 10 leaves margin for a
 * frame lost during startup. Without this the decode in telemetry.c is
 * correct but starved, and those columns read 0 forever.
 */
#define EDT_ENABLE_REPEATS 10

// How often to re-attempt the EDT enable while no extended frame has ever
// been seen. The ESCs are usually powered after the board on a bench rig,
// so the startup attempt is normally sent into thin air - see main.c.
#define EDT_RETRY_INTERVAL_US 3000000ULL   // 3 s

#if defined(BIT_BANGING_V1)
#define DSHOT_BB_BUFFER_LENGTH 19  // 16 bits of Dshot and 2 for clearing - used when bit-banging dshot used
// At 240MHz/PSC=0, one DShot600 bit (1.667us) is exactly 400 timer ticks
// (240,000,000/600,000 = 400, no remainder - see SYSCLK_FREQ comment above).
// Re-derived from the F405's 140-tick/14-section design (which relied on a
// 168MHz clock instead); 40 sections here is finer resolution than the
// F405's 14 (83.3ns vs 119ns per section step). DSHOT_BB_1/0_LENGTH are
// converted from the F405's *measured* (not spec-nominal) T1H/T0H duty
// cycle percentages - starting points only, verify/retune with a scope
// during bring-up exactly as the F405 build required (see README).
#define DSHOT_BB_FRAME_LENGTH 400  // how many counts of timer gives one bit frame
#define DSHOT_BB_FRAME_SECTIONS 40 // in how many sections is bit frame divided (must be factor of DSHOT_BB_FRAME_LENGTH)
#define DSHOT_BB_1_LENGTH 31       // ~78% duty (rising edge position, in sections)
#define DSHOT_BB_0_LENGTH 12       // ~29% duty (rising edge position, in sections)

#elif defined(BIT_BANGING_V2)
#define DSHOT_BB_BUFFER_LENGTH 18 // 16 bits of Dshot and 2 for clearing - used when bit-banging dshot used
#define DSHOT_BB_FRAME_LENGTH 35
#define DSHOT_BB_1_LENGTH 26
#define DSHOT_BB_0_LENGTH 13
#define DSHOT_BB_FRAME_SECTIONS 3
#endif

#if BDSHOT
#define BDSHOT_RESPONSE_LENGTH 21
#define BDSHOT_RESPONSE_OVERSAMPLING 3               // it has to be a factor of (DSHOT_BB_FRAME_LENGTH * DSHOT_MODE / BDSHOT_RESPONSE_BITRATE)

// Conditional multiplier based on DSHOT_MODE
#if DSHOT_MODE == 300
    #define BDSHOT_RESPONSE_BITRATE_MULTIPLIER 140
#elif DSHOT_MODE == 600
#if ESE_BRAND
    #define BDSHOT_RESPONSE_BITRATE_MULTIPLIER 141
#else
    #define BDSHOT_RESPONSE_BITRATE_MULTIPLIER 150
#endif
#endif

// Calculate bitrate using the selected multiplier: BDSHOT_RESPONSE_BITRATE = DSHOT_MODE * multiplier / 100
#define BDSHOT_RESPONSE_BITRATE (DSHOT_MODE * BDSHOT_RESPONSE_BITRATE_MULTIPLIER / 100)

// NEW: Constant for response buffer size
#define BDSHOT_RESPONSE_EXTRA_SAMPLES (33 * BDSHOT_RESPONSE_BITRATE / 1000)
#define BDSHOT_RESPONSE_BUFFER_SIZE ((BDSHOT_RESPONSE_EXTRA_SAMPLES + BDSHOT_RESPONSE_LENGTH + 1) * BDSHOT_RESPONSE_OVERSAMPLING)
#endif

//-------------------MOTORS--------------------
#define MOTORS_COUNT 4        // how many motors are used
#define MOTOR_1 3             // PA3
#define MOTOR_2 0             // PB0
#define MOTOR_3 1             // PB1
#define MOTOR_4 2             // PA2
#define MOTOR_POLES_NUMBER 14 // how many poles have your motors (usually 14 or 12)

//-------------------FILTERS------------------
#define FREQUENCY_OF_SAMPLING_HZ 900                                 // frequency of sampling data [Hz]
#define MAX_FREQUENCY_FOR_FILTERING 0.48f * FREQUENCY_OF_SAMPLING_HZ // maximal frequency that can be filtered (almost Nyquist frequency) [Hz]

#define BIQUAD_LPF_CUTOFF 50        //	[Hz]
#define BIQUAD_LPF_Q 1.f / sqrtf(2) //	Q factor for Low-pass filters
#define BIQUAD_NOTCH_Q 100          //	Q factor for notch filters (bigger value -> narrower notch)

// RPM filter:
#define USE_RPM_FILTER // if you want use RPM_filter USE_RPM_FILTER

#define RPM_MIN_FREQUENCY_HZ 50 // all frequencies <= than this value will not be filtered by RPM filter
#define RPM_FADE_RANGE_HZ 50    // fade out notch when approaching RPM_MIN_FREQUENCY_HZ (turn it off for RPM_MIN_FREQUENCY_HZ)
#define RPM_Q_FACTOR 500        // Q factor for all notches. It is VERY HIGH therefore notches are really narrow and selective
#define RPM_MAX_HARMONICS 3     // max. number of filtered harmonics

// UART control constants
#define MAX_RPM 40000
#define MAX_DSHOT 2047

// eRPM filtering constants (changed from RPM to eRPM)
#define ERPM_WINDOW_SIZE 9 // Small window size for MAD
#define MAD_K 3 // k=3 for ~99% confidence

// NEW: Filter controls and parameters
#define USE_MAD_FILTER 1         // 1 to enable MAD outlier removal, 0 to disable
#define USE_EMA_FILTER 1         // 1 to enable EMA noise removal, 0 to disable
#define EMA_ALPHA 0.2f           // EMA alpha: higher = less smoothing, less lag (0 < alpha <=1)
#define USE_KALMAN_FILTER 1      // 1 to enable Kalman smoothing, 0 to disable
#define KALMAN_PROCESS_NOISE 10.0f  // Process noise (Q): increased for better tracking during changes (FIXED: was 0.01f, too low for rapid changes)
#define KALMAN_MEASUREMENT_NOISE 50.0f  // Measurement noise (R): scaled for eRPM (approx 7x RPM noise for poles=14)
#define KALMAN_INITIAL_P 10000.0f // Initial error covariance (high = trusts first measurement more)

// NEW: Calibration constants
#define CALIB_WINDOW_US 2000000ULL // 2 seconds
#define MAX_CALIB_SAMPLES 100
#define MIN_CALIB_SAMPLES 10

#endif /*GLOBAL_CONSTANTS_H_*/