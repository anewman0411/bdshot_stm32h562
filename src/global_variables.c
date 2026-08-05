#include "global_variables.h"

uint32_t motors_rpm[MOTORS_COUNT] = {0};
bool new_kiss_data = false;

// Adam's debug variable. Pinned to .noinit.debug so the linker script gives it
// a permanent address (0x2009FFE0) that "mdw" in the README can hardcode.
volatile uint32_t debug_test_variable __attribute__((section(".noinit.debug")));

// Watchdog timer for serial safety
volatile uint32_t watchdog_last_feed = 0;
volatile bool watchdog_triggered = false;

#if BDSHOT
float motors_error[MOTORS_COUNT] = {0};

// response buffers - sampled just after transmission. There is ~33 [us] break before response (additional sampling) and bitrate is increased by 5/4:
uint32_t dshot_bb_buffer_1_4_r[BDSHOT_RESPONSE_BUFFER_SIZE];
uint32_t dshot_bb_buffer_2_3_r[BDSHOT_RESPONSE_BUFFER_SIZE];
#endif

volatile bool motors_ready_1 = true;
volatile bool motors_ready_2 = true;

uint16_t *motor_1_value_pointer;
uint16_t *motor_2_value_pointer;
uint16_t *motor_3_value_pointer;
uint16_t *motor_4_value_pointer;

uint32_t dshot_bb_buffer_1_4[DSHOT_BB_BUFFER_LENGTH * DSHOT_BB_FRAME_SECTIONS];
uint32_t dshot_bb_buffer_2_3[DSHOT_BB_BUFFER_LENGTH * DSHOT_BB_FRAME_SECTIONS];

// UART DMA buffers
uint8_t rx_buffer[11];
// 47 bytes max: 1 sync + 8 tele + 20 EDT + 16 KISS floats + 2 CRC.
uint8_t tx_buffer[64];

#if USE_MAD_FILTER
// eRPM history for MAD filtering (changed from RPM)
uint32_t erpm_history[MOTORS_COUNT][ERPM_WINDOW_SIZE] = {{0}};
uint8_t erpm_index[MOTORS_COUNT] = {0};
uint8_t erpm_count[MOTORS_COUNT] = {0};
#endif

#if USE_KALMAN_FILTER
// Kalman state for each motor
float kalman_state[MOTORS_COUNT] = {0};
float kalman_P[MOTORS_COUNT] = {0};
#endif

#if USE_EMA_FILTER
// EMA state for each motor
float ema_state[MOTORS_COUNT] = {0};
#endif

// NEW: Additional buffers for eRPM, telemetry (12-bit), and EDT values
uint32_t motors_erpm[MOTORS_COUNT] = {0};
uint16_t motors_tele[MOTORS_COUNT] = {0};
float motors_temp[MOTORS_COUNT] = {0.0f};
float motors_volt[MOTORS_COUNT] = {0.0f};
float motors_curr[MOTORS_COUNT] = {0.0f};
uint8_t motors_debug1[MOTORS_COUNT] = {0};
uint8_t motors_debug2[MOTORS_COUNT] = {0};
uint8_t motors_stress[MOTORS_COUNT] = {0};
uint8_t motors_status[MOTORS_COUNT] = {0};

uint64_t last_kiss_time = 0;
bool voltage_calibrated = false;
float calib_volt_samples[MAX_CALIB_SAMPLES] = {0};
uint8_t calib_sample_count = 0;
uint64_t calib_start_time = 0;
