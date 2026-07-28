#ifndef GLOBAL_VARIABLES_H_
#define GLOBAL_VARIABLES_H_

#include "stdint.h"
#include "stdbool.h"
#include "global_constants.h"  // For BDSHOT_RESPONSE_BUFFER_SIZE

extern volatile uint32_t debug_test_variable;

extern uint32_t motors_rpm[];

// NEW: Additional buffers for eRPM, telemetry (12-bit), and EDT values
extern uint32_t motors_erpm[];
extern uint16_t motors_tele[];
extern float motors_temp[];
extern float motors_volt[];
extern float motors_curr[];
extern uint8_t motors_debug1[];
extern uint8_t motors_debug2[];
extern uint8_t motors_stress[];
extern uint8_t motors_status[];
extern uint8_t tx_buffer[32];
extern bool new_kiss_data;
extern float kiss_temp;
extern float kiss_volt;
extern float kiss_curr;
extern float kiss_consumption;

// Adam's debug variable
extern volatile uint32_t debug_test_variable;

// Watchdog timer for serial safety
extern volatile uint32_t watchdog_last_feed;
extern volatile bool watchdog_triggered;

#if BDSHOT
extern float motors_error[];
extern uint32_t dshot_bb_buffer_1_4_r[];
extern uint32_t dshot_bb_buffer_2_3_r[];
#endif

extern volatile bool motors_ready_1;
extern volatile bool motors_ready_2;

extern uint16_t *motor_1_value_pointer;
extern uint16_t *motor_2_value_pointer;
extern uint16_t *motor_3_value_pointer;
extern uint16_t *motor_4_value_pointer;

extern uint32_t dshot_bb_buffer_1_4[];
extern uint32_t dshot_bb_buffer_2_3[];

// UART DMA buffers (increased size for CRC: 1 sync + 8 data + 2 CRC = 11 bytes)

typedef struct __attribute__((packed)) {
    uint8_t sync;   // 0xAA
    uint16_t m1;
    uint16_t m2;
    uint16_t m3;
    uint16_t m4;
    uint16_t crc;   // CRC16 for integrity
} MotorPacket;

// Update buffer size for the new 13-byte packet
extern uint8_t rx_buffer[11];

#if USE_MAD_FILTER
// eRPM history for MAD filtering (changed from RPM)
extern uint32_t erpm_history[MOTORS_COUNT][ERPM_WINDOW_SIZE];
extern uint8_t erpm_index[MOTORS_COUNT];
extern uint8_t erpm_count[MOTORS_COUNT];
#endif

#if USE_KALMAN_FILTER
// Kalman state for each motor
extern float kalman_state[MOTORS_COUNT];
extern float kalman_P[MOTORS_COUNT];
#endif

#if USE_EMA_FILTER
// EMA state for each motor
extern float ema_state[MOTORS_COUNT];
#endif

extern bool new_kiss_data;

extern uint64_t last_kiss_time;
extern bool voltage_calibrated;
extern float calib_volt_samples[];
extern uint8_t calib_sample_count;
extern uint64_t calib_start_time;

#endif /* GLOBAL_VARIABLES_H_ */
