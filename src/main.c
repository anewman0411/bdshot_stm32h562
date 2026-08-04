#include "stm32h5xx.h"
#include "bdshot.h"
#include "setup.h"
#include "global_variables.h"
#include "global_constants.h"
//#include "pwm.h"
#include "timer.h"
#include "serial.h"
#include "kiss_telemetry.h"
#include "usb_cdc.h"
#include "bootloader.h"
#include <string.h>

// Bench-only: ramps a fixed test throttle so the DShot/BDShot output and
// telemetry path can be exercised on a scope/motor without a host link (no
// USB CDC transport is ported in this phase - see CMakeLists.txt/README).
//
// *** CURRENTLY DISABLED. ***
// Now that the USB CDC host link works, throttle comes from the host over the
// 0xAA packet protocol (python/ GUI or CLI), so this self-ramp is off - it
// would fight the host for control of the motor values.
//
// Re-enable it ONLY for host-free bench work, and read this first:
// PROPELLERS OFF. When enabled it ramps ALL FOUR motors to ~28% throttle
// (DShot 48 -> 600 on the 48..2047 scale) and loops up and down forever with
// no input from you. It also feeds the watchdog unconditionally, so the
// watchdog will NOT stop the ramp. Not for flight.
//#define BENCH_THROTTLE_TEST

int main()
{
    debug_test_variable = 1; // Reached top of main()
    // motor's values set by your PID's or by hand:
    uint16_t motor_1_value = 0;
    uint16_t motor_2_value = 0;
    uint16_t motor_3_value = 0;
    uint16_t motor_4_value = 0;

    // assign your variable addresses into pointers:
    motor_1_value_pointer = &motor_1_value;
    motor_2_value_pointer = &motor_2_value;
    motor_3_value_pointer = &motor_3_value;
    motor_4_value_pointer = &motor_4_value;

    
    setup();                 // setup everything (includes SysTick)
    debug_test_variable = 2; // Passes setup
    setup_NVIC();            // enable NVIC
    setup_TIM5();            // setup for timing
    preset_bb_buffers();     // preset buffers (do it once)

    // Initialize filters
#if USE_KALMAN_FILTER
    for (uint8_t i = 0; i < MOTORS_COUNT; i++) {
        kalman_state[i] = 0.0f;
        kalman_P[i] = KALMAN_INITIAL_P;
    }
#endif

#if USE_MAD_FILTER
    for (uint8_t i = 0; i < MOTORS_COUNT; i++) {
        erpm_index[i] = 0;
        erpm_count[i] = 0;
    }
#endif

#if USE_EMA_FILTER
    for (uint8_t i = 0; i < MOTORS_COUNT; i++) {
        ema_state[i] = 0.0f;
    }
#endif

    // USB CDC: gives the host a /dev/ttyACM0 to talk to, whose only job right
    // now is carrying the "enter DFU" request so flash_dfu.sh needs no BOOT0
    // press and no ST-Link. Polled from the main loop below.
    usb_cdc_init();

    USART3_SendString("STM32H562 is starting");
    debug_test_variable = 3; // MCU has started

    // Send disarm (0) for ~1s to ensure ESCs are disarmed.
    // NOTE: the wait for the BDShot cycle MUST be bounded - if the ESC never
    // completes a response cycle this loop would hang forever.
    USART3_SendString("Disarming the motors");
    for (uint16_t i = 0; i < 1000; i++) {
        update_motors();
        uint64_t t0 = get_global_time();
        while (!(motors_ready_1 && motors_ready_2)) {
            if (get_global_time() - t0 > 10000) break;   // 10 ms cap per cycle
        }
        // USB is serviced entirely from USB_DRD_FS_IRQHandler, so enumeration
        // proceeds normally even while this ~1s disarm loop is running.
        if (usb_cdc_bootloader_requested()) {
            systemResetToBootloader();      // does not return
        }
        delay_micro(1000);
    }

    USART3_SendString("Motors disarmed - no host link ported yet, staying at 0 throttle");
    motor_1_value = 0;
    motor_2_value = 0;
    motor_3_value = 0;
    motor_4_value = 0;

    // **NEW: Initialize watchdog**
    watchdog_feed();

    uint64_t kiss_start_time = get_global_time() + 2000000; // 2 seconds
    static uint64_t last_kiss_request = 0;
    static uint64_t last_disconnect_check = 0;
#ifdef BENCH_THROTTLE_TEST
    static uint64_t last_bench_step = 0;
    static bool bench_ramping_up = true;
#endif

    while (1)
    {
        uint64_t start = get_global_time();

        // The USB ISR only raises a flag; the reset itself happens here, in
        // thread context, so the control transfer's status stage can complete
        // and the host does not see the device vanish mid-transaction.
        if (usb_cdc_bootloader_requested()) {
            systemResetToBootloader();      // does not return
        }

#ifdef BENCH_THROTTLE_TEST
        // Bench-only fixed ramp for scope/motor bring-up testing - see the
        // #define above. Keeps throttle low and bounded, never full-scale.
        if (start - last_bench_step > 1000) { // every 1 ms
            last_bench_step = start;
            if (bench_ramping_up) {
                if (motor_1_value < 600) motor_1_value += 5; else bench_ramping_up = false;
            } else {
                if (motor_1_value > 48) motor_1_value -= 5; else bench_ramping_up = true;
            }
            motor_2_value = motor_1_value;
            motor_3_value = motor_1_value;
            motor_4_value = motor_1_value;
        }
        watchdog_feed(); // bench mode has no host link to time out on
#endif

        // Check watchdog status (no-op while BENCH_THROTTLE_TEST feeds it above)
        if (watchdog_triggered) {
            // Watchdog timeout - disarm all motors
            motor_1_value = 0;
            motor_2_value = 0;
            motor_3_value = 0;
            motor_4_value = 0;
        }

        // Check if command <48 (special commands), force RPM/eRPM/tele to 0 and reset filters
        for (uint8_t i = 0; i < MOTORS_COUNT; i++) {
            uint16_t cmd;
            if (i == 0) cmd = *motor_1_value_pointer;
            else if (i == 1) cmd = *motor_2_value_pointer;
            else if (i == 2) cmd = *motor_3_value_pointer;
            else cmd = *motor_4_value_pointer;

            if (cmd < 48) {
                motors_erpm[i] = 0;
                motors_rpm[i] = 0;
                motors_tele[i] = 0;

#if USE_MAD_FILTER
                memset(erpm_history[i], 0, sizeof(erpm_history[i]));
                erpm_index[i] = 0;
                erpm_count[i] = 0;
#endif

#if USE_KALMAN_FILTER
                kalman_state[i] = 0.0f;
                kalman_P[i] = KALMAN_INITIAL_P;
#endif

#if USE_EMA_FILTER
                ema_state[i] = 0.0f;
#endif
            }
        }

        // Send BDshot frame and receive ESC response
        update_motors();

        // Wait for BDShot cycle to complete.
        while (!(motors_ready_1 && motors_ready_2)) {
            if (get_global_time() - start > 10000) break;
        }

        // Request KISS telemetry
        uint64_t current_time = get_global_time();
        if (current_time > kiss_start_time && current_time > last_kiss_request + 30000) {
            kiss_request_telemetry(0);
            last_kiss_request = current_time;
        }

        // Check for ESC disconnect
        if (current_time - last_disconnect_check > 100000) {
            last_disconnect_check = current_time;
            if (current_time - last_kiss_time > 5000000ULL) {
                voltage_calibrated = false;
                calib_sample_count = 0;
            }
        }
    }
    return 0;
}
