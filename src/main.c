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
#include "fourway.h"
#include "telemetry.h"   // EDT frame counters drive the enable retry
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

    /*
     * Turn on Extended DShot Telemetry.
     *
     * This is what feeds the per-motor temperature / voltage / current columns
     * in the GUI. They are NOT KISS telemetry - they arrive as extended frames
     * on the DShot signal wire, interleaved with eRPM - and the ESC sends none
     * of them until it receives command 13. That command was never sent, so
     * those columns read 0 forever while eRPM worked perfectly: the decode in
     * telemetry.c was right, it was simply never given anything to decode.
     * Same shape of bug as the KISS telemetry request bit.
     *
     * Sent here, after the disarm loop, so the motors are provably at zero.
     * An ESC without EDT support ignores an unknown command, so this is safe
     * to send unconditionally.
     */
    USART3_SendString("Enabling extended DShot telemetry");
    send_dshot_command_all(DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE, EDT_ENABLE_REPEATS);

    // **NEW: Initialize watchdog**
    watchdog_feed();

    uint64_t kiss_start_time = get_global_time() + 2000000; // 2 seconds
    static uint64_t last_kiss_request = 0;
    static uint64_t last_disconnect_check = 0;
    // Left at 0: get_global_time() starts at boot, so the first retry lands one
    // interval in, comfortably after the startup attempt above has been sent.
    static uint64_t last_edt_enable = 0;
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

        // AM32/BLHeli configurator passthrough. fourway_run() blocks until the
        // configurator exits, bit-banging the ESC bootloader on the same signal
        // wires DShot uses - so DShot must stop for the duration. Motors are
        // parked at 0 first: an ESC being reflashed must not also be armed.
        if (fourway_pending()) {
            motor_1_value = 0;
            motor_2_value = 0;
            motor_3_value = 0;
            motor_4_value = 0;
            update_motors();
            fourway_run();
            watchdog_feed();    // the host was busy configuring, not gone
            continue;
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

        // Diagnostic: sample the PB11 telemetry line when the host asks. Done
        // here rather than in the USB ISR because it takes 60ms.
        if (kiss_probe_request) {
            kiss_run_line_probe();
        }

        // Realign the telemetry DMA if the USART saw an inter-frame gap. Done
        // here, not in the IDLE ISR: at interrupt priority it preempted the
        // motor DMA handlers and hung the board. See kiss_telemetry.c.
        kiss_service_resync();

        // Request KISS telemetry from ESC 1 at ~33Hz. Only motor 0 is asked
        // because only ESC 1's TXD pad is wired to PB11 (see README "Telemetry
        // wire"); asking the others would just time out. The request takes
        // effect on the next update_motors() call, which raises the DShot
        // telemetry bit - a 10-byte reply at 115200 takes ~0.9ms, so it lands
        // well inside this interval.
        uint64_t current_time = get_global_time();
        if (current_time > kiss_start_time && current_time > last_kiss_request + 30000) {
            kiss_request_telemetry(0);
            last_kiss_request = current_time;
        }

        /*
         * Keep retrying the EDT enable until the ESC actually starts sending
         * extended frames.
         *
         * Sending it once at startup is not enough, and on the bench it is
         * almost guaranteed to be wasted: this board is powered over USB while
         * the ESCs run off the battery, so the usual order is USB first,
         * battery second. The startup command then goes out to ESCs that are
         * not powered yet; they boot afterwards in eRPM-only mode, and the
         * per-motor temperature/voltage/current columns read 0 for the rest of
         * the session. KISS telemetry never showed this problem because its
         * request is re-sent at 33Hz and so recovers on its own.
         *
         * Guarded on all four motors being commanded below 48 (disarmed):
         * send_dshot_command_all() forces throttle to the command value, which
         * must never happen while the motors are running. It also blocks for
         * EDT_ENABLE_REPEATS milliseconds, which is only acceptable at rest.
         */
        if (edt_frames_total == 0
            && current_time > last_edt_enable + EDT_RETRY_INTERVAL_US
            && *motor_1_value_pointer < 48 && *motor_2_value_pointer < 48
            && *motor_3_value_pointer < 48 && *motor_4_value_pointer < 48) {
            last_edt_enable = current_time;
            send_dshot_command_all(DSHOT_CMD_EXTENDED_TELEMETRY_ENABLE,
                                   EDT_ENABLE_REPEATS);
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
