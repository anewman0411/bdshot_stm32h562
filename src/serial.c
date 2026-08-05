#include "stm32h5xx.h"
#include "serial.h"
#include "setup.h"
#include "global_constants.h"
#include "global_variables.h"
#include "usb_cdc.h"
#include <string.h>

// ---------------------------------------------------------------------------
//  Host link: the 0xAA/CRC16 motor-command protocol spoken by python/.
//
//  Transport-agnostic - fed one chunk at a time by the USB CDC receive
//  interrupt (usb_cdc.c handle_data_out). Ported from the sibling F405 build,
//  whose GUI/CLI in python/ this is wire-compatible with.
//
//    host -> board (11 bytes):  0xAA | m1 m2 m3 m4 (u16 LE) | crc16 over [0..8]
//    board -> host (31 bytes):  0xAA | tele1..4 (u16 LE) | EDT block (20 B)
//                               | crc16 over [0..28]
//    board -> host (47 bytes):  as above + temp,volt,curr,cons (f32 LE)
//                               with crc16 over [0..44], sent when fresh KISS
//                               telemetry is available
//
//  EDT block: 5 bytes per motor, motors 1..4 in order -
//    temp (C) | volt (0.25V/LSB) | current (A) | stress | status
//  These are latched per-field values, NOT the raw frame - see send_feedback().
//
//  The u16s sent back are the RAW DShot telemetry words, not decoded eRPM -
//  python/serial_comm.py parse_telemetry() does the eRPM decode host-side.
// ---------------------------------------------------------------------------

typedef enum {
    SYNC_SEARCHING,    // Looking for 0xAA sync byte
    SYNC_LOCKED        // Found sync, receiving the rest of the packet
} SyncState;

static SyncState sync_state = SYNC_SEARCHING;
static uint8_t   rx_index   = 0;  // bytes of the current 11-byte packet so far

// ---------------------------------------------------------------------------
//  CRC16 – CCITT (x^16 + x^12 + x^5 + 1)
// ---------------------------------------------------------------------------
uint16_t crc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t j = 0; j < 8; j++) {
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
        }
    }
    return crc;
}

// ---------------------------------------------------------------------------
//  Watchdog
// ---------------------------------------------------------------------------
void watchdog_feed(void) {
    watchdog_last_feed = HAL_GetTick();
    watchdog_triggered = false;
}

void watchdog_check(void) {
    uint32_t current_tick = HAL_GetTick();

    if ((current_tick - watchdog_last_feed) > WATCHDOG_TIMEOUT_MS) {
        if (!watchdog_triggered) {
            watchdog_triggered = true;
            // Force re-sync on timeout: whatever the host was mid-way through
            // sending is stale, and resuming mid-packet would misframe.
            sync_state = SYNC_SEARCHING;
            rx_index = 0;
        }
    }
}

// ---------------------------------------------------------------------------
//  Feedback packet: telemetry reply sent on the USB CDC IN endpoint. If the
//  previous frame is still in flight this cycle's feedback is dropped - the
//  host's read timeout already tolerates gaps, and blocking here would stall
//  the USB interrupt.
// ---------------------------------------------------------------------------
static void send_feedback(void) {
    uint8_t *tx_ptr = tx_buffer;
    *tx_ptr++ = 0xAA;

    // memcpy rather than a u16* cast: tx_buffer+1 is odd-aligned, and a
    // misaligned u16 store is undefined behaviour even where Cortex-M33
    // hardware would tolerate it.
    for (uint8_t i = 0; i < 4; i++) {
        uint16_t t = motors_tele[i];
        memcpy(tx_ptr, &t, sizeof(t));
        tx_ptr += sizeof(t);
    }

    /*
     * Extended DShot Telemetry, 5 bytes per motor.
     *
     * These are LATCHED values, and that is the whole point. Previously the
     * only per-motor data sent was motors_tele[] above - a snapshot of the most
     * recent frame - and the host was left to decode whatever that happened to
     * be. But eRPM frames arrive at roughly 1000/s and EDT frames at 1-3/s, so
     * fewer than one feedback packet in a thousand carried an EDT frame at all.
     * The firmware decoded temperature, voltage, current, stress and status
     * perfectly well (telemetry.c) and then never sent them, so those GUI
     * columns sat at 0 forever while RPM and eRPM updated live.
     *
     * Sent every packet, unconditionally: they are a handful of bytes and the
     * host wants the latest value whenever it asks, not whenever a rare frame
     * happens to land.
     *
     * Voltage goes out in its native 0.25V steps as a single byte rather than
     * a float - that is the resolution EDT actually carries, so a float would
     * be four bytes of false precision.
     */
    for (uint8_t i = 0; i < MOTORS_COUNT; i++) {
        *tx_ptr++ = (uint8_t)motors_temp[i];
        *tx_ptr++ = (uint8_t)(motors_volt[i] * 4.0f + 0.5f);   // 0.25V/LSB
        *tx_ptr++ = (uint8_t)motors_curr[i];
        *tx_ptr++ = motors_stress[i];
        *tx_ptr++ = motors_status[i];
    }

    size_t data_len = 9 + (5 * MOTORS_COUNT);

    if (new_kiss_data) {
        const float k[4] = { kiss_temp, kiss_volt, kiss_curr, kiss_consumption };
        memcpy(tx_ptr, k, sizeof(k));
        tx_ptr += sizeof(k);
        data_len += sizeof(k);
        new_kiss_data = false;
    }

    uint16_t crc = crc16(tx_buffer, data_len);
    memcpy(tx_ptr, &crc, sizeof(crc));

    usb_cdc_send(tx_buffer, (uint16_t)(data_len + 2));
}

// ---------------------------------------------------------------------------
//  Full packet received (11 bytes in rx_buffer) - validate and apply it.
// ---------------------------------------------------------------------------
static void process_packet(void) {
    MotorPacket *rx_packet = (MotorPacket *)rx_buffer;

    if (rx_packet->sync != 0xAA) {
        sync_state = SYNC_SEARCHING;
        return;
    }

    if (rx_packet->crc != crc16(rx_buffer, 9)) {
        sync_state = SYNC_SEARCHING;
        return;
    }

    // Valid packet - feed the watchdog and apply the throttles.
    watchdog_feed();

    if (motor_1_value_pointer) *motor_1_value_pointer = rx_packet->m1;
    if (motor_2_value_pointer) *motor_2_value_pointer = rx_packet->m2;
    if (motor_3_value_pointer) *motor_3_value_pointer = rx_packet->m3;
    if (motor_4_value_pointer) *motor_4_value_pointer = rx_packet->m4;

    send_feedback();
    // Stay SYNC_LOCKED: the next packet starts immediately.
}

// ---------------------------------------------------------------------------
//  Byte-at-a-time entry points, called from the USB CDC receive interrupt.
// ---------------------------------------------------------------------------
bool serial_packet_in_progress(void) {
    return sync_state == SYNC_LOCKED;
}

static void serial_process_rx_byte(uint8_t byte) {
    if (sync_state == SYNC_SEARCHING) {
        if (byte == 0xAA) {
            rx_buffer[0] = 0xAA;
            rx_index = 1;
            sync_state = SYNC_LOCKED;
        }
        return;
    }

    rx_buffer[rx_index++] = byte;
    if (rx_index >= 11) {
        process_packet();
        rx_index = 0;
    }
}

void serial_process_rx_bytes(const uint8_t *buf, uint32_t len) {
    for (uint32_t i = 0; i < len; i++) {
        serial_process_rx_byte(buf[i]);
    }
}
