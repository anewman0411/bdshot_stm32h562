#include "stm32h5xx.h"
#include "serial.h"
#include "setup.h"
#include "global_constants.h"
#include "global_variables.h"
#include <string.h>

// ---------------------------------------------------------------------------
//  NOTE: the USB CDC motor-command packet parser (SYNC_SEARCHING/SYNC_LOCKED
//  state machine, process_packet(), send_feedback()) is not ported in this
//  phase - there is no host transport on this board yet (H562's OTG core
//  needs a fresh STM32H5xx_HAL_Driver-based PCD/LL_USB port, tracked as a
//  follow-up). Only the peripheral-agnostic pieces still needed elsewhere
//  (setup.c's SysTick_Handler, main.c) are kept.
// ---------------------------------------------------------------------------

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
        watchdog_triggered = true;
    }
}
