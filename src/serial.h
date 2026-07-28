#ifndef SERIAL_H_
#define SERIAL_H_

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

// CRC16 (CCITT) - also used externally if needed
uint16_t crc16(const uint8_t *data, size_t len);

// Watchdog
void watchdog_feed(void);
void watchdog_check(void);

// NOTE: the USB CDC motor-command packet parser (serial_process_rx_bytes(),
// process_packet(), send_feedback()) is not ported in this phase - there is
// no host transport yet (see CMakeLists.txt). Only crc16()/watchdog_*() are
// kept here, since setup.c's SysTick_Handler and main.c still need them.

#endif /* SERIAL_H_ */
