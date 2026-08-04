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

// Feed bytes received over the USB CDC virtual COM port into the
// transport-agnostic 0xAA/CRC16 packet parser (see serial.c). Called from the
// CDC receive interrupt for every incoming chunk.
void serial_process_rx_bytes(const uint8_t *buf, uint32_t len);

// True while the parser is part-way through a packet. usb_cdc.c uses this to
// suspend "DFU!" token matching on payload bytes, which would otherwise reboot
// the board into the bootloader on a throttle value that happened to spell it.
bool serial_packet_in_progress(void);

#endif /* SERIAL_H_ */
