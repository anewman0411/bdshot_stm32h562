#ifndef FOURWAY_H_
#define FOURWAY_H_

#include <stdint.h>
#include <stdbool.h>

/*
 * AM32 / BLHeli configurator passthrough for the bdshot firmware.
 *
 * The AM32 (and BLHeli_S / esc-configurator) configurator talks to a flight
 * controller over a serial/USB link using the MSP protocol, then asks the FC
 * to switch into the "4-way interface" (a.k.a. BLHeli passthrough) so it can
 * speak directly to the ESC's bootloader over the single motor signal wire.
 *
 * This module is a self-contained port of betaflight's:
 *   - io/serial_4way.c            (the 4-way interface state machine)
 *   - io/serial_4way_avrootloader.c (the bit-banged single-wire bootloader)
 * plus a minimal MSP v1 responder so the configurator recognises the board.
 *
 * Wiring: the ESC signal wires are the same DShot outputs already used by the
 * bdshot core (PA3, PB0, PB1, PA2 = ESC index 0..3). A KM55AII / AM32 ESC on
 * motor output 1 is ESC index 0 in the configurator.
 */

// Feed every byte received on the USB CDC port through the passthrough router.
// Returns true if the byte stream was consumed by MSP / 4-way handling; false
// means the caller should keep treating the bytes as the normal motor protocol.
void link_rx(const uint8_t *buf, uint32_t len);

// True once the configurator has requested passthrough. While this is set the
// main loop must stop driving DShot and instead call fourway_run(); the USB
// receive path must also suspend the "DFU!" reboot-token matching (ESC flash
// data can contain those bytes).
bool fourway_pending(void);

// Runs the blocking 4-way interface loop until the configurator exits (or the
// link goes idle). On return, normal DShot operation may resume.
void fourway_run(void);

#endif /* FOURWAY_H_ */
