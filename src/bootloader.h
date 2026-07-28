#ifndef BOOTLOADER_H_
#define BOOTLOADER_H_

#include <stdint.h>

/*
 * Buttonless entry into the STM32F405 factory ROM (system memory) DFU
 * bootloader, modelled on Betaflight's mechanism:
 *
 *   1. A magic value is written to a no-init RAM location.
 *   2. A software reset is issued (NVIC_SystemReset), which does NOT clear SRAM.
 *   3. Very early in Reset_Handler (before .data/.bss init) the magic is
 *      checked; if present we load the ROM bootloader's stack pointer and
 *      entry vector from system memory and jump in - exactly as a reset with
 *      BOOT0 high would do.
 *
 * The host then talks to the device over USB DFU (e.g. dfu-util). No BOOT0 /
 * RESET button press is required.
 */

/* Distinctive 32-bit pattern; the odds of random SRAM matching this on a cold
 * power-up are ~1/2^32, and any false hit self-clears on the next reset. */
#define BOOTLOADER_RAM_MAGIC    0xDEADBEEFUL

/* STM32F405 system memory (factory ROM bootloader) base address. */
#define SYSTEM_BOOTLOADER_ADDR  0x1FFF0000UL

/* Set the RAM magic and perform a software reset. Does not return. */
void systemResetToBootloader(void);

/* Called from Reset_Handler before C runtime init. If the RAM magic is set,
 * jumps to the ROM DFU bootloader; otherwise returns and the app boots. */
void checkForBootLoaderRequest(void);

#endif /* BOOTLOADER_H_ */
