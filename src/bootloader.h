#ifndef BOOTLOADER_H_
#define BOOTLOADER_H_

#include <stdint.h>

/*
 * Buttonless entry into the STM32H562's factory ROM (system memory) DFU
 * bootloader, modelled on Betaflight's mechanism:
 *
 *   1. A magic value is written to a no-init RAM location (bootKey).
 *   2. A software reset is issued, which does NOT clear SRAM.
 *   3. Very early in Reset_Handler (before .data/.bss init) the magic is
 *      checked; if present we load the ROM bootloader's stack pointer and
 *      entry vector from system memory and jump in - exactly as a reset with
 *      BOOT0 high would do.
 *
 * The host then talks to the device over USB DFU (e.g. dfu-util) on PA11/PA12.
 * No BOOT0 / RESET button press is required.
 *
 * Doing the jump at reset - rather than from a running application - is what
 * makes this safe on the H5 without the long "de-init everything" dance ST's
 * application note describes. At Reset_Handler entry the clock tree is already
 * back at the HSI default, no peripheral is enabled, and the NVIC is clear, so
 * there is nothing left to tear down.
 *
 * WHO SETS THE KEY: no compiled code currently calls
 * systemResetToBootloader() - this board has no host link yet (no USB CDC, and
 * USART3 RX is unused), so the firmware cannot be asked over a cable to enter
 * DFU. Today the key is written externally by flash_dfu.sh via OpenOCD/ST-Link.
 * systemResetToBootloader() is kept ready for whichever host link is ported
 * first, at which point the ST-Link dependency disappears.
 */

/* Distinctive 32-bit pattern; the odds of random SRAM matching this on a cold
 * power-up are ~1/2^32, and any false hit self-clears on the next reset. */
#define BOOTLOADER_RAM_MAGIC    0xDEADBEEFUL

/*
 * STM32H562 system memory (factory ROM bootloader) entry address.
 *
 * UNVERIFIED ON SILICON. ST's "How to jump to system bootloader from
 * application code" article gives 0x0BF97000 for the STM32H563/H573, and the
 * H562 shares that bootloader (added to AN2606 only in revision 63). Note this
 * does NOT agree with this device's own CMSIS header, which describes system
 * flash as FLASH_SYSTEM_BASE_NS 0x0BF80000 + FLASH_SYSTEM_SIZE 64K, a window
 * that ends at 0x0BF90000 and so would not contain 0x0BF97000.
 *
 * Rather than gamble on it, checkForBootLoaderRequest() validates the vector
 * table it finds here before jumping and falls through to the application if it
 * looks wrong - so a bad address costs a normal boot, not a brick. Confirm the
 * real value against your part with:
 *
 *   ./flash_dfu.sh --probe
 */
#define SYSTEM_BOOTLOADER_ADDR  0x0BF97000UL

/* Bounds used to sanity-check the ROM vector table before jumping. The stack
 * pointer must land in SRAM and the reset vector inside system flash. */
#define BOOTLOADER_SRAM_START   0x20000000UL
#define BOOTLOADER_SRAM_END     0x200A0000UL   /* 640K, matches linker RAM */
#define BOOTLOADER_SYSFLASH_MIN 0x0BF80000UL
#define BOOTLOADER_SYSFLASH_MAX 0x0BFA0000UL

/* Set by flash_dfu.sh (via OpenOCD) or systemResetToBootloader(). Lives at a
 * fixed address - see the .noinit block in the linker script. */
extern volatile uint32_t bootKey;

/* Set the RAM magic and perform a software reset. Does not return. */
void systemResetToBootloader(void);

/* Called from Reset_Handler before C runtime init. If the RAM magic is set and
 * the ROM vector table validates, jumps to the ROM DFU bootloader; otherwise
 * returns and the app boots. */
void checkForBootLoaderRequest(void);

#endif /* BOOTLOADER_H_ */
