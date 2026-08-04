#include "bootloader.h"
#include "stm32h5xx.h"

/*
 * Lives in .noinit so the C startup neither copies an initialiser into it nor
 * zeroes it. Its value therefore survives a software reset, which is what lets
 * us pass the "enter DFU" request across the reset. The .noinit.bootkey
 * subsection pins it to a permanent address (0x2009FFE4) so flash_dfu.sh can
 * write it over SWD without re-reading the ELF. See the linker script (.noinit
 * block) and the startup file (early checkForBootLoaderRequest call) for the
 * other two halves of this mechanism.
 */
volatile uint32_t bootKey __attribute__((section(".noinit.bootkey")));

void systemResetToBootloader(void)
{
    bootKey = BOOTLOADER_RAM_MAGIC;
    __DSB();                /* ensure the write reaches RAM before reset */
    __disable_irq();
    NVIC_SystemReset();
    while (1) { }           /* unreachable */
}

/*
 * IMPORTANT: this runs from Reset_Handler BEFORE .data/.bss are initialised.
 * It must touch nothing that depends on the C runtime - only the .noinit key,
 * function locals (stack is already set) and absolute ROM addresses.
 */
void checkForBootLoaderRequest(void)
{
    if (bootKey != BOOTLOADER_RAM_MAGIC) {
        return;
    }
    bootKey = 0;            /* one-shot: a normal power cycle boots the app */
    __DSB();                /* clear it before jumping - the ROM never returns */

    /* Load the ROM bootloader's initial stack pointer and reset vector
     * straight out of system memory. */
    const uint32_t bootStack = *((volatile uint32_t *)(SYSTEM_BOOTLOADER_ADDR));
    const uint32_t bootReset  = *((volatile uint32_t *)(SYSTEM_BOOTLOADER_ADDR + 4U));

    /* SYSTEM_BOOTLOADER_ADDR is not yet confirmed against silicon for this
     * part (see bootloader.h). Verify what we found actually looks like a
     * Cortex-M vector table before branching into it: the initial SP must
     * point into SRAM, and the reset vector must be a Thumb address inside
     * system flash. If either check fails, fall through and boot the
     * application normally - a wrong address must not hang the board. */
    if (bootStack < BOOTLOADER_SRAM_START || bootStack > BOOTLOADER_SRAM_END) {
        return;
    }
    if (bootReset < BOOTLOADER_SYSFLASH_MIN || bootReset >= BOOTLOADER_SYSFLASH_MAX) {
        return;
    }
    if ((bootReset & 1U) == 0U) {   /* Thumb bit must be set */
        return;
    }

    /* Point the vector table at the ROM's own table before handing over. */
    SCB->VTOR = SYSTEM_BOOTLOADER_ADDR;
    __DSB();
    __ISB();

    void (*bootEntry)(void) = (void (*)(void))bootReset;
    __set_MSP(bootStack);
    bootEntry();
    while (1) { }           /* never returns */
}
