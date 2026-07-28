#include "bootloader.h"
#include "stm32f4xx.h"

/*
 * Lives in .noinit so the C startup neither copies an initialiser into it nor
 * zeroes it. Its value therefore survives a software reset, which is what lets
 * us pass the "enter DFU" request across NVIC_SystemReset(). See the linker
 * script (.noinit section) and startup file (early checkForBootLoaderRequest
 * call) for the other two halves of this mechanism.
 */
volatile uint32_t bootKey __attribute__((section(".noinit")));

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

    /* Load the ROM bootloader's initial stack pointer and reset vector
     * straight out of system memory, then jump. */
    const uint32_t bootStack = *((volatile uint32_t *)(SYSTEM_BOOTLOADER_ADDR));
    void (*bootEntry)(void) =
        (void (*)(void))(*((volatile uint32_t *)(SYSTEM_BOOTLOADER_ADDR + 4U)));

    __set_MSP(bootStack);
    bootEntry();
    while (1) { }           /* never returns */
}
