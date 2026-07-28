/* USB OTG FS interrupt routing into the HAL PCD driver, and the shared
 * Error_Handler the USB stack calls on unrecoverable init failures.
 * SysTick_Handler is intentionally not touched here - bdshot's own
 * src/setup.c already owns it (1ms tick + watchdog_check()). */
#include "stm32f4xx_hal.h"
#include "usb_device.h"

extern PCD_HandleTypeDef hpcd_USB_OTG_FS;

void OTG_FS_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&hpcd_USB_OTG_FS);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
