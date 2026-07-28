/* Minimal HAL config for bdshot: only what stm32f4xx_hal_pcd.c/pcd_ex.c/
 * ll_usb.c need. HAL_RCC_MODULE_ENABLED is header-only here (pulls in
 * __HAL_RCC_USB_OTG_FS_CLK_ENABLE() and the HAL_RCC_GetHCLKFreq prototype) -
 * stm32f4xx_hal_rcc.c itself is never compiled; usbd_conf.c supplies its own
 * HAL_RCC_GetHCLKFreq() stub. Every other HAL module is intentionally left
 * disabled: bdshot already owns clocks/GPIO/NVIC/tick via its own bare-metal
 * setup.c and must not link stm32f4xx_hal.c (it would redefine bdshot's
 * existing HAL_GetTick()/SysTick_Handler()). */
#ifndef __STM32F4xx_HAL_CONF_H
#define __STM32F4xx_HAL_CONF_H

#ifdef __cplusplus
extern "C" {
#endif

#define HAL_MODULE_ENABLED
#define HAL_PCD_MODULE_ENABLED
#define HAL_RCC_MODULE_ENABLED

#if !defined (HSE_VALUE)
  #define HSE_VALUE    ((uint32_t)8000000U)
#endif

#if !defined (HSE_STARTUP_TIMEOUT)
  #define HSE_STARTUP_TIMEOUT    ((uint32_t)100U)
#endif

#if !defined (HSI_VALUE)
  #define HSI_VALUE    ((uint32_t)16000000U)
#endif

#if !defined (LSI_VALUE)
  #define LSI_VALUE  ((uint32_t)32000U)
#endif

#if !defined (LSE_VALUE)
  #define LSE_VALUE  ((uint32_t)32768U)
#endif

#if !defined (LSE_STARTUP_TIMEOUT)
  #define LSE_STARTUP_TIMEOUT    ((uint32_t)5000U)
#endif

#if !defined (EXTERNAL_CLOCK_VALUE)
  #define EXTERNAL_CLOCK_VALUE    ((uint32_t)12288000U)
#endif

#define  VDD_VALUE                    ((uint32_t)3300U)
#define  TICK_INT_PRIORITY            ((uint32_t)0U)
#define  USE_RTOS                     0U
#define  PREFETCH_ENABLE              1U
#define  INSTRUCTION_CACHE_ENABLE     1U
#define  DATA_CACHE_ENABLE            1U

#ifdef HAL_RCC_MODULE_ENABLED
  #include "stm32f4xx_hal_rcc.h"
#endif

#ifdef HAL_PCD_MODULE_ENABLED
  #include "stm32f4xx_hal_pcd.h"
#endif

#ifdef  USE_FULL_ASSERT
  #define assert_param(expr) ((expr) ? (void)0U : assert_failed((uint8_t *)__FILE__, __LINE__))
  void assert_failed(uint8_t* file, uint32_t line);
#else
  #define assert_param(expr) ((void)0U)
#endif

#ifdef __cplusplus
}
#endif

#endif /* __STM32F4xx_HAL_CONF_H */
