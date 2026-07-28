#ifndef __USBD_CDC_IF_H__
#define __USBD_CDC_IF_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include "usbd_cdc.h"

extern USBD_CDC_ItfTypeDef USBD_Interface_fops_FS;

/* Send bdshot's motor-telemetry feedback packet over the CDC IN endpoint.
 * Returns false if the previous frame is still in flight (endpoint busy);
 * the caller should just skip this cycle's feedback rather than block. */
bool serial_usb_send(const uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __USBD_CDC_IF_H__ */
