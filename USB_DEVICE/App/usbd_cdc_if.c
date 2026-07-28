/* CDC (Virtual COM Port) interface: this is bdshot's host link. Every byte
 * the host sends arrives here and is fed to serial.c's transport-agnostic
 * packet parser (the same 0xAA/CRC16 protocol previously carried over
 * USART6). Feedback telemetry goes back out via serial_usb_send().
 *
 * Two host->device triggers reboot the board into the STM32 ROM DFU
 * bootloader (both call systemResetToBootloader() from bootloader.c):
 *
 *   1. Data token: the host writes the ASCII bytes "DFU!" to the virtual COM
 *      port (e.g. printf 'DFU!' > /dev/ttyACM0). Detected in CDC_Receive_FS.
 *
 *   2. 1200-baud touch (Arduino style): the host opens the port at 1200 baud.
 *      Detected in CDC_Control_FS on SET_LINE_CODING.
 */
#include <string.h>
#include "usbd_cdc_if.h"
#include "bootloader.h"
#include "serial.h"
#include "fourway.h"

#define APP_RX_DATA_SIZE  64
#define APP_TX_DATA_SIZE  32

#define DFU_TOUCH_BAUD    1200U

static uint8_t UserRxBufferFS[APP_RX_DATA_SIZE];
static uint8_t UserTxBufferFS[APP_TX_DATA_SIZE];

/* Default line coding: matches the old USART6 baud so opening the port
 * doesn't look surprising; USB CDC ignores the actual bitrate value. */
static USBD_CDC_LineCodingTypeDef LineCoding = { 921600U, 0x00, 0x00, 0x08 };

extern USBD_HandleTypeDef hUsbDeviceFS;

/* "DFU!" token matcher, checked byte-by-byte alongside packet parsing. */
static const char triggerToken[] = "DFU!";
#define TOKEN_LEN (sizeof(triggerToken) - 1U)

static void matchTokenByte(char c)
{
    static uint32_t matched = 0;

    if (c == triggerToken[matched]) {
        if (++matched == TOKEN_LEN) {
            systemResetToBootloader();          /* does not return */
        }
    } else {
        matched = (c == triggerToken[0]) ? 1U : 0U;
    }
}

static int8_t CDC_Init_FS(void);
static int8_t CDC_DeInit_FS(void);
static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_FS(uint8_t *pbuf, uint32_t *Len);

USBD_CDC_ItfTypeDef USBD_Interface_fops_FS = {
    CDC_Init_FS,
    CDC_DeInit_FS,
    CDC_Control_FS,
    CDC_Receive_FS
};

static int8_t CDC_Init_FS(void)
{
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, 0);
    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, UserRxBufferFS);
    return (USBD_OK);
}

static int8_t CDC_DeInit_FS(void)
{
    return (USBD_OK);
}

static int8_t CDC_Control_FS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
    (void)length;
    switch (cmd) {
    case CDC_SET_LINE_CODING:
        LineCoding.bitrate    = (uint32_t)(pbuf[0] | (pbuf[1] << 8) |
                                           (pbuf[2] << 16) | (pbuf[3] << 24));
        LineCoding.format     = pbuf[4];
        LineCoding.paritytype = pbuf[5];
        LineCoding.datatype   = pbuf[6];

        /* Arduino-style 1200-baud touch -> reboot into ROM DFU. */
        if (LineCoding.bitrate == DFU_TOUCH_BAUD) {
            systemResetToBootloader();          /* does not return */
        }
        break;

    case CDC_GET_LINE_CODING:
        pbuf[0] = (uint8_t)(LineCoding.bitrate);
        pbuf[1] = (uint8_t)(LineCoding.bitrate >> 8);
        pbuf[2] = (uint8_t)(LineCoding.bitrate >> 16);
        pbuf[3] = (uint8_t)(LineCoding.bitrate >> 24);
        pbuf[4] = LineCoding.format;
        pbuf[5] = LineCoding.paritytype;
        pbuf[6] = LineCoding.datatype;
        break;

    default:
        break;
    }
    return (USBD_OK);
}

static int8_t CDC_Receive_FS(uint8_t *Buf, uint32_t *Len)
{
    /* While the AM32/BLHeli configurator passthrough is active the byte stream
     * carries raw ESC flash data, which can legitimately contain the "DFU!"
     * bytes - only scan for the reboot token in normal motor mode. */
    if (!fourway_pending()) {
        for (uint32_t i = 0; i < *Len; i++) {
            matchTokenByte((char)Buf[i]);   /* DFU! reboot trigger */
        }
    }

    /* Router: MSP frames and 4-way passthrough are handled here; anything else
     * is forwarded to the normal motor-command packet parser. */
    link_rx(Buf, *Len);

    USBD_CDC_SetRxBuffer(&hUsbDeviceFS, &Buf[0]);
    USBD_CDC_ReceivePacket(&hUsbDeviceFS);
    return (USBD_OK);
}

bool serial_usb_send(const uint8_t *buf, uint16_t len)
{
    if (len > APP_TX_DATA_SIZE) {
        return false;
    }
    memcpy(UserTxBufferFS, buf, len);
    USBD_CDC_SetTxBuffer(&hUsbDeviceFS, UserTxBufferFS, len);
    return USBD_CDC_TransmitPacket(&hUsbDeviceFS) == USBD_OK;
}
