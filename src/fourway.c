/*
 * AM32 / BLHeli configurator passthrough (MSP + 4-way interface).
 *
 * Ported from betaflight (io/serial_4way.c and io/serial_4way_avrootloader.c,
 * author: 4712, GPLv3) and adapted to the bdshot bare-metal environment:
 *   - GPIO is poked directly (no betaflight IO/timer abstraction);
 *   - timing comes from bdshot's TIM5-based get_global_time();
 *   - the host link is the USB CDC virtual COM port instead of a UART.
 *
 * Flow:
 *   1. Configurator opens the CDC port and speaks MSP v1. link_rx() answers
 *      the identification queries and, on MSP_SET_PASSTHROUGH, replies with
 *      the ESC count and raises the passthrough flag.
 *   2. The main loop notices fourway_pending(), stops DShot, and calls
 *      fourway_run(), which bit-bangs the ESC bootloader on the signal wire
 *      on behalf of the configurator until it sends "interface exit".
 */

#include "stm32h5xx.h"
#include "fourway.h"
#include "serial.h"        // serial_process_rx_bytes (normal motor protocol)
#include "setup.h"         // USART3_SendString (debug trace on PB10)
#include "usb_cdc.h"       // bare-metal CDC driver (replaces ST's middleware)
#include "timer.h"         // get_global_time()
#include "kiss_telemetry.h" // diagnostic counters for MSP_KISS_DIAG
#include "telemetry.h"      // BDShot frame counters for MSP_EDT_DIAG
#include <string.h>

// Debug tracing over the USART3 debug port (PB10 TX, 115200 8N1). Connect an
// FTDI/USB-TTL RX to PB10 + GND to watch the passthrough state machine. Set to
// 0 to compile the traces out.
#define FOURWAY_DEBUG 1

// DIAGNOSTIC: when 1, the 4-way interface answers from a fake in-RAM ESC
// instead of bit-banging the real signal wire (this is betaflight's
// USE_VIRTUAL_ESC). Use it to bisect "connects but can't read": if the
// configurator reads the virtual ESC, the MSP/4-way/USB plumbing is correct and
// the fault is the physical link to the ESC. Set back to 0 for the real ESC.
#define FOURWAY_VIRTUAL_ESC 0

#if FOURWAY_DEBUG
static void dbg(const char *s) { USART3_SendString(s); }
static void dbg_hex(const char *label, uint8_t v)
{
    static const char hx[] = "0123456789ABCDEF";
    char b[24];
    int i = 0;
    while (label[i] && i < 16) { b[i] = label[i]; i++; }
    b[i++] = hx[(v >> 4) & 0xF];
    b[i++] = hx[v & 0xF];
    b[i] = 0;
    USART3_SendString(b);
}
#else
static void dbg(const char *s) { (void)s; }
static void dbg_hex(const char *label, uint8_t v) { (void)label; (void)v; }
#endif

/* ST middleware handle removed - this build uses src/usb_cdc.c instead. */

// ===========================================================================
//  Timing helpers (built on bdshot's TIM5 microsecond clock)
// ===========================================================================
uint64_t get_global_time(void);

static inline uint32_t micros_(void) { return (uint32_t)get_global_time(); }
static inline uint32_t millis_(void) { return (uint32_t)(get_global_time() / 1000ULL); }

// TIM5 counts microseconds and rolls over every 10 s (ARR = 10e6 - 1). The
// bit-bang routines briefly disable interrupts, which freezes get_global_time()
// across a TIM5 overflow, so they must not use micros_() for the sub-byte
// timing. Instead they measure elapsed microseconds directly from TIM5->CNT,
// which is immune to interrupts and correctly folds in a single rollover (a
// byte is <1 ms, far shorter than the 10 s period).
#define TIM5_PERIOD_US 10000000u   // ARR + 1

static inline uint32_t tim5_elapsed(uint32_t start)
{
    uint32_t now = TIM5->CNT;
    return (now >= start) ? (now - start) : (now + TIM5_PERIOD_US - start);
}

// ===========================================================================
//  ESC signal-wire GPIO (the four DShot outputs)
// ===========================================================================
typedef struct { GPIO_TypeDef *port; uint8_t pin; } escHw_t;

// ESC index 0..3 -> PA3, PB0, PB1, PA2 (matches MOTOR_1..4 in global_constants.h)
static const escHw_t escHardware[4] = {
    { GPIOA, 3 }, { GPIOB, 0 }, { GPIOB, 1 }, { GPIOA, 2 },
};

uint8_t selected_esc;
#define ESC_COUNT 4

static inline bool isEscHi(uint8_t e)
{
    return (escHardware[e].port->IDR & (1u << escHardware[e].pin)) != 0;
}
static inline void setEscHi(uint8_t e)
{
    escHardware[e].port->BSRR = (1u << escHardware[e].pin);
}
static inline void setEscLo(uint8_t e)
{
    escHardware[e].port->BSRR = (1u << (escHardware[e].pin + 16));
}
static void setEscInput(uint8_t e)
{
    GPIO_TypeDef *p = escHardware[e].port;
    uint8_t n = escHardware[e].pin;
    p->MODER &= ~(3u << (n * 2));                                 // input
    p->PUPDR = (p->PUPDR & ~(3u << (n * 2))) | (1u << (n * 2));   // pull-up
}
static void setEscOutput(uint8_t e)
{
    GPIO_TypeDef *p = escHardware[e].port;
    uint8_t n = escHardware[e].pin;
    p->OTYPER &= ~(1u << n);                                      // push-pull
    p->OSPEEDR |= (3u << (n * 2));                                // high speed
    p->MODER = (p->MODER & ~(3u << (n * 2))) | (1u << (n * 2));   // output
}

#define ESC_IS_HI  isEscHi(selected_esc)
#define ESC_SET_HI setEscHi(selected_esc)
#define ESC_SET_LO setEscLo(selected_esc)
#define ESC_INPUT  setEscInput(selected_esc)
#define ESC_OUTPUT setEscOutput(selected_esc)

// ===========================================================================
//  USB CDC transport
// ===========================================================================
// Host -> device receive ring buffer (filled by link_rx while passthrough is
// active, drained by the blocking readers below).
#define RXQ_SIZE 1024u
static volatile uint8_t  rxq[RXQ_SIZE];
static volatile uint16_t rxq_head, rxq_tail;

static void rxq_push(uint8_t b)
{
    uint16_t n = (uint16_t)((rxq_head + 1) & (RXQ_SIZE - 1));
    if (n != rxq_tail) {
        rxq[rxq_head] = b;
        rxq_head = n;
    }
}
static bool rxq_pop(uint8_t *b)
{
    if (rxq_tail == rxq_head) {
        return false;
    }
    *b = rxq[rxq_tail];
    rxq_tail = (uint16_t)((rxq_tail + 1) & (RXQ_SIZE - 1));
    return true;
}

// Device -> host transmit buffer. A 4-way DeviceRead reply can be up to
// ~263 bytes; the CDC class fragments it into 64-byte USB packets for us.
static uint8_t  txbuf[300];
static uint16_t txlen;

static void wbeg(void) { txlen = 0; }
static void wbyte(uint8_t b) { if (txlen < sizeof(txbuf)) txbuf[txlen++] = b; }

static void cdc_wait_tx_free(void)
{
    uint32_t start = millis_();
    while (usb_cdc_tx_busy()) {
        if (millis_() - start > 50u) break;   // don't wedge if host stopped reading
    }
}

// One packet out, with the same bounded wait as above so a host that has
// stopped reading cannot wedge the passthrough.
static void cdc_send_packet(const uint8_t *p, uint16_t n)
{
    cdc_wait_tx_free();
    if (!usb_cdc_send(p, n)) {
        // Link not configured, or still busy after the timeout above. Dropping
        // is correct here: the configurator retries, and blocking forever would
        // strand the board in passthrough with DShot stopped.
        return;
    }
}

#define USB_FS_MPS 64u   // CDC bulk max packet size (full speed)

// wait_after == false: interrupt context (MSP replies, always <= 1 packet). Fire
// and return - the TX-complete signal is raised by the same USB interrupt we
// would otherwise block, and the host serialises MSP requests so the previous
// transfer is already done.
//
// wait_after == true: main-loop context (4-way replies, which can be hundreds of
// bytes). Send the reply as explicit <=64-byte USB packets, waiting for each to
// drain, and terminate an exact-multiple-of-64 transfer with a zero-length
// packet. Sending a >64-byte reply in one TransmitPacket was silently failing -
// this firmware had never transmitted more than one packet before, so DeviceRead
// (a large reply) never came back while InitFlash (small) did.
static void wsend(bool wait_after)
{
    if (!wait_after) {
        cdc_send_packet(txbuf, txlen);
        return;
    }

    uint16_t off = 0;
    do {
        uint16_t chunk = txlen - off;
        if (chunk > USB_FS_MPS) chunk = USB_FS_MPS;
        cdc_send_packet(&txbuf[off], chunk);
        off += chunk;
    } while (off < txlen);

    cdc_wait_tx_free();   // let the last data packet drain before reusing txbuf

    if (txlen != 0 && (txlen % USB_FS_MPS) == 0) {
        cdc_send_packet(txbuf, 0);   // ZLP terminates the transfer
        cdc_wait_tx_free();
    }
}

// Blocking read of one queued byte. Returns true on timeout (timeoutUs == 0
// waits indefinitely, matching betaflight).
static bool read_byte_to(uint8_t *b, uint32_t timeoutUs)
{
    uint32_t start = micros_();
    while (!rxq_pop(b)) {
        if (timeoutUs && (micros_() - start) > timeoutUs) {
            return true;
        }
    }
    return false;
}

// ===========================================================================
//  Shared 4-way / bootloader types and CRCs
// ===========================================================================
typedef union __attribute__((packed)) { uint8_t bytes[2]; uint16_t word; } uint8_16_u;
typedef union __attribute__((packed)) { uint8_t bytes[4]; uint16_t words[2]; uint32_t dword; } uint8_32_u;

typedef struct {
    uint8_t D_NUM_BYTES;
    uint8_t D_FLASH_ADDR_H;
    uint8_t D_FLASH_ADDR_L;
    uint8_t *D_PTR_I;
} ioMem_t;

// XMODEM CRC-16 used by the 4-way interface framing.
static uint16_t crc_xmodem(uint16_t crc, uint8_t data)
{
    crc ^= (uint16_t)data << 8;
    for (int i = 0; i < 8; i++) {
        crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

#if FOURWAY_VIRTUAL_ESC
// Fake in-RAM ESC flash (address low bits only) used to validate the plumbing.
#define VFLASH_SIZE 1024u
static uint8_t vflash[VFLASH_SIZE];
static bool    vflash_ready = false;
static void vflash_setup(void)
{
    if (vflash_ready) return;
    for (uint16_t i = 0; i < VFLASH_SIZE; i++) {
        vflash[i] = (uint8_t)i;   // recognizable ramp so a read is obviously "real"
    }
    vflash_ready = true;
}
static uint8_t vflash_read(uint8_t *dst, uint16_t addr, uint16_t n)
{
    if (n == 0) n = 256;
    for (uint16_t i = 0; i < n; i++) dst[i] = vflash[(addr + i) & (VFLASH_SIZE - 1)];
    return 1;
}
static uint8_t vflash_write(const uint8_t *src, uint16_t addr, uint16_t n)
{
    if (n == 0) n = 256;
    for (uint16_t i = 0; i < n; i++) vflash[(addr + i) & (VFLASH_SIZE - 1)] = src[i];
    return 1;
}
#endif

// ===========================================================================
//  Bit-banged single-wire bootloader (AVRootloader / BLHeli / AM32)
// ===========================================================================
#define RestartBootloader     0

#define CMD_PROG_FLASH        0x01
#define CMD_ERASE_FLASH       0x02
#define CMD_READ_FLASH_SIL    0x03
#define CMD_VERIFY_FLASH_ARM  0x04
#define CMD_READ_EEPROM       0x04
#define CMD_PROG_EEPROM       0x05
#define CMD_READ_FLASH_ATM    0x07
#define CMD_KEEP_ALIVE        0xFD
#define CMD_SET_ADDRESS       0xFF
#define CMD_SET_BUFFER        0xFE

#define brSUCCESS       0x30
#define brERRORCOMMAND  0xC1
#define brERRORCRC      0xC2
#define brNONE          0xFF

#define START_BIT_TIMEOUT_MS 2

#define BIT_TIME          52                              // 52 us -> ~19200 baud
#define BIT_TIME_HALVE    (BIT_TIME >> 1)                 // 26 us
#define BIT_TIME_3_4      (BIT_TIME_HALVE + (BIT_TIME_HALVE >> 1)) // 39 us
#define START_BIT_TIME    (BIT_TIME_3_4)

// Interface modes (only the bootloader ones matter here)
#define imSIL_BLB 1
#define imATM_BLB 2
#define imARM_BLB 4

static uint8_32_u DeviceInfo;
#define DeviceInfoSize 4

static bool isMcuConnected(void) { return (DeviceInfo.bytes[0] > 0); }

static uint8_t suart_getc_(uint8_t *bt)
{
    // Wait for the start bit. Time the timeout off TIM5 directly so it works
    // even when the caller (BL_ReadBuf) already has interrupts disabled.
    uint32_t tstart = TIM5->CNT;
    while (ESC_IS_HI) {
        if (tim5_elapsed(tstart) > (uint32_t)START_BIT_TIMEOUT_MS * 1000u) {
            return 0;
        }
    }
    // Start bit detected. Freeze interrupts so nothing jitters the ~52 us bit
    // sampling, and time everything relative to this instant via TIM5->CNT.
    // Save/restore PRIMASK so that when BL_ReadBuf holds interrupts off across a
    // whole multi-byte read, this doesn't re-enable them between bytes.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t start = TIM5->CNT;
    uint32_t btime = START_BIT_TIME;
    uint16_t bitmask = 0;
    uint8_t bit = 0;
    while (tim5_elapsed(start) < btime);
    while (1) {
        if (ESC_IS_HI) {
            bitmask |= (1 << bit);
        }
        btime += BIT_TIME;
        bit++;
        if (bit == 10) break;
        while (tim5_elapsed(start) < btime);
    }
    __set_PRIMASK(primask);
    if ((bitmask & 1) || (!(bitmask & (1 << 9)))) {   // check start/stop bits
        return 0;
    }
    *bt = bitmask >> 1;
    return 1;
}

static void suart_putc_(const uint8_t *tx_b)
{
    uint16_t bitmask = (*tx_b << 2) | 1 | (1 << 10);   // start(0)/8 data/stop(1)
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint32_t start = TIM5->CNT;
    uint32_t btime = 0;
    while (1) {
        if (bitmask & 1) {
            ESC_SET_HI;
        } else {
            ESC_SET_LO;
        }
        btime += BIT_TIME;
        bitmask >>= 1;
        if (bitmask == 0) break;
        while (tim5_elapsed(start) < btime);
    }
    __set_PRIMASK(primask);
}

// ESC-side CRC (reflected poly 0xA001).
static uint8_16_u CRC_16, LastCRC_16;
static void ByteCrc(const uint8_t *bt)
{
    uint8_t xb = *bt;
    for (uint8_t i = 0; i < 8; i++) {
        if (((xb & 0x01) ^ (CRC_16.word & 0x0001)) != 0) {
            CRC_16.word = (CRC_16.word >> 1) ^ 0xA001;
        } else {
            CRC_16.word = CRC_16.word >> 1;
        }
        xb >>= 1;
    }
}

static uint8_t BL_ReadBuf(uint8_t *pstring, uint8_t len)
{
    CRC_16.word = 0;
    LastCRC_16.word = 0;
    uint8_t LastACK = brNONE;
    // Hold interrupts off for the ENTIRE streamed read. The ESC sends the bytes
    // back-to-back at ~19200 baud; a SysTick/USB interrupt firing in an
    // inter-byte gap would make us miss the next start bit and corrupt the read
    // (which then fails the CRC). A 256-byte read is ~133 ms with IRQs off - the
    // host is just waiting for this reply, so that is acceptable.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    do {
        if (!suart_getc_(pstring)) goto timeout;
        ByteCrc(pstring);
        pstring++;
        len--;
    } while (len > 0);

    if (isMcuConnected()) {
        if (!suart_getc_(&LastCRC_16.bytes[0])) goto timeout;
        if (!suart_getc_(&LastCRC_16.bytes[1])) goto timeout;
        if (!suart_getc_(&LastACK)) goto timeout;
        if (CRC_16.word != LastCRC_16.word) {
            LastACK = brERRORCRC;
        }
    } else {
        if (!suart_getc_(&LastACK)) goto timeout;
    }
timeout:
    __set_PRIMASK(primask);
    return (LastACK == brSUCCESS);
}

static void BL_SendBuf(uint8_t *pstring, uint8_t len)
{
    // Same rationale as BL_ReadBuf: keep the streamed write free of inter-byte
    // interrupt jitter so the ESC sees clean back-to-back bytes.
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ESC_OUTPUT;
    CRC_16.word = 0;
    do {
        suart_putc_(pstring);
        ByteCrc(pstring);
        pstring++;
        len--;
    } while (len > 0);

    if (isMcuConnected()) {
        suart_putc_(&CRC_16.bytes[0]);
        suart_putc_(&CRC_16.bytes[1]);
    }
    ESC_INPUT;
    __set_PRIMASK(primask);
}

static uint8_t BL_ConnectEx(uint8_32_u *pDeviceInfo)
{
    #define BootMsgLen 4
    #define DevSignHi (BootMsgLen)
    #define DevSignLo (BootMsgLen + 1)

    uint8_t BootInfo[9];
    uint8_t BootMsg[BootMsgLen - 1] = "471";
    uint8_t BootInit[] = { 0,0,0,0,0,0,0,0, 0x0D, 'B','L','H','e','l','i', 0xF4,0x7D };
    BL_SendBuf(BootInit, 17);

    if (!BL_ReadBuf(BootInfo, BootMsgLen + 4)) {
        return 0;
    }
    for (uint8_t i = 0; i < (BootMsgLen - 1); i++) {
        if (BootInfo[i] != BootMsg[i]) {
            return 0;
        }
    }
    pDeviceInfo->bytes[2] = BootInfo[BootMsgLen - 1];
    pDeviceInfo->bytes[1] = BootInfo[DevSignHi];
    pDeviceInfo->bytes[0] = BootInfo[DevSignLo];
    return 1;
}

static uint8_t BL_GetACK(uint32_t Timeout)
{
    uint8_t LastACK = brNONE;
    while (!(suart_getc_(&LastACK)) && (Timeout)) {
        Timeout--;
    }
    return LastACK;
}

static uint8_t BL_SendCMDKeepAlive(void)
{
#if FOURWAY_VIRTUAL_ESC
    return 1;
#else
    uint8_t sCMD[] = { CMD_KEEP_ALIVE, 0 };
    BL_SendBuf(sCMD, 2);
    if (BL_GetACK(1) != brERRORCOMMAND) {
        return 0;
    }
    return 1;
#endif
}

static void BL_SendCMDRunRestartBootloader(uint8_32_u *pDeviceInfo)
{
    uint8_t sCMD[] = { RestartBootloader, 0 };
    pDeviceInfo->bytes[0] = 1;
    BL_SendBuf(sCMD, 2);
}

static uint8_t BL_SendCMDSetAddress(ioMem_t *pMem)
{
    if ((pMem->D_FLASH_ADDR_H == 0xFF) && (pMem->D_FLASH_ADDR_L == 0xFF)) return 1;
    uint8_t sCMD[] = { CMD_SET_ADDRESS, 0, pMem->D_FLASH_ADDR_H, pMem->D_FLASH_ADDR_L };
    BL_SendBuf(sCMD, 4);
    return (BL_GetACK(2) == brSUCCESS);
}

static uint8_t BL_SendCMDSetBuffer(ioMem_t *pMem)
{
    uint8_t sCMD[] = { CMD_SET_BUFFER, 0, 0, pMem->D_NUM_BYTES };
    if (pMem->D_NUM_BYTES == 0) {
        sCMD[2] = 1;   // high byte -> 256
    }
    BL_SendBuf(sCMD, 4);
    if (BL_GetACK(2) != brNONE) return 0;
    BL_SendBuf(pMem->D_PTR_I, pMem->D_NUM_BYTES);
    return (BL_GetACK(40) == brSUCCESS);
}

static uint8_t BL_ReadA(uint8_t cmd, ioMem_t *pMem)
{
    if (BL_SendCMDSetAddress(pMem)) {
        uint8_t sCMD[] = { cmd, pMem->D_NUM_BYTES };
        BL_SendBuf(sCMD, 2);
        return BL_ReadBuf(pMem->D_PTR_I, pMem->D_NUM_BYTES);
    }
    return 0;
}

static uint8_t BL_WriteA(uint8_t cmd, ioMem_t *pMem, uint32_t timeout)
{
    if (BL_SendCMDSetAddress(pMem)) {
        if (!BL_SendCMDSetBuffer(pMem)) return 0;
        uint8_t sCMD[] = { cmd, 0x01 };
        BL_SendBuf(sCMD, 2);
        return (BL_GetACK(timeout) == brSUCCESS);
    }
    return 0;
}

#if FOURWAY_VIRTUAL_ESC
static uint16_t vaddr(ioMem_t *pMem) { return (pMem->D_FLASH_ADDR_H << 8) | pMem->D_FLASH_ADDR_L; }

static uint8_t BL_ReadFlash(uint8_t interface_mode, ioMem_t *pMem)
{
    (void)interface_mode;
    return vflash_read(pMem->D_PTR_I, vaddr(pMem), pMem->D_NUM_BYTES);
}
static uint8_t BL_ReadEEprom(ioMem_t *pMem) { return vflash_read(pMem->D_PTR_I, vaddr(pMem), pMem->D_NUM_BYTES); }
static uint8_t BL_PageErase(ioMem_t *pMem)  { (void)pMem; return 1; }
static uint8_t BL_WriteEEprom(ioMem_t *pMem) { return vflash_write(pMem->D_PTR_I, vaddr(pMem), pMem->D_NUM_BYTES); }
static uint8_t BL_WriteFlash(ioMem_t *pMem)  { return vflash_write(pMem->D_PTR_I, vaddr(pMem), pMem->D_NUM_BYTES); }
static uint8_t BL_VerifyFlash(ioMem_t *pMem) { (void)pMem; return brSUCCESS; }
#else
static uint8_t BL_ReadFlash(uint8_t interface_mode, ioMem_t *pMem)
{
    if (interface_mode == imATM_BLB) {
        return BL_ReadA(CMD_READ_FLASH_ATM, pMem);
    }
    return BL_ReadA(CMD_READ_FLASH_SIL, pMem);
}

static uint8_t BL_ReadEEprom(ioMem_t *pMem)  { return BL_ReadA(CMD_READ_EEPROM, pMem); }

static uint8_t BL_PageErase(ioMem_t *pMem)
{
    if (BL_SendCMDSetAddress(pMem)) {
        uint8_t sCMD[] = { CMD_ERASE_FLASH, 0x01 };
        BL_SendBuf(sCMD, 2);
        return (BL_GetACK((3000 / START_BIT_TIMEOUT_MS)) == brSUCCESS);
    }
    return 0;
}

static uint8_t BL_WriteEEprom(ioMem_t *pMem) { return BL_WriteA(CMD_PROG_EEPROM, pMem, (3000 / START_BIT_TIMEOUT_MS)); }
static uint8_t BL_WriteFlash(ioMem_t *pMem)  { return BL_WriteA(CMD_PROG_FLASH, pMem, (500 / START_BIT_TIMEOUT_MS)); }

static uint8_t BL_VerifyFlash(ioMem_t *pMem)
{
    if (BL_SendCMDSetAddress(pMem)) {
        if (!BL_SendCMDSetBuffer(pMem)) return 0;
        uint8_t sCMD[] = { CMD_VERIFY_FLASH_ARM, 0x01 };
        BL_SendBuf(sCMD, 2);
        return BL_GetACK(40 / START_BIT_TIMEOUT_MS);
    }
    return 0;
}
#endif

// ===========================================================================
//  4-way interface state machine (host <-> interface protocol)
// ===========================================================================
#define SERIAL_4WAY_INTERFACE_NAME_STR "m4wFCIntf"
#define SERIAL_4WAY_PROTOCOL_VER 108
#define SERIAL_4WAY_VERSION      20006u
#define SERIAL_4WAY_VERSION_HI   (uint8_t)(SERIAL_4WAY_VERSION / 100)
#define SERIAL_4WAY_VERSION_LO   (uint8_t)(SERIAL_4WAY_VERSION % 100)

#define CMD_TIMEOUT_US 50000
#define ARG_TIMEOUT_US 25000
#define DAT_TIMEOUT_US 10000
#define CRC_TIMEOUT_US 10000

#define cmd_Local_Escape        0x2F
#define cmd_Remote_Escape       0x2E
#define cmd_InterfaceTestAlive  0x30
#define cmd_ProtocolGetVersion  0x31
#define cmd_InterfaceGetName    0x32
#define cmd_InterfaceGetVersion 0x33
#define cmd_InterfaceExit       0x34
#define cmd_DeviceReset         0x35
#define cmd_DeviceInitFlash     0x37
#define cmd_DevicePageErase     0x39
#define cmd_DeviceRead          0x3A
#define cmd_DeviceWrite         0x3B
#define cmd_DeviceReadEEprom    0x3D
#define cmd_DeviceWriteEEprom   0x3E
#define cmd_InterfaceSetMode    0x3F
#define cmd_DeviceVerify        0x40

#define ACK_OK                0x00
#define ACK_I_INVALID_CMD     0x02
#define ACK_I_INVALID_CRC     0x03
#define ACK_I_VERIFY_ERROR    0x04
#define ACK_I_INVALID_CHANNEL 0x08
#define ACK_I_INVALID_PARAM   0x09
#define ACK_D_GENERAL_ERROR   0x0F

#define SET_DISCONNECTED DeviceInfo.words[0] = 0
#define INTF_MODE_IDX 3

#define ATMEL_DEVICE_MATCH ((pDeviceInfo->words[0] == 0x9307) || (pDeviceInfo->words[0] == 0x930A) || \
        (pDeviceInfo->words[0] == 0x930F) || (pDeviceInfo->words[0] == 0x940B))
#define SILABS_DEVICE_MATCH ((pDeviceInfo->words[0] > 0xE800) && (pDeviceInfo->words[0] < 0xF900))
#define ARM_DEVICE_MATCH ((pDeviceInfo->bytes[1] > 0x00) && (pDeviceInfo->bytes[1] < 0x90) && (pDeviceInfo->bytes[0] == 0x06))

static uint8_t CurrentInterfaceMode;

static uint8_t Connect(uint8_32_u *pDeviceInfo)
{
#if FOURWAY_VIRTUAL_ESC
    vflash_setup();
    pDeviceInfo->bytes[0] = 0x06;   // signature lo (ARM_DEVICE_MATCH needs == 0x06)
    pDeviceInfo->bytes[1] = 0x35;   // signature hi (MCU id, 0x00 < hi < 0x90)
    pDeviceInfo->bytes[2] = 0x06;   // boot version
    CurrentInterfaceMode = imARM_BLB;
    return 1;
#else
    for (uint8_t I = 0; I < 3; ++I) {
        if (BL_ConnectEx(pDeviceInfo)) {
            if (SILABS_DEVICE_MATCH) {
                CurrentInterfaceMode = imSIL_BLB;
                return 1;
            } else if (ATMEL_DEVICE_MATCH) {
                CurrentInterfaceMode = imATM_BLB;
                return 1;
            } else if (ARM_DEVICE_MATCH) {
                CurrentInterfaceMode = imARM_BLB;
                return 1;
            }
        }
    }
    return 0;
#endif
}

static uint16_t CRC_in;
static uint16_t CRCout;

static bool read_byte_crc(uint8_t *d, uint32_t to)
{
    bool timedOut = read_byte_to(d, to);
    if (!timedOut) {
        CRC_in = crc_xmodem(CRC_in, *d);
    }
    return timedOut;
}
static void wbyte_crc(uint8_t b)
{
    wbyte(b);
    CRCout = crc_xmodem(CRCout, b);
}

// Configure the four ESC signal lines as inputs (pulled high) ready for the
// half-duplex bootloader link. Returns the number of ESCs presented.
static uint8_t esc4wayInit(void)
{
    for (uint8_t i = 0; i < ESC_COUNT; i++) {
        setEscInput(i);
        setEscHi(i);
    }
    return ESC_COUNT;
}

static void esc4wayRelease(void)
{
    // Hand the pins back as inputs; the main loop's update_motors() will
    // reconfigure them as DShot outputs on its next cycle.
    for (uint8_t i = 0; i < ESC_COUNT; i++) {
        setEscInput(i);
    }
}

static void esc4wayProcess(void)
{
    uint8_t ParamBuf[256];
    uint8_t ESC;
    uint8_t I_PARAM_LEN = 0;
    uint8_t CMD = 0;
    uint8_t ACK_OUT;
    uint8_16_u CRC_check;
    uint8_16_u Dummy;
    uint8_t O_PARAM_LEN;
    uint8_t *O_PARAM;
    uint8_t *InBuff;
    ioMem_t ioMem = { 0, 0, 0, 0 };

    bool isExitScheduled = false;

    while (1) {
        bool timedOut = false;

        // Wait for the start-of-sequence escape from the host. Betaflight waits
        // forever here; we use a long idle bound so the board falls back to
        // DShot if the configurator disconnects. The bound MUST be well above
        // the configurator's post-passthrough settle delay (it waits several
        // seconds after MSP_SET_PASSTHROUGH, letting the ESC enter its
        // bootloader, before sending the first cmd_DeviceInitFlash) - a too
        // short bound tears the session down before the first real command.
        do {
            CRC_in = 0;
            if (read_byte_crc(&ESC, 30000000u)) {   // 30 s idle -> give up
                esc4wayRelease();
                return;
            }
        } while (ESC != cmd_Local_Escape);

        Dummy.word = 0;
        O_PARAM = &Dummy.bytes[0];
        O_PARAM_LEN = 1;

        timedOut = read_byte_crc(&CMD, CMD_TIMEOUT_US) ||
                   read_byte_crc(&ioMem.D_FLASH_ADDR_H, ARG_TIMEOUT_US) ||
                   read_byte_crc(&ioMem.D_FLASH_ADDR_L, ARG_TIMEOUT_US) ||
                   read_byte_crc(&I_PARAM_LEN, ARG_TIMEOUT_US);

        if (!timedOut) {
            uint8_t i = I_PARAM_LEN;
            InBuff = ParamBuf;
            do {
                timedOut = read_byte_crc(InBuff++, DAT_TIMEOUT_US);
            } while ((--i > 0) && !timedOut);

            for (int8_t j = 1; (j >= 0) && !timedOut; j--) {
                timedOut = read_byte_to(&CRC_check.bytes[j], CRC_TIMEOUT_US);
            }
        }

        ACK_OUT = ((CRC_check.word == CRC_in) && !timedOut) ? ACK_OK : ACK_I_INVALID_CRC;

        if (timedOut) {
            dbg("4W: frame timeout");
        } else if (ACK_OUT != ACK_OK) {
            dbg("4W: bad in-crc");
        } else {
            dbg_hex("4W: cmd=", CMD);
        }

        if (ACK_OUT == ACK_OK) {
            ioMem.D_PTR_I = ParamBuf;

            switch (CMD) {
            case cmd_InterfaceTestAlive:
                if (isMcuConnected()) {
                    switch (CurrentInterfaceMode) {
                    case imATM_BLB:
                    case imSIL_BLB:
                    case imARM_BLB:
                        if (!BL_SendCMDKeepAlive()) ACK_OUT = ACK_D_GENERAL_ERROR;
                        break;
                    default:
                        ACK_OUT = ACK_D_GENERAL_ERROR;
                    }
                    if (ACK_OUT != ACK_OK) SET_DISCONNECTED;
                }
                break;

            case cmd_ProtocolGetVersion:
                Dummy.bytes[0] = SERIAL_4WAY_PROTOCOL_VER;
                break;

            case cmd_InterfaceGetName:
                O_PARAM_LEN = strlen(SERIAL_4WAY_INTERFACE_NAME_STR);
                O_PARAM = (uint8_t *)SERIAL_4WAY_INTERFACE_NAME_STR;
                break;

            case cmd_InterfaceGetVersion:
                O_PARAM_LEN = 2;
                Dummy.bytes[0] = SERIAL_4WAY_VERSION_HI;
                Dummy.bytes[1] = SERIAL_4WAY_VERSION_LO;
                break;

            case cmd_InterfaceExit:
                isExitScheduled = true;
                break;

            case cmd_InterfaceSetMode:
                if (((ParamBuf[0] <= imATM_BLB) || (ParamBuf[0] == imARM_BLB)) && (ParamBuf[0] >= imSIL_BLB)) {
                    CurrentInterfaceMode = ParamBuf[0];
                } else {
                    ACK_OUT = ACK_I_INVALID_PARAM;
                }
                break;

            case cmd_DeviceReset: {
                bool rebootEsc = false;
                if (ParamBuf[0] < ESC_COUNT) {
                    selected_esc = ParamBuf[0];
                    if (ioMem.D_FLASH_ADDR_L == 1) {
                        rebootEsc = true;
                    }
                } else {
                    ACK_OUT = ACK_I_INVALID_CHANNEL;
                    break;
                }
                switch (CurrentInterfaceMode) {
                case imSIL_BLB:
                case imATM_BLB:
                case imARM_BLB:
                    BL_SendCMDRunRestartBootloader(&DeviceInfo);
                    if (rebootEsc) {
                        ESC_OUTPUT;
                        setEscLo(selected_esc);
                        uint32_t m = millis_();
                        while (millis_() - m < 300);
                        setEscHi(selected_esc);
                        ESC_INPUT;
                    }
                    break;
                }
                SET_DISCONNECTED;
                break;
            }

            case cmd_DeviceInitFlash:
                SET_DISCONNECTED;
                if (ParamBuf[0] < ESC_COUNT) {
                    selected_esc = ParamBuf[0];
                } else {
                    ACK_OUT = ACK_I_INVALID_CHANNEL;
                    break;
                }
                O_PARAM_LEN = DeviceInfoSize;
                O_PARAM = (uint8_t *)&DeviceInfo;
                if (Connect(&DeviceInfo)) {
                    DeviceInfo.bytes[INTF_MODE_IDX] = CurrentInterfaceMode;
                    dbg_hex("4W: connected mode=", CurrentInterfaceMode);
                } else {
                    SET_DISCONNECTED;
                    ACK_OUT = ACK_D_GENERAL_ERROR;
                    dbg("4W: connect FAILED");
                }
                break;

            case cmd_DevicePageErase:
                switch (CurrentInterfaceMode) {
                case imSIL_BLB:
                case imARM_BLB:
                    Dummy.bytes[0] = ParamBuf[0];
                    if (CurrentInterfaceMode == imARM_BLB) {
                        ioMem.D_FLASH_ADDR_H = (Dummy.bytes[0] << 2);   // page * 1024
                    } else {
                        ioMem.D_FLASH_ADDR_H = (Dummy.bytes[0] << 1);   // page * 512
                    }
                    ioMem.D_FLASH_ADDR_L = 0;
                    if (!BL_PageErase(&ioMem)) ACK_OUT = ACK_D_GENERAL_ERROR;
                    break;
                default:
                    ACK_OUT = ACK_I_INVALID_CMD;
                }
                break;

            case cmd_DeviceRead:
                ioMem.D_NUM_BYTES = ParamBuf[0];
                switch (CurrentInterfaceMode) {
                case imSIL_BLB:
                case imATM_BLB:
                case imARM_BLB:
                    if (!BL_ReadFlash(CurrentInterfaceMode, &ioMem)) ACK_OUT = ACK_D_GENERAL_ERROR;
                    break;
                default:
                    ACK_OUT = ACK_I_INVALID_CMD;
                }
                if (ACK_OUT == ACK_OK) {
                    O_PARAM_LEN = ioMem.D_NUM_BYTES;
                    O_PARAM = ParamBuf;
                }
                break;

            case cmd_DeviceReadEEprom:
                ioMem.D_NUM_BYTES = ParamBuf[0];
                switch (CurrentInterfaceMode) {
                case imATM_BLB:
                    if (!BL_ReadEEprom(&ioMem)) ACK_OUT = ACK_D_GENERAL_ERROR;
                    break;
                default:
                    ACK_OUT = ACK_I_INVALID_CMD;
                }
                if (ACK_OUT == ACK_OK) {
                    O_PARAM_LEN = ioMem.D_NUM_BYTES;
                    O_PARAM = ParamBuf;
                }
                break;

            case cmd_DeviceWrite:
                ioMem.D_NUM_BYTES = I_PARAM_LEN;
                switch (CurrentInterfaceMode) {
                case imSIL_BLB:
                case imATM_BLB:
                case imARM_BLB:
                    if (!BL_WriteFlash(&ioMem)) ACK_OUT = ACK_D_GENERAL_ERROR;
                    break;
                }
                break;

            case cmd_DeviceWriteEEprom:
                ioMem.D_NUM_BYTES = I_PARAM_LEN;
                ACK_OUT = ACK_D_GENERAL_ERROR;
                switch (CurrentInterfaceMode) {
                case imSIL_BLB:
                    ACK_OUT = ACK_I_INVALID_CMD;
                    break;
                case imATM_BLB:
                    if (BL_WriteEEprom(&ioMem)) ACK_OUT = ACK_OK;
                    break;
                }
                break;

            case cmd_DeviceVerify:
                switch (CurrentInterfaceMode) {
                case imARM_BLB:
                    ioMem.D_NUM_BYTES = I_PARAM_LEN;
                    ACK_OUT = BL_VerifyFlash(&ioMem);
                    switch (ACK_OUT) {
                    case brSUCCESS:     ACK_OUT = ACK_OK; break;
                    case 0xC0:          ACK_OUT = ACK_I_VERIFY_ERROR; break;   // brERRORVERIFY
                    default:            ACK_OUT = ACK_D_GENERAL_ERROR; break;
                    }
                    break;
                default:
                    ACK_OUT = ACK_I_INVALID_CMD;
                }
                break;

            default:
                ACK_OUT = ACK_I_INVALID_CMD;
            }
        }

        CRCout = 0;

        wbeg();
        wbyte_crc(cmd_Remote_Escape);
        wbyte_crc(CMD);
        wbyte_crc(ioMem.D_FLASH_ADDR_H);
        wbyte_crc(ioMem.D_FLASH_ADDR_L);
        wbyte_crc(O_PARAM_LEN);

        uint8_t i = O_PARAM_LEN;
        do {
            wbyte_crc(*O_PARAM);
            O_PARAM++;
            i--;
        } while (i > 0);

        wbyte_crc(ACK_OUT);
        wbyte((uint8_t)(CRCout >> 8));
        wbyte((uint8_t)(CRCout & 0xFF));
        dbg_hex("4W: reply len=", (uint8_t)txlen);
        wsend(true);   // main-loop context: wait for the whole reply to drain

        if (isExitScheduled) {
            esc4wayRelease();
            return;
        }
    }
}

// ===========================================================================
//  MSP v1 responder (only what the configurator needs to identify the board
//  and request passthrough)
// ===========================================================================
#define MSP_API_VERSION       1
#define MSP_FC_VARIANT        2
#define MSP_FC_VERSION        3
#define MSP_BOARD_INFO        4
#define MSP_BUILD_INFO        5
#define MSP_STATUS            101
#define MSP_MOTOR             104
#define MSP_BATTERY_STATE     130
#define MSP_MOTOR_CONFIG      131
#define MSP_UID               160
#define MSP_SET_MOTOR         214
#define MSP_SET_PASSTHROUGH   245
// Project-specific: KISS telemetry diagnostic counters. 0xFA is outside the
// range any configurator uses, so it cannot collide with a real MSP command.
#define MSP_KISS_DIAG         250
#define MSP_KISS_RAW          251
#define MSP_EDT_DIAG          252

static volatile bool s_run_fourway = false;

static void msp_reply(uint8_t cmd, const uint8_t *data, uint8_t len)
{
    wbeg();
    wbyte('$'); wbyte('M'); wbyte('>');
    wbyte(len);
    uint8_t crc = len;
    wbyte(cmd);  crc ^= cmd;
    for (uint8_t i = 0; i < len; i++) {
        wbyte(data[i]);
        crc ^= data[i];
    }
    wbyte(crc);
    wsend(false);   // interrupt context: fire-and-return, host serialises requests
}

static void msp_handle(uint8_t cmd, const uint8_t *payload, uint8_t plen)
{
    (void)payload; (void)plen;
    // Must be >= the largest reply built below. MSP_KISS_DIAG returns nine u32
    // counters (36 bytes); this was 26 and silently smashed the stack when that
    // command was added, which crashed the board on every diagnostic query.
    uint8_t buf[64];

    switch (cmd) {
    case MSP_API_VERSION:
        buf[0] = 0;    // MSP protocol version
        buf[1] = 1;    // API major
        buf[2] = 46;   // API minor
        msp_reply(cmd, buf, 3);
        break;

    case MSP_FC_VARIANT:
        memcpy(buf, "BTFL", 4);   // identify as Betaflight so the configurator is happy
        msp_reply(cmd, buf, 4);
        break;

    case MSP_FC_VERSION:
        buf[0] = 4; buf[1] = 5; buf[2] = 0;
        msp_reply(cmd, buf, 3);
        break;

    case MSP_BOARD_INFO:
        // Board identifier - cosmetic, just what the configurator displays.
        // Was "S405" (carried over from the F405 build); corrected so it does
        // not claim to be an F4 board.
        memcpy(buf, "SH56", 4);
        buf[4] = 0; buf[5] = 0;   // hardware revision (u16)
        buf[6] = 0;               // 0 == FC
        msp_reply(cmd, buf, 7);
        break;

    case MSP_BUILD_INFO:
        memcpy(buf, "Jan 01 2026", 11);
        memcpy(buf + 11, "00:00:00", 8);
        memcpy(buf + 19, "0000000", 7);
        msp_reply(cmd, buf, 26);
        break;

    case MSP_UID: {
        // 96-bit unique device ID. UID_BASE is 0x08FFF800 on the H5 - the F405
        // original read 0x1FFF7A10, which is unmapped on this part and would
        // BusFault as soon as the configurator issued MSP_UID during its
        // identification handshake.
        const uint32_t *uid = (const uint32_t *)UID_BASE;
        memcpy(buf + 0, &uid[0], 4);
        memcpy(buf + 4, &uid[1], 4);
        memcpy(buf + 8, &uid[2], 4);
        msp_reply(cmd, buf, 12);
        break;
    }

    case MSP_MOTOR:
        memset(buf, 0, 16);   // 8 x u16 motor values
        msp_reply(cmd, buf, 16);
        break;

    case MSP_MOTOR_CONFIG:
        buf[0] = 0xE8; buf[1] = 0x03;   // minthrottle 1000
        buf[2] = 0xD0; buf[3] = 0x07;   // maxthrottle 2000
        buf[4] = 0xE8; buf[5] = 0x03;   // mincommand 1000
        buf[6] = ESC_COUNT;             // motor count
        buf[7] = 14;                    // motor pole count
        buf[8] = 1;                     // uses DShot telemetry
        msp_reply(cmd, buf, 9);
        break;

    case MSP_BATTERY_STATE:
        memset(buf, 0, 11);
        msp_reply(cmd, buf, 11);
        break;

    case MSP_STATUS:
        memset(buf, 0, 11);
        msp_reply(cmd, buf, 11);
        break;

    case MSP_SET_MOTOR:
        msp_reply(cmd, buf, 0);   // acknowledge, ignore (no motor test here)
        break;

    case MSP_SET_PASSTHROUGH:
        buf[0] = ESC_COUNT;       // number of ESCs the configurator can talk to
        msp_reply(cmd, buf, 1);
        s_run_fourway = true;     // main loop will take over via fourway_run()
        break;

    // Project-specific diagnostic: three u32 counters, little-endian.
    // Lets "the GUI shows zero telemetry" be diagnosed over the USB link alone.
    case MSP_KISS_DIAG: {
        const uint32_t c[14] = {
            kiss_dma_irq_count, kiss_rx_ok_count, kiss_crc_fail_count,
            kiss_probe_edges,   kiss_probe_high,  kiss_probe_total,
            (kiss_probe_port << 12) | (kiss_probe_moder << 8)
                | (kiss_probe_pupd << 4) | kiss_probe_afr,
            kiss_probe_gpio_high, kiss_probe_gpio_total,
            kiss_probe_ctrl_high, kiss_probe_moder2,
            kiss_probe_drive_high, kiss_probe_drive_total,
            kiss_idle_resync_count
        };
        memcpy(buf, c, sizeof(c));
        msp_reply(cmd, buf, sizeof(c));
        // Ask the main loop to re-sample PB11; the result is returned by the
        // NEXT query. Sampling here would mean 60 ms inside the USB interrupt.
        kiss_probe_request = true;
        break;
    }

    // The last CRC-passing telemetry frame, verbatim and unscaled. Lets a
    // suspect decoded value be attributed to the ESC or to our parsing without
    // guessing from the scaled number.
    case MSP_KISS_RAW:
        memcpy(buf, kiss_last_good_frame, 10);
        msp_reply(cmd, buf, 10);
        break;

    /*
     * BDShot frame-type counts. Answers the one question the GUI cannot: is the
     * ESC actually sending extended frames? erpm climbing with edt stuck at 0
     * means the ESC only ever sends eRPM - either it has no EDT support, or it
     * never accepted command 13.
     */
    case MSP_EDT_DIAG: {
        uint32_t d[11];
        d[0] = erpm_frames_total;
        d[1] = edt_frames_total;
        d[2] = bdshot_crc_fail_total;
        for (uint8_t i = 0; i < 8; i++) d[3 + i] = edt_frames_by_type[i];
        memcpy(buf, d, sizeof(d));
        msp_reply(cmd, buf, sizeof(d));
        break;
    }

    default:
        msp_reply(cmd, buf, 0);   // empty ack so the configurator doesn't stall
        break;
    }
}

// ===========================================================================
//  Link router: MSP framing on top of the existing motor protocol
// ===========================================================================
typedef enum {
    L_IDLE, L_HDR_M, L_HDR_ARROW, L_LEN, L_CMD, L_PAYLOAD, L_CRC
} link_state_t;

void link_rx(const uint8_t *buf, uint32_t len)
{
    static link_state_t st = L_IDLE;
    static uint8_t mlen, mcmd, mcrc, midx;
    static uint8_t mpayload[64];

    for (uint32_t k = 0; k < len; k++) {
        uint8_t b = buf[k];

        // While passthrough is active every byte belongs to the 4-way link.
        if (s_run_fourway) {
            rxq_push(b);
            continue;
        }

        switch (st) {
        case L_IDLE:
            if (b == '$') {
                st = L_HDR_M;
            } else {
                // Not MSP: hand back to the normal motor-command parser so the
                // existing host GUI keeps working.
                serial_process_rx_bytes(&b, 1);
            }
            break;
        case L_HDR_M:
            st = (b == 'M') ? L_HDR_ARROW : L_IDLE;
            break;
        case L_HDR_ARROW:
            st = (b == '<') ? L_LEN : L_IDLE;
            break;
        case L_LEN:
            mlen = b;
            mcrc = b;
            midx = 0;
            st = (mlen > sizeof(mpayload)) ? L_IDLE : L_CMD;
            break;
        case L_CMD:
            mcmd = b;
            mcrc ^= b;
            st = (mlen > 0) ? L_PAYLOAD : L_CRC;
            break;
        case L_PAYLOAD:
            mpayload[midx++] = b;
            mcrc ^= b;
            if (midx >= mlen) st = L_CRC;
            break;
        case L_CRC:
            if (b == mcrc) {
                msp_handle(mcmd, mpayload, mlen);
            }
            st = L_IDLE;
            break;
        }
    }
}

bool fourway_pending(void) { return s_run_fourway; }

void fourway_run(void)
{
    dbg("4W: run enter");
    esc4wayInit();
    esc4wayProcess();   // blocks until the configurator exits or the link idles
    dbg("4W: run exit");
    s_run_fourway = false;
    // Drain any stale bytes so the next session starts clean.
    rxq_head = rxq_tail = 0;
}
