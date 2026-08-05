//## File: bdshot/src/kiss_telemetry.h
#ifndef KISS_TELEMETRY_H_
#define KISS_TELEMETRY_H_

#include <stdint.h>
#include "global_constants.h"  // Added to define MOTORS_COUNT

// Prefix all with "kiss_" to distinguish from EDT/BDShot telemetry

extern uint8_t kiss_rx_buffer[10];  // Buffer for receiving 10-byte KISS telemetry packet

// KISS telemetry values (singles for overall board-level measurements)
extern float kiss_temp;       // Temperature in °C
extern float kiss_volt;       // Voltage in V
extern float kiss_curr;       // Current in A
extern float kiss_consumption;  // Consumption in mAh

// Diagnostic counters - see the comment in kiss_telemetry.c. Exposed over the
// host link via MSP_KISS_DIAG so "GUI shows zeros" can be diagnosed without an
// FTDI adapter or an ST-Link.
extern uint32_t kiss_dma_irq_count;   // complete 10-byte frames received
extern uint32_t kiss_rx_ok_count;     // frames that passed CRC
extern uint32_t kiss_crc_fail_count;  // frames that failed CRC
extern uint32_t kiss_idle_resync_count; // USART IDLE gaps seen (~1 per frame)

// Last CRC-passing frame, raw and unscaled - see kiss_telemetry.c. Exposed via
// MSP_KISS_RAW so a suspect reading can be traced to the ESC or to our parsing.
extern uint8_t kiss_last_good_frame[10];

// PB11 line-activity probe. Distinguishes "ESC is silent" from "ESC is talking
// but we are not decoding it" - see the comment in kiss_telemetry.c.
extern volatile bool     kiss_probe_request;  // set by MSP, serviced in main loop
extern volatile uint32_t kiss_probe_edges;    // transitions seen on PB11
extern volatile uint32_t kiss_probe_high;     // samples that read high
extern volatile uint32_t kiss_probe_total;    // samples taken
extern volatile uint32_t kiss_probe_moder;    // MODER field: 0=in 1=out 2=AF 3=analog
extern volatile uint32_t kiss_probe_pupd;     // PUPDR field: 0=none 1=up 2=down
extern volatile uint32_t kiss_probe_afr;      // alternate-function number
extern volatile uint32_t kiss_probe_gpio_high;   // forced-input pass: high samples
extern volatile uint32_t kiss_probe_gpio_total;  // forced-input pass: total samples
extern volatile uint32_t kiss_probe_ctrl_high;   // PB10 control pin: high samples
extern volatile uint32_t kiss_probe_moder2;      // MODER for pin 11 during pass 2
extern volatile uint32_t kiss_probe_drive_high;  // driven-high pass: high samples
extern volatile uint32_t kiss_probe_drive_total; // driven-high pass: sample count
extern volatile uint32_t kiss_probe_port;        // RX port in use: 1=GPIOB 2=GPIOC
void kiss_run_line_probe(void);

// Ask one ESC for a KISS telemetry packet. Flushes the receive path and marks
// the motor so its next DShot frame carries the telemetry request bit - that
// bit is the entire request mechanism. See kiss_telemetry.c.
void kiss_request_telemetry(uint8_t motor);

// Returns the pending per-motor telemetry requests as a bitmask and clears
// them. Called once per DShot frame by update_motors() in bdshot.c, so the
// request bit goes out on exactly one frame per request.
uint8_t kiss_consume_telemetry_request(void);

// Main-loop half of the USART IDLE frame resync. The ISR only raises a flag;
// the DMA work must NOT run at interrupt priority - see kiss_telemetry.c.
// Call once per main-loop iteration.
void kiss_service_resync(void);

// Setup DMA for KISS telemetry reception on USART3 RX
void setup_kiss_dma(void);

#endif /* KISS_TELEMETRY_H_ */