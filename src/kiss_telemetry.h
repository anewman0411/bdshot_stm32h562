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

// Function to request KISS telemetry from a specific motor by sending 30µs pulse on its signal pin
void kiss_request_telemetry(uint8_t motor);

// Setup DMA for KISS telemetry reception on USART3 RX (PB11)
void setup_kiss_dma(void);

#endif /* KISS_TELEMETRY_H_ */