#ifndef BDSHOT_H_
#define BDSHOT_H_
#include "global_variables.h"

void update_motors();
void preset_bb_buffers();

/*
 * Send a DShot special command (1..47) to all four motors.
 *
 * DShot commands only take effect if they carry the telemetry request bit and
 * are repeated - the EDT spec wants at least 6 of command 13 in succession.
 * Throttle is forced to the command value for the duration and restored after,
 * so this MUST only be called with the motors disarmed / at zero throttle.
 */
void send_dshot_command_all(uint16_t command, uint8_t repeats);

#endif /*BDSHOT_H_*/