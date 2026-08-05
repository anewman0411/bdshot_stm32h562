#ifndef TELEMETRY_H_
#define TELEMETRY_H_

#include <stdint.h>

void process_telemetry();

/*
 * BDShot response frame counters, for telling "the ESC is not sending EDT"
 * apart from "we are not decoding it" - the same question the KISS counters
 * answered for the other telemetry path. Read over the host link with
 * MSP_EDT_DIAG; see python/kiss_diag.py.
 *
 *   erpm_frames  climbing, edt_frames 0 -> the ESC only sends eRPM. Either it
 *                has no EDT support, or it never accepted command 13.
 *   edt_frames   climbing -> EDT is live; anything still reading 0 in the GUI
 *                is a transport or display problem, not the ESC.
 */
extern uint32_t erpm_frames_total;
extern uint32_t edt_frames_total;
extern uint32_t edt_frames_by_type[8];  // indexed by the 3-bit EDT prefix
extern uint32_t bdshot_crc_fail_total;

#endif /* TELEMETRY_H_ */