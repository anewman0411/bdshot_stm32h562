#!/usr/bin/env python3
"""
Diagnose why the GUI shows zero for temperature / voltage / current / consumption.

Those four values come from KISS telemetry, which travels a completely separate
path from eRPM: the ESC sends a 10-byte packet on its telemetry wire into the
board's USART3 RX - PB11 or PC11, whichever KISS_RX_PIN selects. If that wire is
missing, or telemetry is disabled in the ESC, nothing arrives and all four stay
at 0 forever.

From the host you cannot normally tell "nothing is arriving" from "packets are
arriving but failing CRC". This reads three counters out of the firmware over
the existing USB link (MSP command 250) and tells you which it is - no FTDI
adapter and no ST-Link needed.

    python3 kiss_diag.py [port]
    python3 kiss_diag.py --spin 200     # spin the motors while sampling

PROPELLERS OFF before using --spin. See the Spinner class below.
"""

import argparse
import struct
import sys
import time

import serial

from serial_comm import find_bdshot_port, SerialComm

MSP_KISS_DIAG = 250
MSP_KISS_RAW = 251
MSP_EDT_DIAG = 252


def msp_request(cmd, payload=b""):
    """Build an MSP v1 request frame."""
    crc = len(payload) ^ cmd
    for b in payload:
        crc ^= b
    return b"$M<" + bytes([len(payload), cmd]) + payload + bytes([crc])


def motor_packet(m1, m2, m3, m4):
    """Build a 0xAA motor-command packet, same format as serial_comm."""
    data = struct.pack("<BHHHH", 0xAA, m1, m2, m3, m4)
    return data + struct.pack("<H", SerialComm.crc16(data))


def _find_msp(buf, cmd, n_bytes):
    """Locate an MSP reply for `cmd` anywhere in `buf`.

    Scanning rather than assuming offset 0 matters as soon as the motors are
    spinning: the board is then also streaming 0xAA feedback packets, so an MSP
    reply arrives surrounded by unrelated bytes.
    """
    i = buf.find(b"$M>")
    while i != -1:
        if len(buf) < i + 5 + n_bytes:
            return None                      # reply not fully arrived yet
        if buf[i + 4] == cmd:
            return bytes(buf[i + 5:i + 5 + n_bytes])
        i = buf.find(b"$M>", i + 1)
    return None


def msp_query(ser, cmd, n_bytes, keepalive=None, timeout=0.6):
    """Send an MSP request and return its payload, or None on timeout.

    `keepalive` is called while waiting. When the motors are spinning it must
    keep sending motor packets: the firmware watchdog disarms after 500 ms
    without a valid one, so a naive blocking read would stop the motors midway
    through the very measurement we are trying to take.
    """
    ser.reset_input_buffer()
    ser.write(msp_request(cmd))
    buf = bytearray()
    deadline = time.time() + timeout
    while time.time() < deadline:
        if keepalive:
            keepalive()
        chunk = ser.read(256)
        if chunk:
            buf += chunk
            found = _find_msp(buf, cmd, n_bytes)
            if found is not None:
                return found
        else:
            time.sleep(0.005)
    return None


N_COUNTERS = 14
PAYLOAD_END = 5 + N_COUNTERS * 4


def read_counters(ser, keepalive=None):
    """Return the diagnostic u32s, or None if the board did not reply.

    (dma_irq, crc_ok, crc_fail, probe_edges, probe_high, probe_total, pincfg,
     gpio_high, gpio_total, ctrl_high, moder2, drive_high, drive_total,
     idle_resyncs)
    """
    payload = msp_query(ser, MSP_KISS_DIAG, N_COUNTERS * 4, keepalive)
    if payload is None:
        return None
    return struct.unpack("<%dI" % N_COUNTERS, payload)


def read_raw_frame(ser, keepalive=None):
    """Return the last CRC-passing 10-byte telemetry frame, or None."""
    return msp_query(ser, MSP_KISS_RAW, 10, keepalive)


def show_raw_frame(raw):
    """Print the frame byte-for-byte next to what each field decodes to.

    The point is to separate "the firmware decoded it wrong" from "the ESC
    really sent that". Everything here is straight from the KISS layout with no
    clamping or filtering, unlike the values the GUI shows.
    """
    if raw is None or not any(raw):
        print("  no CRC-passing frame captured yet")
        return
    volt = (raw[1] << 8) | raw[2]
    curr = (raw[3] << 8) | raw[4]
    cons = (raw[5] << 8) | raw[6]
    erpm = (raw[7] << 8) | raw[8]
    print("  raw bytes   : " + " ".join(f"{b:02X}" for b in raw))
    print(f"  temperature : {raw[0]:>6}      -> {raw[0]} C")
    print(f"  voltage     : {volt:>6}      -> {volt * 0.01:.2f} V")
    print(f"  current     : {curr:>6}      -> {curr * 0.01:.2f} A")
    print(f"  consumption : {cons:>6}      -> {cons} mAh")
    print(f"  eRPM field  : {erpm:>6}      -> {erpm * 100} eRPM")
    print()
    if volt < 300 or volt > 3000:
        print("  NOTE: voltage is outside 3-30V. If the battery is connected and")
        print("  reading right on a meter, the frame layout or scaling is wrong")
        print("  on our side. If it matches the meter, the layout is correct -")
        print("  and then any odd current value is the ESC's own measurement.")
    else:
        print("  Voltage decodes sensibly, which confirms the frame layout and")
        print("  the 0.01-per-LSB scaling are right. Current uses the identical")
        print("  encoding two bytes along, so an implausible current is the")
        print("  ESC's own reading - typically an uncalibrated or absent shunt")
        print("  (check the current-sense scale/offset in the AM32 configurator,")
        print("  reachable through this board via 4-way passthrough).")


def read_edt_diag(ser, keepalive=None):
    """Return (erpm, edt, crc_fail, by_type[8]) or None."""
    payload = msp_query(ser, MSP_EDT_DIAG, 11 * 4, keepalive)
    if payload is None:
        return None
    v = struct.unpack("<11I", payload)
    return v[0], v[1], v[2], v[3:]


EDT_TYPE_NAMES = {
    1: "temperature", 2: "voltage", 3: "current",
    4: "debug1", 5: "debug2", 6: "stress", 7: "status",
}


def show_edt_diag(now, before):
    """Say whether the ESC is sending extended DShot frames at all.

    The per-motor columns in the GUI come from EDT frames on the signal wire,
    which is a different path from KISS telemetry on its own wire. eRPM frames
    arriving while EDT stays at zero means the ESC is not sending them - no
    amount of host-side decoding can conjure them up.
    """
    if now is None:
        print("  EDT counters unavailable (firmware predates MSP_EDT_DIAG)")
        return
    erpm, edt, crcfail, by_type = now
    d_erpm = erpm - before[0] if before else 0
    d_edt = edt - before[1] if before else 0
    print(f"  eRPM frames decoded     : {erpm:<10} (+{d_erpm} in 3 s)")
    print(f"  EDT  frames decoded     : {edt:<10} (+{d_edt})")
    print(f"  BDShot CRC failures     : {crcfail}")
    if edt:
        seen = [f"{EDT_TYPE_NAMES.get(i, i)}={c}" for i, c in enumerate(by_type) if c and i]
        print("  EDT frame types         : " + ", ".join(seen))
    print()
    total = erpm + edt + crcfail
    pass_rate = 100.0 * (erpm + edt) / total if total else 0.0
    print(f"  decode pass rate        : {pass_rate:.2f}%")
    print()

    # eRPM is the sanity anchor. Bidirectional DShot returns an eRPM frame for
    # every DShot frame sent, including at zero throttle, so eRPM must dominate.
    # If it does not, nothing else in this section can be trusted: the checksum
    # is 4 bits, so roughly 1 in 16 garbage decodes passes by chance and shows
    # up here as a plausible-looking "EDT frame".
    if erpm == 0 and total:
        print("  WARNING: not one eRPM frame has EVER decoded, yet the decoder")
        print(f"  discarded {crcfail} responses. Bidirectional DShot sends eRPM")
        print("  back on every frame, so this is a broken response decode, not")
        print("  a telemetry-content problem.")
        if edt:
            print()
            print(f"  Treat the {edt} 'EDT frames' as false positives. A 4-bit")
            print("  checksum lets ~1 in 16 garbage decodes through, and the type")
            print("  mix below is not a real schedule if voltage and status are")
            print("  missing - status is the one mandatory EDT frame.")
        print()
        print("  Re-run this WITH THE MOTORS SPINNING. A stopped motor is the")
        print("  worst case for the response decode and tells you least.")
    elif erpm and not edt:
        print("  The ESC is sending eRPM but NO extended frames. The enable")
        print("  command (DShot 13) is re-sent every 3 s while disarmed, so if")
        print("  this stays at 0 with the battery connected and motors stopped,")
        print("  this ESC firmware does not support EDT. Bluejay and recent AM32")
        print("  do; older AM32 builds do not. KISS telemetry is unaffected -")
        print("  it is a separate wire and still gives you voltage, current,")
        print("  temperature and consumption for ESC 1.")
    elif erpm and edt:
        if edt > erpm * 0.1:
            print("  EDT frames are arriving faster than the ~1/s the spec")
            print("  schedules, relative to eRPM. Suspect false positives rather")
            print("  than real extended telemetry.")
        else:
            print("  EDT is live at a plausible rate. Any per-motor column still")
            print("  reading 0 is a transport or display problem, not the ESC.")
    else:
        print("  No BDShot frames at all - is the battery connected and are the")
        print("  motors wired? eRPM must work before EDT can.")


class Spinner:
    """Drives the motors from this same process, so no second port is needed.

    You cannot run main.py and this script at once - they would both want
    /dev/ttyACM0 - so if the measurement needs the motors turning, the tool that
    is measuring has to be the one turning them.

    PROPELLERS OFF. Throttle is clamped well below full scale and every exit
    path, including Ctrl-C and any exception, drives the motors back to zero.
    """

    MAX_THROTTLE = 600          # ~28% of the 48..2047 range; plenty for telemetry
    STEP = 10                   # per 20 ms tick, so a ramp takes ~1 s

    def __init__(self, ser, target):
        self.ser = ser
        self.target = min(int(target), self.MAX_THROTTLE) if target else 0
        self.current = 0

    def enabled(self):
        return self.target > 0

    def tick(self):
        """Send one motor packet, easing toward the target. Call often.

        The firmware watchdog disarms after 500 ms without a valid packet, so
        this has to keep being called for the whole measurement window.
        """
        if self.current < self.target:
            self.current = min(self.current + self.STEP, self.target)
        elif self.current > self.target:
            self.current = max(self.current - self.STEP, self.target)
        self.ser.write(motor_packet(*([self.current] * 4)))

    def ramp_to(self, value, seconds=1.5):
        self.target = min(int(value), self.MAX_THROTTLE)
        end = time.time() + seconds
        while time.time() < end:
            self.tick()
            time.sleep(0.02)

    def stop(self):
        """Zero throttle, and keep saying so long enough for it to be heard."""
        self.target = 0
        self.current = 0
        for _ in range(25):
            try:
                self.ser.write(motor_packet(0, 0, 0, 0))
            except Exception:
                return
            time.sleep(0.02)


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port", nargs="?", default=None)
    ap.add_argument("--spin", type=int, metavar="THROTTLE", default=0,
                    help="spin all four motors at this DShot throttle (48-600) "
                         "while sampling. PROPELLERS OFF.")
    args = ap.parse_args()

    port = args.port or find_bdshot_port()
    if not port:
        sys.exit("No bdshot board found. Is it plugged in? Try: lsusb | grep 0483")

    print(f"port: {port}\n")
    ser = serial.Serial(port, 921600, timeout=0.05)
    time.sleep(0.3)

    spinner = Spinner(ser, args.spin)
    if spinner.enabled():
        print("*** PROPELLERS OFF - motors will spin. Ctrl-C stops them. ***")
        print(f"ramping all four motors to {spinner.target}...")

    # Everything from here runs under try/finally so the motors are always
    # commanded back to zero, including on Ctrl-C or an unexpected error.
    try:
        keep = spinner.tick if spinner.enabled() else None
        if spinner.enabled():
            spinner.ramp_to(args.spin)

        edt_before = read_edt_diag(ser, keep)
        first = read_counters(ser, keep)
        if first is None:
            sys.exit(
                "No reply to MSP_KISS_DIAG.\n"
                "The firmware on the board predates this diagnostic - reflash with\n"
                "  cd build && make && cd .. && ./flash_dfu.sh"
            )

        print("sampling for 3 s...")
        sample_end = time.time() + 3.0
        while time.time() < sample_end:
            if keep:
                keep()
            time.sleep(0.02)

        second = read_counters(ser, keep)
        raw = read_raw_frame(ser, keep)
        edt_after = read_edt_diag(ser, keep)
    except KeyboardInterrupt:
        print("\ninterrupted - stopping motors")
        second = None
        raw = edt_after = None
    finally:
        if spinner.enabled():
            print("stopping motors...")
        spinner.stop()
        ser.close()

    if second is None:
        sys.exit("Board stopped replying midway - link problem.")

    (frames, ok, bad, edges, high, total, pincfg, ghigh, gtotal,
     ctrl_high, moder2, dhigh, dtotal, idle) = second
    moder, pupd, afr = (pincfg >> 8) & 0xF, (pincfg >> 4) & 0xF, pincfg & 0xF
    # Which pad the firmware is actually listening on (KISS_RX_PIN in
    # global_constants.h). Reported by the board so this script cannot
    # label its output with a pin that is no longer in use.
    PIN = {1: "PB11", 2: "PC11"}.get((pincfg >> 12) & 0xF, "telem RX")
    MODES = {0: "input", 1: "output", 2: "alt-func", 3: "ANALOG"}
    PULLS = {0: "none", 1: "pull-up", 2: "pull-down", 3: "reserved"}
    d_frames = frames - first[0]
    d_ok = ok - first[1]
    d_bad = bad - first[2]
    d_idle = idle - first[13]

    print()
    print(f"  10-byte frames received : {frames:<10} (+{d_frames} in 3 s)")
    print(f"  passed CRC              : {ok:<10} (+{d_ok})")
    print(f"  failed CRC              : {bad:<10} (+{d_bad})")
    print(f"  idle-gap resyncs        : {idle:<10} (+{d_idle} in 3 s)")
    print()
    if total:
        pct = 100.0 * high / total
        print(f"  {PIN} line probe (60 ms) : {edges} transitions, "
              f"line high {pct:.1f}% of {total} samples")
    else:
        print(f"  {PIN} line probe         : not run yet")
    if gtotal:
        gpct = 100.0 * ghigh / gtotal
        print(f"  {PIN} as plain input     : high {gpct:.1f}% of {gtotal} samples")
    if dtotal:
        dpct = 100.0 * dhigh / dtotal
        print(f"  {PIN} driven high (2 ms) : high {dpct:.1f}% of {dtotal} samples")
    print(f"  {PIN} pin config         : MODER={MODES.get(moder,moder)}, "
          f"PUPDR={PULLS.get(pupd,pupd)}, AF{afr}")
    if total:
        cpct = 100.0 * ctrl_high / total
        print(f"  PB10 CONTROL (UART TX)  : high {cpct:.1f}%   "
              f"[must be ~100% - proves the probe works]")
    print(f"  pass-2 MODER readback   : {MODES.get(moder2, moder2)}"
          f"   [must be 'input']")
    print()
    print("  extended DShot telemetry (signal wire - separate from KISS):")
    show_edt_diag(edt_after, edt_before)
    print()
    print("  last good frame, as sent by the ESC:")
    show_raw_frame(raw)
    print()
    print("-" * 62)

    if frames == 0 and total and edges == 0:
        # Decisive: nothing is moving on the wire at all.
        if high > total * 0.9:
            print(f"VERDICT: {PIN} is idle-high. The ESC is transmitting NOTHING.\n")
            print("An idle-high line means the pull-up is working and the wire is")
            print("intact, but the ESC never drives it. So this is an ESC-side or")
            print("wiring-target problem, NOT a firmware problem:")
            print("  1. Is the ESC powered from the battery? USB to the board is")
            print("     not enough - the ESC needs its own supply.")
            print("  2. Is telemetry enabled in the ESC firmware?")
            print("  3. Is the wire on the ESC's TLM/telemetry pad, or on some")
            print("     other pad? Idle-high is also what an unconnected pin")
            print(f"     looks like, because {PIN} has an internal pull-up.")
            print("  4. BLHeli_S has no KISS telemetry at all - only AM32 does.")
        elif high < total * 0.1:
            print(f"VERDICT: {PIN} is stuck LOW.\n")
            print("A telemetry line should idle high. Something external is")
            print("holding this one down against the internal pull-up.")
            if not dtotal:
                print("\nRun this once more - the driven-high pass, which says how")
                print("hard it is being held, is reported by the NEXT query.")
            elif dhigh > dtotal * 0.9:
                print("\nThe pin came up when driven, so it is NOT a dead short and")
                print("the pin itself is alive. Something is pulling it down through")
                print("a resistance the MCU can overcome:")
                print("  - a pull-down resistor or an LED/divider to ground on the")
                print(f"    board - check what else {PIN} connects to,")
                print("  - the ESC end sitting on a pad that is not the TLM pad,")
                print("  - a partial short (solder whisker, flux residue).")
            else:
                print("\nThe pin would NOT come up even when driven push-pull. That")
                print("is a hard short to ground (single-digit ohms) or another")
                print("driver actively holding the line low:")
                print("  - the wire is on a GND pad rather than the TLM pad,")
                print(f"  - a solder bridge from {PIN} to ground on the board,")
                print("  - the ESC is driving the line low (unpowered or")
                print("    misconfigured output stage).")
                print(f"\nUnplug the wire at {PIN} and re-run. If it still reads low")
                print("with nothing attached, the short is on the board, and a")
                print(f"multimeter from {PIN} to GND (power off) will find it.")
        else:
            print(f"VERDICT: {PIN} is at an indeterminate level.\n")
            print("Neither idle-high nor low. Suspect a floating or wrongly")
            print("connected wire.")
    elif frames == 0 and edges > 0:
        print("VERDICT: the ESC IS transmitting, but we are not decoding it.\n")
        print(f"{edges} transitions seen on {PIN}, yet zero complete frames.")
        print("The wire and the ESC are fine - the fault is on the board side:")
        print("  1. Baud mismatch. USART3 runs at DEBUG_SERIAL_BAUD_RATE")
        print("     (115200). If the ESC uses a different rate, the UART sees")
        print("     framing errors and never assembles a 10-byte frame.")
        print(f"  2. Wrong alternate function on {PIN} - it must be the AF that")
        print("     maps USART3_RX on this package.")
        print("  3. DMA request/channel misconfiguration.")
        print("This is the good failure: it is fixable in firmware.")
    elif frames == 0:
        print("VERDICT: no frames, and the line probe has not run yet.")
        print("Run this script once more - the probe result is returned by the")
        print("following query.")
    elif d_ok == 0 and d_bad > 0:
        print("VERDICT: packets are arriving but every one fails CRC.\n")
        print("The wire is right; the bytes are being mangled. Check:")
        print("  1. Baud rate - KISS telemetry is 115200 8N1, which is what")
        print("     DEBUG_SERIAL_BAUD_RATE sets USART3 to. If you changed it,")
        print("     that is the cause.")
        print("  2. Missing common ground between board and ESC.")
        print("  3. Long or unshielded telemetry wire picking up motor noise.")
    elif d_ok > 0:
        print("VERDICT: telemetry is being received and decoded correctly.\n")
        print(f"  {d_ok} good packets in 3 s.")
        print("  If the GUI still shows zeros, the values really are zero -")
        print("  check that the battery is connected and the motors are loaded.")
        if d_bad > d_ok * 0.1:
            print(f"\n  Note: {d_bad} CRC failures ({100.0*d_bad/(d_ok+d_bad):.0f}%).")
            print("  Before suspecting cabling, check the frame rate against")
            print("  the ~33/s request rate. Many ESCs transmit autonomously,")
            print("  far faster than we ask, and anything that resets the RX")
            print("  DMA mid-frame then shifts every following packet until")
            print("  the next resync. That looks exactly like noise but is")
            print("  self-inflicted - the IDLE-gap resync exists to avoid it.")
    else:
        print("VERDICT: frames were received earlier but none during this run.")
        print("  Telemetry has stopped - check the ESC is still powered.")

    print("-" * 62)


if __name__ == "__main__":
    main()
