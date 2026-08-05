# BDShot Implementation on STM32H562

Bidirectional DShot (BDShot) implementation for the **STM32H562RGT6** (Cortex-M33 @ 240MHz). This is a port of a sibling STM32F405 BDShot project to the H5 family - it drives ESCs with DShot600 and decodes the extended DShot telemetry (eRPM) response on the same single wire using timer + GPDMA input capture with signal inversion, same as the F405 version.

> **Full user manual**: [doc/manual/manual.pdf](doc/manual/manual.pdf) - a 26-page guide covering safety, wiring (ESCs, drone, oscilloscope, USB, debug UART), flashing, the host protocol, scope verification and troubleshooting. Rebuild it with `cd doc/manual && make`.

## Port status (read this first)

This port is **bring-up / bench stage**, not yet at feature parity with the F405 project:

- **Working**: clock/PLL bring-up (240MHz), DShot600 BDShot output + eRPM telemetry decode via GPDMA1, KISS telemetry request/decode on USART3, watchdog, eRPM filtering (MAD/EMA/Kalman).
- **Working**: the **USB CDC host link** (`src/usb_cdc.c`) - a bare-metal driver for the H562's `USB_DRD_FS` peripheral, no HAL and no ST middleware. The board enumerates as `0483:5741` / `/dev/ttyACM0`, and `src/serial.c` speaks the same `0xAA`/CRC16 packet protocol as the F405 build, so the `python/` GUI and CLI work against this board.
- **Working**: **buttonless USB DFU**. `./flash_dfu.sh` reflashes over the USB-C cable alone - no BOOT0, no RESET, no ST-Link. See [Buttonless USB DFU flashing](#buttonless-usb-dfu-flashing).
- **Not ported yet**: the AM32/BLHeli 4-way configurator passthrough. `src/fourway.c`, `src/usb_it.c`, `USB_DEVICE/`, and `Middlewares/` are still in the tree (untouched, still F4-flavored) but are **excluded from the build** in `CMakeLists.txt` - they target the F405's Synopsys OTG_FS core, which is a different peripheral from the H562's USB_DRD_FS and cannot simply be retargeted.
- **Not flight-ready**: this is bench firmware. The bit-bang DShot timing in particular is re-derived rather than measured on this MCU - see [DShot Configuration](#dshot-configuration).

## Requirements & Installation

### System Packages (Ubuntu/Debian)
```bash
sudo apt update
sudo apt install -y git cmake make gcc-arm-none-eabi gdb-multiarch dfu-util
pip install pyserial
pip install pyqt6
pip install pyqtgraph
```

#### OpenOCD: build from source (required for STM32H5)

Distro-packaged OpenOCD (apt's 0.11.0) does **not** know about the STM32H5 family and fails with `Can't find target/stm32h5x.cfg`. You need OpenOCD >= 0.13 built from [STMicroelectronics/OpenOCD](https://github.com/STMicroelectronics/OpenOCD):

```bash
git clone https://github.com/STMicroelectronics/OpenOCD ~/tools/OpenOCD
cd ~/tools/OpenOCD
./bootstrap && ./configure && make
sudo make install   # installs to /usr/local/bin, which comes before /usr/bin in PATH,
                     # so plain `openocd` picks up the new build automatically
```

#### Verify Tool Versions
```bash
arm-none-eabi-gcc --version
openocd --version   # must be >= 0.13 and list stm32h5x support
st-info --version
```

## Build Instructions

```bash
mkdir build && cd build
cmake ..
make
```

This generates `bin/main.elf`, `bin/main.hex`, and `bin/main.bin`.

## Flashing

**Day to day, use `./flash_dfu.sh`** - one USB-C cable, no buttons, no ST-Link. See [Buttonless USB DFU flashing](#buttonless-usb-dfu-flashing) below.

### First flash / recovery (ST-Link + OpenOCD)

You need this only once on a board that has never run this firmware, or to recover one that will not enumerate:

```bash
openocd -f openocd.cfg -c "init" -c "halt" \
  -c "flash write_image erase bin/main.elf" -c "verify_image bin/main.elf" \
  -c "reset run" -c "exit"
```

See the comments at the top of [openocd.cfg](openocd.cfg) for the full rationale (transport, reset config, etc).

**No ST-Link?** The chip's ROM bootloader needs no firmware at all. Hold BOOT0, tap RESET, release BOOT0, then flash straight over USB-C:

```bash
dfu-util -a 0 -d 0483:df11 -s 0x08000000:leave -D bin/main.bin
```

### Checking firmware progress without a debugger session

`main.c` sets `debug_test_variable` at a few checkpoints (`1` = reached `main()`, `2` = passed `setup()`, `3` = started the main loop). You can read it directly out of RAM with OpenOCD while the target runs:

```bash
openocd -f openocd.cfg -c "init" -c "reset run" -c "sleep 2000" \
  -c "halt" -c "mdw 0x2009FFE0 1" -c "resume" -c "shutdown"
```

The address is fixed by the `.noinit.debug` subsection in [link/STM32H562RGTX_FLASH.ld](link/STM32H562RGTX_FLASH.ld) (top of RAM, `_estack + 0`), so it does not move when unrelated globals change. Confirm it for a given build with `arm-none-eabi-nm bin/main.elf | grep debug_test_variable`.

## Buttonless USB DFU flashing

`./flash_dfu.sh` flashes `bin/main.bin` over the board's USB-C cable with **no BOOT0 press, no RESET press and no ST-Link**. The mechanism has four parts:

1. The host writes the token `DFU!` to `/dev/ttyACM0` (or drops DTR at 1200 baud - the Arduino convention). Both are handled in `src/usb_cdc.c`.
2. The firmware writes a magic word (`bootKey`, `0xDEADBEEF`) to a fixed no-init RAM address, `0x2009FFE4`, and resets.
3. `.noinit` is neither flash-loaded nor zeroed, so the word survives the reset.
4. `Reset_Handler` calls `checkForBootLoaderRequest()` **before** `.data`/`.bss` init and jumps into the ROM DFU bootloader. `dfu-util` then flashes over the same cable.

The ROM bootloader supplies the USB DFU device itself, so the flashing half needs no firmware support - which is also why BOOT0 still works as a recovery path on a board with broken firmware.

```bash
./flash_dfu.sh              # trigger DFU, then flash bin/main.bin over USB-C
./flash_dfu.sh --enter      # trigger DFU only, leave the board sitting in it
./flash_dfu.sh --probe      # verify the ROM bootloader address on your part
```

The script tries each route into DFU in order - already in DFU, then the CDC token, then ST-Link if one is attached, and finally it asks for a BOOT0 tap. Only the first two are needed in normal use.

**Keep the USB PID in step.** `usb_cdc.c`'s device descriptor says `0483:5741`, and both `flash_dfu.sh` (`CDC_ID`) and `python/serial_comm.py` (`BDSHOT_USB_PID`) hardcode it. Changing it in one place without the others breaks auto-detection.

**Unverified constant**: `SYSTEM_BOOTLOADER_ADDR` in [src/bootloader.h](src/bootloader.h) is `0x0BF97000`, taken from ST's [jump-to-bootloader article](https://community.st.com/t5/stm32-mcus/how-to-jump-to-system-bootloader-from-application-code-on-stm32/ta-p/49424) for the H563/H573 (the H562 shares that bootloader; it was only added to AN2606 in rev 63). It disagrees with this device's own CMSIS header, which puts system flash at `0x0BF80000` + 64K - a window ending at `0x0BF90000`. So run `./flash_dfu.sh --probe` once and confirm before relying on it. `checkForBootLoaderRequest()` validates the vector table it finds (initial SP in SRAM, reset vector a Thumb address in system flash) and falls through to a normal application boot if it looks wrong, so a bad address costs a boot, not a brick.

## Wiring and first spin

> ### PROPELLERS OFF
> Every step below assumes bare motor bells, and none of them needs props fitted. Restrain the airframe too - four motors at even modest throttle will move an unsecured frame. Keep the battery disconnect within reach.

### What you need

4 ESCs, 4 motors, a LiPo, the board, and a **data** USB-C cable (charge-only cables power the board while the PC sees nothing at all).

Set two things before wiring anything:

- **Bidirectional DShot must be ENABLED in the ESC's own firmware** (BLHeli_S/Bluejay or AM32 configurator). The flight controller cannot switch this on remotely. If it is off, motors still spin but every eRPM reading stays 0.
- **`ESE_BRAND` must match your ESC** in [src/global_constants.h](src/global_constants.h) - `1` for AM32, `0` for BLHeli_S. It selects the telemetry response bitrate.

### Step 1 - ESC signal wires (battery disconnected)

| Motor | ESC signal wire goes to |
|-------|-------------------------|
| 1     | **PA3** |
| 2     | **PB0** |
| 3     | **PB1** |
| 4     | **PA2** |

These are 3.3V signal lines. Never connect battery voltage to them.

### Step 2 - Ground (one wire, and it is not optional)

**Connect ground before signal, and disconnect it last.**

Ground is not a fourth signal or a power connection - it is the shared *reference*. Voltage only exists as a difference between two points. When the MCU drives PA3 to 3.3V it means 3.3V relative to *its* ground; the ESC decides high-vs-low relative to *its* ground. With no shared reference those two can sit at arbitrary potentials and the ESC cannot interpret the signal at all - the usual symptom is motors twitching or ignoring commands while the ESCs beep normally.

You need **one** wire, not four. On a real build all four ESC grounds are already common through the power distribution board:

```
battery -  --+-- ESC1 GND
             +-- ESC2 GND     already common
             +-- ESC3 GND     through the PDB
             +-- ESC4 GND
                   |
                   +--------- one wire --------- board GND
```

Four separate returns is marginally better practice (one return path per signal, less crosstalk), but electrically one is enough.

This matters most in exactly the bench setup below, where the board is powered from USB and the ESCs from the LiPo: until you connect their grounds, the two systems have **no electrical relationship whatsoever**.

### Step 3 - Motors to ESCs

Three phase wires per motor into the ESC's three outputs. Order does not matter electrically - swapping any two reverses rotation, which you correct in the ESC configurator, not by rewiring.

### Step 4 - USB to the PC

One USB-C cable, board to machine. Carries both the host link and firmware flashing.

### Step 5 - Telemetry wire (optional, AM32 only)

ESC 1 `TXD` -> **PC11**, for KISS telemetry (voltage, current, temperature, consumption). BLHeli_S has no KISS.

The pad is selectable: `KISS_RX_PIN` in [src/global_constants.h](src/global_constants.h) chooses PC11 (default) or PB11, both USART3_RX on AF7. PC11 is the default because PB11 is the debug console's RX pin - putting telemetry on PC11 leaves the console fully usable at the same time, which the old PB11 default made impossible.

### Step 6 - Verify the link BEFORE connecting the battery

With the ESCs still unpowered:

```bash
lsusb | grep 0483
ls /dev/ttyACM*
```

Expected:

```
Bus 001 Device 052: ID 0483:5741 STMicroelectronics H562 DFU VCP
/dev/ttyACM0
```

If nothing appears, stop and fix that first - see [Troubleshooting](#troubleshooting).

### Step 7 - Connect the battery

Props off, frame restrained, disconnect within reach. Plug the LiPo into the PDB/ESCs. You should hear the ESCs' arming beeps - the firmware sends about one second of zero throttle at boot, which is what arms most ESCs.

**Motors will not spin yet.** `BENCH_THROTTLE_TEST` is disabled by default, so throttle stays at 0 until the host commands it. That is intentional.

### Step 8 - Spin the motors

```bash
cd python && python main.py
```

1. Press **ARM** - sends throttle `0` (`arm_motor` in `config.cfg`). ESCs arm and idle.
2. Set the value box low. It defaults to **100**, just above the DShot minimum of 48.
3. Press **Send**.

Work up in small steps - 100, 200, 300 - watching eRPM populate in the live values table.

**DISARM** sends 40, which is below the throttle floor, so the motors stop.

| DShot value | Meaning |
|-------------|---------|
| 0           | Disarmed / no command |
| 1-47        | Special commands (beep, direction, save settings) |
| **48**      | **Minimum throttle** - motors just begin turning |
| 2047        | Full throttle |

### Shutdown order

DISARM in the GUI, then disconnect the battery, then USB and signal wires.

### Built-in safety behaviour

- **Watchdog, 500ms** (`WATCHDOG_TIMEOUT_MS`). If the GUI closes, the cable is pulled, or the PC sleeps, all four motors disarm automatically. Closing the GUI is a valid emergency stop.
- `quitting_disarm = True` in `config.cfg` disarms on exit.
- Any packet failing CRC is discarded, so a corrupted throttle value is never applied.

### If the motors do not spin

| Symptom | Check |
|---------|-------|
| No beeps when the battery is connected | ESC power wiring, battery charge |
| Beeps, but no response to throttle | Common ground (Step 2); signal on the correct pin |
| Spins, but eRPM stays 0 | Bidirectional DShot not enabled in the ESC firmware, or `ESE_BRAND` mismatch |
| Erratic or stuttering | Unverified bit-bang timing - scope PA3, see [doc/manual/manual.pdf](doc/manual/manual.pdf) Ch. 9 |
| Nothing at all | Is the firmware even running? Check `debug_test_variable` (below) |

> **Two open caveats.** The DShot bit timing in this port is *computed, not measured* - verify it on a scope before trusting that commanded throttle equals applied throttle. And the telemetry decode path has never been exercised against real ESCs, so eRPM readings are unproven.

## Host link (python GUI / CLI)

The board enumerates as `0483:5741` on `/dev/ttyACM0`. `python/serial_comm.py` auto-detects it by VID:PID, so the `serial_port` line in `config.cfg` is only a fallback.

### Driving it from your own code

```python
from serial_comm import SerialComm, find_bdshot_port

c = SerialComm(find_bdshot_port(), 921600, timeout=0.2)
c.send_motors(0, 0, 0, 0)          # 0 = disarmed
tele, kiss = c.recv_feedback()
print(tele, kiss)
c.close()
```

On a board with no ESCs attached this prints `(0, 0, 0, 0) None` - no telemetry response, so the short packet form is used. That is a good end-to-end check of the link.

### Wire protocol

`src/serial.c` implements the same protocol as the F405 build, so the `python/` tooling is shared:

| Direction | Bytes | Layout |
|-----------|-------|--------|
| host to board | 11 | `0xAA` \| `m1 m2 m3 m4` (u16 LE, 0-2047) \| CRC16 over `[0..8]` |
| board to host | 31 | `0xAA` \| `tele1..4` (u16 LE) \| EDT block (20 B) \| CRC16 over `[0..28]` |
| board to host | 47 | as above + `temp, volt, curr, cons` (f32 LE) \| CRC16 over `[0..44]` |

CRC16 is CCITT (poly `0x1021`, init `0xFFFF`). The 27-byte form is sent whenever fresh KISS telemetry is available, the 11-byte form otherwise.

The `tele` words are the **raw DShot telemetry values**, not decoded eRPM - `parse_telemetry()` in `serial_comm.py` does the eRPM decode host-side.

The **EDT block** is 5 bytes per motor, motors 1-4 in order: `temp` (C), `volt` (0.25V/LSB), `current` (A), `stress`, `status`. These are values the firmware *latched* from extended DShot frames, not the raw frame. They have to be latched: eRPM frames arrive ~1000x more often than EDT frames, so a host decoding only the newest raw frame sees an EDT value in well under 1% of packets - which is why those GUI columns used to read 0 forever. EDT itself is switched on at boot with DShot command 13 (`EDT_ENABLE_REPEATS` in `global_constants.h`); an ESC that never receives it sends eRPM only.

Every valid packet feeds the watchdog. If the host stops sending for `WATCHDOG_TIMEOUT_MS` (500 ms), all four motors are disarmed automatically.

### Host-free bench mode

For scope work with no PC app, enable `BENCH_THROTTLE_TEST` in [src/main.c](src/main.c) (**disabled by default**, since it would fight the host for control of the motor values):

1. Optionally wire an FTDI/USB-TTL adapter to USART3 (see Pin Connections) at 115200 baud for status messages.
2. Flash, and power the board with an ESC/motor on motor output 1 (PA3).
3. Motor 1's throttle (mirrored to motors 2-4) ramps up and down automatically between DShot 48 and 600 (~28%) in 5-step increments every 1 ms, looping forever.

**Propellers off.** This mode also feeds the watchdog unconditionally, so the watchdog will not stop the ramp.

## DShot Configuration

Set in [src/global_constants.h](src/global_constants.h):
- `DSHOT_MODE 600` (DShot300 also supported by the bit-banging timing tables; 150/1200 are not enabled)
- `BDSHOT 1` (bidirectional telemetry enabled)
- `ESE_BRAND` selects AM32 (`1`) vs BLHeli_S (`0`) bitrate-multiplier tuning. Note the spelling - the constant really is `ESE_BRAND`, not `ESC_BRAND`; it is a typo in the original source that the code depends on, so `#if ESC_BRAND` would silently evaluate false.
- Bit-bang timing (`DSHOT_BB_1_LENGTH`/`DSHOT_BB_0_LENGTH`) is carried over from the F405 build's **measured** (scope) duty cycle, re-derived for this MCU's 400-tick (240MHz) DShot600 bit period instead of F405's 140-tick (168MHz) one. Treat it as a starting point - verify/retune with a scope during bring-up, same as the F405 build required.

## Clock Configuration

SYSCLK is 240MHz, not the H562's 250MHz max, because 240,000,000 divides evenly by the DShot600 bit rate (600,000 Hz); 250MHz does not (see the comment in `global_constants.h`). Recipe: HSE 8MHz -> PLL1 /M1 *N60 /P2 -> VCO 480MHz -> SYSCLK 240MHz, at VOS0 with 5 flash wait states. Only an 8MHz HSE crystal is currently supported (`setup.c` `#error`s at compile time for any other `HSE_VALUE`).

**Errata note**: SYSCLK on this device's PLL1 in this mode is driven by `pll1_p_ck`, not `pll1_r_ck` - confirmed via ES0565 (STM32H562xx/563xx/573xx errata) erratum 2.2.27. Configuring PLL1R instead of PLL1P here will hang the SW->SWS clock switch forever; see the comment in `setup.c`'s `setup_PLL()` for details.

## Pin Connections (STM32H562RGT6)

### Motor / ESC Connections

| Motor | STM32H562 Pin | DMA / Timer |
|-------|---------------|-------------|
| 1     | PA3           | GPDMA1 Ch0 / TIM1_CH1 (GPIOA) |
| 2     | PB0           | GPDMA1 Ch1 / TIM8_CH1 (GPIOB) |
| 3     | PB1           | GPDMA1 Ch1 / TIM8_CH1 (GPIOB) |
| 4     | PA2           | GPDMA1 Ch0 / TIM1_CH1 (GPIOA) |

Plus **one ground wire** between the ESC/PDB ground and board `GND` - see [Step 2](#step-2---ground-one-wire-and-it-is-not-optional) for why it is mandatory.

Note the pairing: motors 1 and 4 are both GPIOA on GPDMA1 Ch0, motors 2 and 3 are both GPIOB on Ch1. Each channel writes a whole port at once, so the pairs update together.

### KISS Telemetry RX - Only for AM32 ESC (BLHeli_S does not have KISS)

| AM32 pin | STM32H562 Pin      |
|----------|--------------------|
| TXD      | PC11 (USART3 RX)   |

Selectable via `KISS_RX_PIN` - PC11 (default) or PB11, both USART3_RX on AF7.
Everything downstream is identical either way: same USART3, same baud, same
GPDMA1 Channel 2 and request selector, same parser. `kiss_diag.py` reads the
selection back from the board and labels its output with the pin actually in
use, so it cannot mislead you after a change.

The ESC only transmits on this pad when it receives a DShot frame with the
telemetry request bit set - it never sends unprompted. `kiss_request_telemetry()`
raises that bit on the next frame for one motor at ~33Hz, and the reply is a
10-byte KISS packet at 115200 8N1 (temperature, voltage, current, consumption,
eRPM, CRC8). Only ESC 1 is asked, because only its `TXD` is wired.

If all four values read 0 in the GUI, run `python3 python/kiss_diag.py` - it
reads the firmware's frame/CRC counters and a telemetry-pin line probe over USB and tells
you whether the ESC is silent, the wire is wrong, or frames are arriving but
failing CRC.

### USB (host link + DFU flashing)

| USB Signal | STM32H562 Pin      |
|------------|--------------------|
| D-         | PA11 (USB_DRD_FS)  |
| D+         | PA12 (USB_DRD_FS)  |

Configured as AF10 in `usb_cdc.c`. Both the `python/` host link and `./flash_dfu.sh` run over this one cable. The cable must be a **data** cable - charge-only USB-C cables will power the board while the PC sees nothing.

### Serial Debug (FTDI / USB-TTL)

| FTDI Signal  | STM32H562 Pin     |
|--------------|-------------------|
| RXD (yellow) | PB10 (USART3 TX)  |
| GND          | GND               |

**Note**: Connect FTDI RX -> STM32 PB10 (TX). Debug prints go out at 115200 (`DEBUG_SERIAL_BAUD_RATE`). This is optional now that the USB link works, but it is still the only console that survives a USB failure.

## Troubleshooting

### Is the firmware running at all?

`main.c` writes checkpoints to `debug_test_variable` at a fixed RAM address - see [Checking firmware progress without a debugger session](#checking-firmware-progress-without-a-debugger-session). `1` = reached `main()`, `2` = passed `setup()`, `3` = running the main loop. A `1` that never advances almost always means the PLL is hanging - see the errata note under [Clock Configuration](#clock-configuration).

### The PC does not see the board

```bash
lsusb
ls /dev/ttyACM*
sudo dmesg | tail -20
```

| Symptom | Cause |
|---------|-------|
| `lsusb` shows nothing new | Charge-only cable, dock/hub in the way, or a dead port. Use a known data cable, straight into the machine. |
| Nothing even with BOOT0 held | The USB-C connector may not be wired to PA11/PA12 on your board. The ROM bootloader needs no firmware, so if BOOT0 produces nothing, the fault is hardware. |
| `device descriptor read/64, error -71` | The chip is enumerating but its replies are wrong - a firmware bug, not a cable fault. |
| Enumerates but no `/dev/ttyACM*` | Descriptors rejected; check `dmesg` for the specific complaint. |

**An empty `lsusb` proves less than you would think.** Firmware with no USB support can never appear as *anything* - enumeration requires the chip to actively answer the host. So "nothing appears" does not distinguish a wiring fault from a firmware fault. To separate them, hold BOOT0 and tap RESET: the ROM bootloader's USB stack is in silicon, so if `0483:df11` shows up, the hardware is fine.

### `flash_dfu.sh` asks for a BOOT0 press

It found no DFU device, no CDC port and no ST-Link. Almost always nothing is actually connected to the PC - check `lsusb` first. Otherwise the running firmware predates USB CDC support and cannot be asked remotely; flash once via [First flash / recovery](#first-flash--recovery-st-link--openocd) and it will work thereafter.

### Motors and telemetry

See [If the motors do not spin](#if-the-motors-do-not-spin) in the wiring walkthrough.

## Features

- DShot command generation (throttle + telemetry request) via GPDMA1-driven bit-banging on TIM1/TIM8
- Bidirectional DShot telemetry decoding (eRPM), with optional MAD/EMA/Kalman filtering (`global_constants.h`)
- KISS telemetry request/decode (voltage, current, temperature, consumption) over USART3
- Bare-metal USB CDC device (`USB_DRD_FS`, no HAL/middleware) providing the host link and the DFU trigger
- Buttonless USB-C DFU flashing (`flash_dfu.sh` + `src/bootloader.c`)
- Software watchdog (500ms) that disarms all motors on timeout
- Bench self-test throttle ramp for host-link-free bring-up (`BENCH_THROTTLE_TEST` in `main.c`, off by default)

## Resources & References

### DShot Protocol
- [What is DShot and Bidirectional DShot](https://brushlesswhoop.com/dshot-and-bidirectional-dshot/)
- [A Developer's Guide to DShot ESCs](https://www.swallenhardware.io/battlebots/2019/4/20/a-developers-guide-to-dshot-escs)

### Firmware
- [Bluejay Firmware](https://esc-configurator.com/)
- [Bluejay Setup Guide - Oscar Liang](https://oscarliang.com/bluejay-blheli-s/)

### Technical References
- [Bluejay DShot Special Commands](https://github.com/bird-sanctuary/bluejay/blob/main/src/Modules/DShot.asm)
- [Extended DShot Telemetry (EDT) Specification](https://github.com/bird-sanctuary/extended-dshot-telemetry) (mirrored locally at [doc/Telemetry.md](doc/Telemetry.md))

`doc/` also has standalone Python reference scripts (`dshot.py`, `bdshot.py`, and their `*_tutorial.py` companions) that model the protocol/telemetry framing independent of any hardware.

## Notes

- Debug text goes out over USART3 TX (PB10, via FTDI) at 115200 baud. Useful when USB itself is the thing that is broken.
- `src/fourway.c`, `src/usb_it.c`, `USB_DEVICE/`, and `Middlewares/` are present but unused (excluded in `CMakeLists.txt`); they are F4-flavored leftovers kept for the future 4-way passthrough port, not dead code to delete. `src/bootloader.c` and `src/usb_cdc.c` used to be in that group and are now ported and built - note `usb_cdc.c` is a fresh bare-metal driver, not a port of `USB_DEVICE/`, because the H562's `USB_DRD_FS` is a different peripheral from the F405's Synopsys OTG_FS.
- USB is serviced entirely from `USB_DRD_FS_IRQHandler`, deliberately not polled from the main loop - that loop can block for up to 10 ms waiting on a BDShot cycle, which is long enough to stall enumeration.
- The `DFU!` token is only matched while the packet parser is **not** mid-frame (`serial_packet_in_progress()`). Without that guard, a throttle value whose bytes happened to spell the token would reboot the board into the bootloader mid-flight. The single-byte `R` escape that the driver originally had was removed for the same reason - `0x52` occurs constantly in binary throttle data.
- The `.noinit` block at the top of RAM holds the two fixed-address variables the host-side tooling hardcodes: `debug_test_variable` at `0x2009FFE0` and `bootKey` at `0x2009FFE4`. The linker script lists them explicitly and in that order - append new no-init variables after them, never before, or `flash_dfu.sh` will write the wrong word.
- DShot600 is the only mode currently tuned/enabled (`DSHOT_MODE` in `global_constants.h`).

## License

This project is licensed under the Apache License 2.0 - see the [LICENSE](LICENSE) file for details.
