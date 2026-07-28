# BDShot Implementation on STM32H562

Bidirectional DShot (BDShot) implementation for the **STM32H562RGT6** (Cortex-M33 @ 240MHz). This is a port of a sibling STM32F405 BDShot project to the H5 family - it drives ESCs with DShot600 and decodes the extended DShot telemetry (eRPM) response on the same single wire using timer + GPDMA input capture with signal inversion, same as the F405 version.

## Port status (read this first)

This port is **bring-up / bench stage**, not yet at feature parity with the F405 project:

- **Working**: clock/PLL bring-up (240MHz), DShot600 BDShot output + eRPM telemetry decode via GPDMA1, KISS telemetry request/decode on USART3, watchdog, eRPM filtering (MAD/EMA/Kalman).
- **Not ported yet**: the USB CDC host link, the buttonless-DFU bootloader, and the AM32/BLHeli 4-way configurator passthrough. The H562's USB OTG core needs a fresh STM32H5xx_HAL-based PCD/LL_USB port; `src/bootloader.c`, `src/fourway.c`, `src/usb_it.c`, `USB_DEVICE/`, and `Middlewares/` are still in the tree (untouched, still F4-flavored) for that future work, but are **excluded from the build** in `CMakeLists.txt`.
- **Consequence**: there is currently no host link. `main.c` instead runs a `BENCH_THROTTLE_TEST` mode that self-ramps a bounded throttle value on all four motors so the DShot/BDShot output and telemetry path can be exercised on a scope/motor without a PC connection. It is not a flight-ready firmware.
- The `python/` GUI/CLI tooling in this tree is carried over from the F405 project and assumes a USB CDC serial port (`/dev/ttyACM0`) - it will not talk to this board until the USB host link above is ported.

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

## Flashing (OpenOCD + ST-Link)

There is no DFU bootloader on this board yet, so every flash goes through ST-Link/OpenOCD:

```bash
openocd -f openocd.cfg -c "init" -c "halt" \
  -c "flash write_image erase bin/main.elf" -c "verify_image bin/main.elf" \
  -c "reset run" -c "exit"
```

See the comments at the top of [openocd.cfg](openocd.cfg) for the full rationale (transport, reset config, etc).

### Checking firmware progress without a debugger session

`main.c` sets `debug_test_variable` at a few checkpoints (reached `main()`, passed `setup()`, started the main loop). You can read it directly out of RAM with OpenOCD while the target runs:

```bash
openocd -f openocd.cfg -c "init" -c "reset run" -c "sleep 2000" \
  -c "halt" -c "mdw 0x20002268 1" -c "resume" -c "shutdown"
```

## Testing DShot Output (bench mode)

With no host link ported, bring-up is done via the `BENCH_THROTTLE_TEST` ramp in `main.c` (enabled by default) plus the USART3 debug UART:

1. Wire an FTDI/USB-TTL adapter to USART3 (see Pin Connections below) at 115200 baud to see status messages ("STM32H562 is starting", disarm sequence, etc).
2. Flash the firmware and power the board with an ESC/motor connected to motor output 1 (PA3).
3. Motor 1's throttle (mirrored to motors 2-4) ramps up and down automatically in bounded steps - watch the motor/scope, no PC-side app needed.

The `python/` GUI (`cd python && python main.py`) is left in the tree from the F405 project but requires the USB CDC host link that is not yet ported on this board.

## DShot Configuration

Set in [src/global_constants.h](src/global_constants.h):
- `DSHOT_MODE 600` (DShot300 also supported by the bit-banging timing tables; 150/1200 are not enabled)
- `BDSHOT 1` (bidirectional telemetry enabled)
- `ESC_BRAND` selects AM32 vs BLHeli_S bitrate-multiplier tuning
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

### KISS Telemetry RX - Only for AM32 ESC (BLHeli_S does not have KISS)

| AM32 pin | STM32H562 Pin      |
|----------|--------------------|
| TXD      | PB11 (USART3 RX)   |

### Serial Debug (FTDI / USB-TTL)

| FTDI Signal  | STM32H562 Pin     |
|--------------|-------------------|
| RXD (yellow) | PB10 (USART3 TX)  |
| GND          | GND               |

**Note**: Connect FTDI RX -> STM32 PB10 (TX). USART3 runs at 921600 (`SERIAL_BAUD_RATE`, unused until the host link is ported) with debug prints currently sent at 115200 (`DEBUG_SERIAL_BAUD_RATE`).

## Features

- DShot command generation (throttle + telemetry request) via GPDMA1-driven bit-banging on TIM1/TIM8
- Bidirectional DShot telemetry decoding (eRPM), with optional MAD/EMA/Kalman filtering (`global_constants.h`)
- KISS telemetry request/decode (voltage, current, temperature, consumption) over USART3
- Software watchdog (500ms) that disarms all motors on timeout
- Bench self-test throttle ramp for host-link-free bring-up (`BENCH_THROTTLE_TEST` in `main.c`)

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

- Debug text goes out over USART3 TX (PB10, via FTDI) at 115200 baud - there is no other console until the USB host link is ported.
- `src/bootloader.c`, `src/fourway.c`, `src/usb_it.c`, `USB_DEVICE/`, and `Middlewares/` are present but unused (excluded in `CMakeLists.txt`); they're F4-flavored leftovers kept for the future USB port, not dead code to delete.
- DShot600 is the only mode currently tuned/enabled (`DSHOT_MODE` in `global_constants.h`).

## License

This project is licensed under the Apache License 2.0 - see the [LICENSE](LICENSE) file for details.
