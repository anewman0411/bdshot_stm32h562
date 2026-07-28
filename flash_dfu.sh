#!/usr/bin/env bash
#
# Buttonless flash of the bdshot STM32F405 board over USB DFU, single cable.
#
# The running firmware exposes a USB CDC virtual COM port (/dev/ttyACM*). This
# script asks it to reboot into the STM32 ROM DFU bootloader, then flashes
# bin/main.bin with dfu-util over the SAME USB cable. No BOOT0/RESET press,
# no ST-Link - those are only needed for the very first flash.
#
# Trigger methods (auto-detected):
#   - data token : writes "DFU!" to the CDC port
#   - 1200-baud touch : opens the CDC port at 1200 baud (Arduino style)
#
# Requirements: dfu-util. Wiring: board USB (PA11/PA12) -> host.
#
# Usage:
#   ./flash_dfu.sh [serial_port] [firmware.bin]
# Examples:
#   ./flash_dfu.sh                          # auto-detect /dev/ttyACM*, bin/main.bin
#   ./flash_dfu.sh /dev/ttyACM0
#   ./flash_dfu.sh /dev/ttyACM0 bin/main.bin

set -euo pipefail

cd "$(dirname "$0")"

FW="${2:-bin/main.bin}"
DFU_ID="0483:df11"        # STM32 system bootloader DFU VID:PID
FLASH_ADDR="0x08000000"   # app start (alt 0 = Internal Flash)

# Pick the CDC port: explicit arg, else first /dev/ttyACM*.
PORT="${1:-}"
if [ -z "$PORT" ]; then
    PORT="$(ls /dev/ttyACM* 2>/dev/null | head -n1 || true)"
fi

[ -f "$FW" ] || { echo "error: firmware '$FW' not found (build it first)"; exit 1; }

if [ -n "$PORT" ] && [ -e "$PORT" ]; then
    echo ">> Found CDC port $PORT — requesting reboot into DFU..."
    # Method 1: data token.
    stty -F "$PORT" 921600 raw -echo 2>/dev/null || true
    printf 'DFU!' > "$PORT" 2>/dev/null || true
    sleep 0.3
    # Method 2: 1200-baud touch (in case the token path isn't wired).
    stty -F "$PORT" 1200 2>/dev/null || true
    sleep 1.5   # allow reset + re-enumeration as the ROM bootloader
else
    echo ">> No CDC port found; assuming board is already in DFU mode"
    echo "   (or enter DFU manually: hold BOOT0, tap RESET)."
fi

echo ">> Waiting for STM32 DFU device ($DFU_ID)..."
for _ in $(seq 1 20); do
    if dfu-util -l 2>/dev/null | grep -q "$DFU_ID"; then break; fi
    sleep 0.5
done

echo ">> Flashing $FW -> $FLASH_ADDR"
# :leave  => flash then jump to the app, so the board runs immediately.
dfu-util -a 0 -d "$DFU_ID" -s "${FLASH_ADDR}:leave" -D "$FW"

echo ">> Done."
