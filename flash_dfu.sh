#!/usr/bin/env bash
#
# Flash the STM32H562 over USB DFU, using the board's USB-C cable.
#
# ---------------------------------------------------------------------------
# READ THIS FIRST - why a BOOT0 tap is currently unavoidable
#
# "Buttonless" DFU works by asking the RUNNING firmware to reboot into the ROM
# DFU bootloader. That request has to reach the board over some channel. This
# firmware has no such channel yet:
#
#   * The USB CDC stack is NOT ported (see CMakeLists.txt). The H562 uses the
#     USB_DRD_FS peripheral, not the F405's Synopsys OTG_FS, so the F4 USB glue
#     in USB_DEVICE/Target/ cannot simply be retargeted - it needs rewriting.
#   * USART3 RX (PB11) is wired up in setup.c but nothing reads RDR.
#
# So with only the USB-C cable attached, the board literally cannot hear the PC,
# and no amount of scripting changes that. Until the CDC port lands, the board
# must be put into DFU by BOOT0 (or by ST-Link, handled below).
#
# THE GOOD NEWS: once it IS in DFU, the entire flash happens over USB-C alone -
# verified working on this hardware. The ROM bootloader supplies the USB device
# itself, so no firmware support is needed for the flashing half.
#
# Routes into DFU, cheapest first - this script tries all of them:
#   1. Board already in DFU        -> nothing needed but the USB-C cable
#   2. CDC port present            -> "DFU!" token / 1200-baud touch (future)
#   3. ST-Link attached            -> plant bootKey magic + reset (src/bootloader.c)
#   4. Otherwise                   -> prompt for BOOT0 and wait
# ---------------------------------------------------------------------------
#
# THIS SCRIPT IS FOR STM32H5 (H562/H563/H573) ONLY -- NOT F4. The F405 and H562
# both enumerate as 0483:df11, so the flash sector map is checked below before
# anything is written, rather than trusting VID:PID.
#
# Requirements: dfu-util. Wiring: board USB-C (PA11 = D-, PA12 = D+) -> host.
#
# Usage:
#   ./flash_dfu.sh [firmware.bin]   # default bin/main.bin
#   ./flash_dfu.sh --enter          # get into DFU and stop, do not flash
#   ./flash_dfu.sh --probe          # verify the ROM bootloader address (needs ST-Link)

set -euo pipefail

cd "$(dirname "$0")"

DFU_ID="0483:df11"        # STM32 system bootloader DFU VID:PID
CDC_ID="0483:5741"        # CDC virtual COM port (device_descriptor in usb_cdc.c)
FLASH_ADDR="0x08000000"   # app start (alt 0 = Internal Flash)
BOOTKEY_ADDR="0x2009FFE4" # .noinit.bootkey - pinned by link/STM32H562RGTX_FLASH.ld
BOOTKEY_MAGIC="0xDEADBEEF"
BOOT_ADDR="0x0BF97000"    # candidate ROM bootloader entry (see src/bootloader.h)

die() { echo "error: $*" >&2; exit 1; }

command -v dfu-util >/dev/null 2>&1 || \
    die "dfu-util not found. Install it:  sudo apt install dfu-util"

in_dfu()     { dfu-util -l 2>/dev/null | grep -q "$DFU_ID"; }
have_stlink(){ lsusb 2>/dev/null | grep -qE "0483:(3748|374b|3752|3753)"; }

find_cdc_port() {
    local candidate sysdev vid pid
    # Exact VID:PID first.
    for candidate in /dev/ttyACM*; do
        [ -e "$candidate" ] || continue
        sysdev="/sys/class/tty/$(basename "$candidate")/device/.."
        vid=$(cat "$sysdev/idVendor" 2>/dev/null || true)
        pid=$(cat "$sysdev/idProduct" 2>/dev/null || true)
        if [ "$vid:$pid" = "$CDC_ID" ]; then echo "$candidate"; return 0; fi
    done
    # Fall back to any CDC port. Needed because a board still running an older
    # build enumerates with a different PID (the id changed from 0483:5740 to
    # 0483:5741 to match python/serial_comm.py), and without this fallback the
    # script could not reach the very firmware it is meant to replace.
    for candidate in /dev/ttyACM*; do
        [ -e "$candidate" ] && { echo "$candidate"; return 0; }
    done
    return 1
}

wait_for_dfu() {   # $1 = seconds
    local deadline=$(( $(date +%s) + ${1:-10} ))
    while [ "$(date +%s)" -lt "$deadline" ]; do
        in_dfu && return 0
        sleep 0.5
    done
    return 1
}

trigger_via_cdc() {
    local port="$1"
    echo ">> Found CDC port $port - requesting reboot into DFU..."
    stty -F "$port" 115200 raw -echo 2>/dev/null || true
    printf 'DFU!' > "$port" 2>/dev/null || true
    sleep 0.3
    stty -F "$port" 1200 hupcl 2>/dev/null || true
    (exec 3<>"$port") 2>/dev/null || true
    wait_for_dfu 8
}

trigger_via_stlink() {
    command -v openocd >/dev/null 2>&1 || return 1
    echo ">> ST-Link detected - planting bootKey ($BOOTKEY_ADDR) and resetting..."
    # Reset_Handler reads this before .bss is zeroed and jumps to ROM DFU.
    # "reset run" (not "reset halt") so the ROM starts and enumerates on USB.
    openocd -f openocd.cfg -c "init" -c "halt" \
            -c "mww $BOOTKEY_ADDR $BOOTKEY_MAGIC" \
            -c "reset run" -c "shutdown" >/dev/null 2>&1 || return 1
    wait_for_dfu 10
}

prompt_for_boot0() {
    echo >&2
    echo "  The board is not in DFU mode, and there is no way to ask it remotely:" >&2
    echo "  no CDC port (USB stack not ported) and no ST-Link attached." >&2
    echo >&2
    echo "  Put it in DFU by hand - this is the only step that needs a button," >&2
    echo "  and the flash itself still goes over USB-C alone:" >&2
    echo >&2
    echo "      hold BOOT0,  tap RESET,  release BOOT0" >&2
    echo >&2
    printf "  Waiting for the board to appear in DFU mode (Ctrl-C to abort)" >&2
    while ! in_dfu; do printf "." >&2; sleep 1; done
    echo >&2
}

ensure_dfu() {
    if in_dfu; then
        echo ">> Board is already in DFU mode - flashing over USB-C only."
        return 0
    fi

    local port
    if port=$(find_cdc_port); then
        trigger_via_cdc "$port" && { echo ">> Board entered DFU via CDC."; return 0; }
        echo ">> CDC trigger did not take effect."
    fi

    if have_stlink; then
        trigger_via_stlink && { echo ">> Board entered DFU via ST-Link."; return 0; }
        echo ">> ST-Link trigger did not take effect."
        echo "   (Is $BOOT_ADDR right for this part? Check with: $0 --probe)"
    fi

    prompt_for_boot0
    echo ">> DFU device found."
}

verify_is_h5() {
    local list
    list="$(dfu-util -l 2>/dev/null || true)"
    grep -q "@Internal Flash" <<<"$list" || {
        echo "$list" >&2
        die "DFU device found but its flash descriptor was not readable."
    }
    # F4 ROM reports 12 mixed sectors (16/64/128 KB); H5 reports a uniform 8 KB
    # map across 1 MB. Both enumerate as 0483:df11, so check the map, not the ID.
    if grep -qE '16\*016Kg|64\*128Kg|_16Kg' <<<"$list"; then
        echo "$list" >&2
        die "this looks like an STM32F4 DFU device, not an STM32H5. Wrong board."
    fi
    echo ">> Confirmed STM32H5-style DFU target."
}

case "${1:-}" in
    --probe)
        have_stlink || die "--probe needs an ST-Link (it reads the ROM over SWD)."
        echo ">> Reading the ROM vector table at $BOOT_ADDR..."
        echo "   Expect word 0 = SRAM address (0x200xxxxx), word 1 = 0x0BFxxxxx odd."
        echo "   0xFFFFFFFF or 0x00000000 means SYSTEM_BOOTLOADER_ADDR is wrong"
        echo "   in src/bootloader.h."
        openocd -f openocd.cfg -c "init" -c "halt" \
                -c "mdw $BOOT_ADDR 2" -c "resume" -c "shutdown"
        exit 0
        ;;
    --enter)
        ensure_dfu
        verify_is_h5
        echo ">> Board is in DFU mode and ready."
        exit 0
        ;;
    -h|--help)
        sed -n '2,42p' "$0"
        exit 0
        ;;
esac

FW="${1:-bin/main.bin}"
[ -f "$FW" ] || die "firmware '$FW' not found (build it first: cd build && make)"

ensure_dfu
verify_is_h5

echo ">> Flashing $FW -> $FLASH_ADDR"
# :leave => flash, then jump straight to the app.
#
# dfu-util almost always exits non-zero here with "Error during download
# get_status". That is NOT a failure: ":leave" makes the board reset the instant
# the download completes, so it is already gone when dfu-util sends its final
# GET_STATUS poll. ("Invalid DFU suffix signature" is likewise expected - raw
# .bin files carry no DFU suffix.) Judge success by the output, not the code.
set +e
DFU_OUT="$(dfu-util -a 0 -d "$DFU_ID" -s "${FLASH_ADDR}:leave" -D "$FW" 2>&1)"
DFU_RC=$?
set -e

echo "$DFU_OUT"

grep -q "File downloaded successfully" <<<"$DFU_OUT" || {
    echo >&2
    die "download did not complete (dfu-util exit $DFU_RC)."
}

# Success check: the DFU device must GO AWAY, which proves ":leave" took effect
# and the board reset into the application.
#
# Deliberately NOT checking for the board to re-appear as a CDC port - this
# firmware has no USB stack, so it never will. An earlier version of this script
# required that and therefore reported failure after every successful flash.
echo ">> Download OK - confirming the board left DFU..."
for _ in $(seq 1 10); do
    if ! in_dfu; then
        echo ">> Board left DFU mode - new firmware is running."
        echo ">> Done."
        exit 0
    fi
    sleep 0.5
done

echo >&2
echo "warning: flash reported success but the board is still in DFU mode." >&2
echo "         The write itself succeeded. Power-cycle it to run the new image." >&2
exit 1
