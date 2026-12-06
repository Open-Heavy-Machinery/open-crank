# SPDX-License-Identifier: Apache-2.0
# Shared by the board scripts (sourced, not run).

OC_ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
OC_FW_BUILD=${OC_FW_BUILD:-$OC_ROOT/build-stm32g4}

# OpenOCD for the NUCLEO-G431KB's on-board ST-LINK. The reset is a system reset
# requested over SWD: no button, no NRST wire.
OC_OPENOCD=(openocd -f interface/stlink.cfg -f target/stm32g4x.cfg)

oc_need() {
    command -v "$1" >/dev/null 2>&1 || {
        echo "$(basename "$0"): '$1' not found; run tools/board/setup.sh" >&2
        exit 2
    }
}

# Puts the pinned Arm toolchain first on PATH.
oc_use_toolchain() {
    local bin
    bin=$("$OC_ROOT/tools/board/arm_toolchain.sh" --check) || exit 2
    PATH="$bin:$PATH"
    export PATH
}

# ---- Which board (v1.0, F-105) ----------------------------------------------
# The bench may hold two NUCLEO-G431KBs, the same part (DEV_ID 0x468): only the
# ST-LINK's serial number tells them apart. Every board tool programs, resets,
# reads and listens to one board, named by OC_STLINK_SERIAL (or the tool's
# --serial). With one ST-LINK connected it is that one; with two and none
# named, the tool refuses to run rather than guess.
OC_SYSFS_USB=${OC_SYSFS_USB:-/sys/bus/usb/devices} # a test points it at a fake tree

# Prints the serial of every ST-LINK connected, one per line.
oc_stlink_serials() {
    local d
    for d in "$OC_SYSFS_USB"/*; do
        [[ -f $d/idVendor && -f $d/idProduct && -f $d/serial ]] || continue
        [[ $(<"$d/idVendor") == 0483 ]] || continue
        case $(<"$d/idProduct") in
            3748|374b|374d|374e|374f|3752|3753|3754|3757) cat "$d/serial" ;; # ST-LINK/V2, V2-1, V3
        esac
    done | sort -u
}

# Sets OC_STLINK_SERIAL (exported, for the tools this one calls) and
# OC_OPENOCD for that board, or exits 2 with the reason.
oc_select_stlink() {
    local serials count
    serials=$(oc_stlink_serials)
    count=$(grep -c . <<<"$serials" || true)
    if [[ -n ${OC_STLINK_SERIAL:-} ]]; then
        if ! grep -qx -- "$OC_STLINK_SERIAL" <<<"$serials"; then
            echo "$(basename "$0"): no ST-LINK with serial $OC_STLINK_SERIAL; connected: ${serials//$'\n'/ }" >&2
            exit 2
        fi
    elif ((count == 0)); then
        echo "$(basename "$0"): no ST-LINK connected" >&2
        exit 2
    elif ((count > 1)); then
        echo "$(basename "$0"): $count ST-LINKs connected (${serials//$'\n'/, }); name the board with" \
            "OC_STLINK_SERIAL=<serial> or --serial <serial> (F-105)" >&2
        exit 2
    else
        OC_STLINK_SERIAL=$serials
    fi
    export OC_STLINK_SERIAL
    OC_OPENOCD=(openocd -f interface/stlink.cfg -c "hla_serial $OC_STLINK_SERIAL" -f target/stm32g4x.cfg)
}

# The board's virtual COM port, by its serial.
oc_stlink_vcp() {
    local p
    for p in /dev/serial/by-id/*STLINK*_"$OC_STLINK_SERIAL"-if02; do
        [[ -e $p ]] && { echo "$p"; return 0; }
    done
    return 1
}
