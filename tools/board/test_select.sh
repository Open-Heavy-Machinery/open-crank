#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Which board (v1.0, F-105), without a board: common.sh's oc_select_stlink and
# stlink.py's select() against a fake /sys/bus/usb/devices (OC_SYSFS_USB) with
# none, one and two ST-LINKs, and a USB device that is not one. Run by CTest
# (board_select). Exit 0 every case as expected, 1 otherwise.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
fake=$(mktemp -d)
trap 'rm -rf "$fake"' EXIT
export OC_SYSFS_USB=$fake
dev() { mkdir -p "$fake/$1"; echo "$2" >"$fake/$1/idVendor"; echo "$3" >"$fake/$1/idProduct"; echo "$4" >"$fake/$1/serial"; }
L1=001E003A3335510433383531
L2=0025001C3335510633383531
fail=0

# case <what> <expected exit> <expected serial or -> [OC_STLINK_SERIAL]
case_() {
    local what=$1 want_rc=$2 want=$3 named=${4:-} out rc py pyrc
    out=$(OC_STLINK_SERIAL=$named bash -c 'source "$1/common.sh"; oc_select_stlink; echo "$OC_STLINK_SERIAL"; echo "${OC_OPENOCD[*]}"' _ "$HERE" 2>&1)
    rc=$?
    py=$(cd "$HERE" && python3 -B -c 'import sys, stlink; print(stlink.select(sys.argv[1] or None))' "$named" 2>&1)
    pyrc=$?
    local ok=1
    [[ $rc == "$want_rc" ]] || ok=0
    [[ $want_rc == 0 && $(head -1 <<<"$out") != "$want" ]] && ok=0
    [[ $want_rc == 0 && $out != *"hla_serial $want"* ]] && ok=0
    [[ $want_rc == 0 && $py != "$want" ]] && ok=0
    [[ $want_rc != 0 && $pyrc == 0 ]] && ok=0
    if ((ok)); then echo "PASS  $what"; else
        echo "FAIL  $what: common.sh exit $rc: $out | stlink.py exit $pyrc: $py"; fail=1; fi
}

case_ "no ST-LINK: refused" 2 -
dev 1-1 0483 374b "$L2"
dev 1-2 1a86 7523 NOTANSTLINK   # a USB-serial adapter
case_ "one ST-LINK: that one" 0 "$L2"
case_ "one ST-LINK, named: that one" 0 "$L2" "$L2"
case_ "one ST-LINK, another named: refused" 2 - "$L1"
dev 3-5.3.2 0483 374b "$L1"
case_ "two ST-LINKs, none named: refused" 2 -
case_ "two ST-LINKs, L1 named: L1" 0 "$L1" "$L1"
case_ "two ST-LINKs, L2 named: L2" 0 "$L2" "$L2"
exit $fail
