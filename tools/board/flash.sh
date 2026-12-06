#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Build the board firmware with the pinned toolchain and program it into the
# NUCLEO-G431KB through its ST-LINK: program, verify, reset. No CubeIDE and no
# button.
#
# Usage: tools/board/flash.sh [demo|demo-claim|demo-crane|propulsion|pms|echo|wirecheck|ecu|ecu-claim|ecu-fixedfuel|demo-hangtest]
#                             [--no-build] [--serial SERIAL]
#   demo        the reference controller (default)
#   demo-claim  the reference controller claiming its address (J1939-81), for
#               the two-engine machines (bench.sh --machine twin)
#   demo-crane  the same in crane mode: the Level 1 board of the two-board
#               bench (hilrun.py --machine crane --l1-serial; v1.0)
#   propulsion  the reference propulsion controller, for the machine vessel
#               (bench.sh --machine vessel; v0.6)
#   pms         the reference power management system, for the machine power
#               (bench.sh --machine power; v0.7)
#   echo        the round-trip echo for tools/can_rtt.py
#   wirecheck   the Level 2 harness check (tools/board/wirecheck.py)
#   ecu         the Level 2 reference engine ECU
#   ecu-claim   the same ECU claiming its address (J1939-81), for the machine
#               crane (hilrun.py --machine crane; v0.9)
#   ecu-fixedfuel  test build only: the ECU with its injector width fixed at
#               20 % fuel (tools/board/ecucheck.py). Program ecu afterwards.
#   demo-hangtest  test build only: the demo plus an intentional hang on the
#               bench's test frame (tools/board/watchdog_check.sh). Never leave
#               it on the board: program demo afterwards.
#   --no-build  program what is already in build-stm32g4/
#   --serial    the board's ST-LINK serial number (or OC_STLINK_SERIAL). Needed
#               when two ST-LINKs are connected: then it refuses to guess (F-105)
#
# Exit 0 programmed and verified, 1 build or programming failed, 2 usage or a
# missing tool (run tools/board/setup.sh).
set -euo pipefail
source "$(dirname "$0")/common.sh"

app=demo
build=1
while [[ $# -gt 0 ]]; do
    case $1 in
        demo|demo-claim|demo-crane|propulsion|pms|echo|wirecheck|ecu|ecu-claim|ecu-fixedfuel|demo-hangtest)  app=$1; shift ;;
        --no-build) build=0; shift ;;
        --serial)   OC_STLINK_SERIAL=$2; shift 2 ;;
        -h|--help)  sed -n '4,25p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        *)          echo "flash.sh: unknown argument '$1'" >&2; exit 2 ;;
    esac
done

oc_need openocd
oc_select_stlink # F-105: which board, before anything is built or programmed
elf=$OC_FW_BUILD/oc-stm32g4-$app.elf

if [[ $build == 1 ]]; then
    oc_need cmake
    oc_use_toolchain
    echo "== build ($(arm-none-eabi-gcc -dumpversion))"
    cmake -S "$OC_ROOT/platforms/stm32g4" -B "$OC_FW_BUILD" \
        -DCMAKE_TOOLCHAIN_FILE="$OC_ROOT/cmake/arm-none-eabi.cmake" -DOC_WERROR=ON >/dev/null || exit 1
    cmake --build "$OC_FW_BUILD" --target "oc-stm32g4-$app" || exit 1
fi
[[ -f $elf ]] || { echo "flash.sh: $elf not found; build it first" >&2; exit 2; }

echo "== program $elf into the board with ST-LINK $OC_STLINK_SERIAL"
"${OC_OPENOCD[@]}" -c "program {$elf} verify reset exit" || exit 1
echo "flash.sh: $app programmed, verified and running"
