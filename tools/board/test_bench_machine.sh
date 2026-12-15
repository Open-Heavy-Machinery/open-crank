#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# bench.sh refuses the crane (F-169), without a board: --machine crane and
# crane_mj exit 2 before the first step, name the tools that do run them
# (tools/board/hilrun.py --mc-board; open-crane's tools/board_cosim.sh), create
# no run directory, and call none of the tools that build or program a board:
# fakes of them on PATH record any call. Run by CTest (bench_machine).
# Exit 0 every case as expected, 1 otherwise.
set -uo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/bin"
for t in openocd cmake arm-none-eabi-gcc arm-none-eabi-nm st-flash STM32_Programmer_CLI \
         slcand ip candump cansend python3; do
    printf '#!/bin/sh\necho "%s $*" >>"%s/calls"\nexit 1\n' "$t" "$tmp" >"$tmp/bin/$t"
    chmod +x "$tmp/bin/$t"
done
fail=0

# case <what> <must appear in stderr>... -- <bench.sh arguments>...
case_() {
    local what=$1 out rc ok=1 want=()
    shift
    while [[ $1 != -- ]]; do want+=("$1"); shift; done
    shift
    rm -f "$tmp/calls"
    out=$(PATH="$tmp/bin:$PATH" bash "$HERE/bench.sh" --out "$tmp/run" "$@" 2>&1)
    rc=$?
    [[ $rc == 2 ]] || ok=0
    for w in "${want[@]}"; do [[ $out == *"$w"* ]] || ok=0; done
    [[ $out != *"== 1/5"* ]] || ok=0          # no step started
    [[ ! -e $tmp/run ]] || ok=0               # no run directory
    [[ ! -s $tmp/calls ]] || ok=0             # nothing built, programmed or sent
    if ((ok)); then echo "PASS  $what"; else
        echo "FAIL  $what: exit $rc; calls: $(cat "$tmp/calls" 2>/dev/null); output:"
        sed 's/^/      /' <<<"$out"
        fail=1
    fi
}

nothing="nothing was built or programmed"
case_ "crane: refused, names hilrun.py --mc-board" \
    "--machine crane is not run by bench.sh" "$nothing" "tools/board/hilrun.py --mc-board --machine crane" \
    -- --machine crane
case_ "crane with a scenario: refused before the scenario is looked up" \
    "--machine crane is not run by bench.sh" "$nothing" "hilrun.py --mc-board" \
    -- --machine crane hoist_step_heavy
case_ "crane_mj: refused, names board_cosim.sh and flash.sh demo-crane" \
    "--machine crane_mj is not run by bench.sh" "$nothing" "tools/board_cosim.sh" \
    "flash.sh demo-crane" "hilrun.py --mc-board --machine crane" \
    -- --machine crane_mj
case_ "crane_mj, options after the machine: still refused" \
    "--machine crane_mj is not run by bench.sh" "$nothing" \
    -- --machine crane_mj --iface vcan0 --no-rtt
exit $fail
