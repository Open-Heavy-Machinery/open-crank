#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The standard bench check: is this physical setup right, and does the
# reference controller run on it as on the reference bench? One command, no
# CubeIDE, no button. It is also the easiest way to watch the demo run.
#
#   1. setup.sh --check: tools, toolchain and permissions are in place
#   2. builds the host tools and both firmwares from this commit
#   3. programs the echo firmware and measures the bus round trip
#      (tools/can_rtt.py): wiring, termination, adapter and bit rate
#   4. programs the reference controller (program + verify: the board runs
#      exactly this build), then for every acceptance scenario: resets the
#      board, waits until it sends TSC1 (alive; a fresh reset starts the
#      controller in WAIT_ENGINE, not in FAULT), runs open-crank-accept,
#      then reads the worst observed mc_step (mc_step_cycles_max, DWT cycles;
#      pc_step_cycles_max for the propulsion controller) from the running
#      board with OpenOCD, without halting the core
#   5. writes report.md: the setup, the commit, the round trip, every verdict
#      and every reaction time against the reference bench
#      (tools/board/bench_reference.csv), and the worst observed mc_step per
#      scenario (a measurement, not a criterion of BENCH OK)
#
# Usage: tools/board/bench.sh [--iface can0] [--out DIR] [--rtt-count N] [--no-rtt] [--include-serials]
#                             [--machine NAME] [SCENARIO...]
#   --iface       SocketCAN interface of the USB-CAN adapter (default can0)
#   --out         run directory (default bench-<date>-<time>/ at the top of the repository)
#   --rtt-count   round-trip requests (default 1000, at 100 per second)
#   --no-rtt      skip the round trip
#   --include-serials
#                 record the serial numbers of the ST-LINK and the USB-CAN adapter
#                 in meta.txt and report.md. By default they are written as <serial>,
#                 so a report can be shared as it is.
#   --serial      the board's ST-LINK serial (or OC_STLINK_SERIAL); needed with two
#                 ST-LINKs connected, else the bench refuses to run (F-105)
#   --machine     the simulated machine (default single). Another machine (twin, mixed,
#                 twin_conflict_a_wins, twin_conflict_b_wins; v0.5) runs its scenarios in
#                 scenarios/<machine>/ with the controller that claims its address
#                 (oc-stm32g4-demo-claim); they are reported as <machine>/<name>, which
#                 have no reference reactions yet. vessel (v0.6) runs scenarios/vessel/
#                 with the reference propulsion controller (oc-stm32g4-propulsion),
#                 reported as vessel/<name>, and reads its pc_step instead. power (v0.7)
#                 runs scenarios/power/ with the reference PMS (oc-stm32g4-pms), reported
#                 as power/<name>: it reads its pms_step and its transmit and receive
#                 counters, and measures the bus load of every scenario from a candump
#                 log (tools/board/busload.py). It needs the interface's transmit queue
#                 at 32 frames or more: the bench sends up to 17 frames in one step.
#                 crane and crane_mj are refused (exit 2) before anything is built or
#                 programmed: crane runs in tools/board/hilrun.py --mc-board --machine
#                 crane, crane_mj in open-crane's tools/board_cosim.sh
#   SCENARIO      names under scenarios/, or scenarios/<machine>/ with --machine
#                 (default: every scenario with an .accept.csv there)
#
# Exit 0 bench OK, 1 the bench does not match the reference, 2 usage or setup.
set -euo pipefail
source "$(dirname "$0")/common.sh"

iface=can0
out=""
rtt_count=1000
rtt=1
serials=0
machine=single
scenarios=()
while [[ $# -gt 0 ]]; do
    case $1 in
        --iface)     iface=$2; shift 2 ;;
        --out)       out=$2; shift 2 ;;
        --rtt-count) rtt_count=$2; shift 2 ;;
        --no-rtt)    rtt=0; shift ;;
        --include-serials) serials=1; shift ;;
        --machine)   machine=$2; shift 2 ;;
        --serial)    OC_STLINK_SERIAL=$2; shift 2 ;;
        -h|--help)   sed -n '4,54p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
        -*)          echo "bench.sh: unknown option '$1'" >&2; exit 2 ;;
        *)           scenarios+=("$1"); shift ;;
    esac
done
# The crane (v0.9) and the crane on MuJoCo (v1.1) are not run here (F-169): their controller is
# oc-stm32g4-demo-crane, and their scenarios need a plant this script does not start. Refuse
# them before anything is built or programmed, and name the tools that do run them.
case $machine in
    crane)
        cat >&2 <<'EOF'
bench.sh: --machine crane is not run by bench.sh; nothing was built or programmed.
  The crane on the board runs in the closed loop of tools/board/hilrun.py, with the
  Level 1 board as its controller (oc-stm32g4-demo-crane, programmed by hilrun.py):
    tools/board/hilrun.py --mc-board --machine crane --l1-serial <L1> --l2-serial <L2> ...
  (platforms/stm32g4/README.md, "Two boards on one bench").
EOF
        exit 2 ;;
    crane_mj)
        cat >&2 <<'EOF'
bench.sh: --machine crane_mj is not run by bench.sh; nothing was built or programmed.
  The crane on MuJoCo runs against the Level 1 board with open-crane's tools/board_cosim.sh,
  after tools/board/flash.sh demo-crane --serial <L1>:
    <open-crane>/tools/board_cosim.sh <open-crank> <build> <L1> <out> <scenario>...
  For the crane's own scenarios on the board: tools/board/hilrun.py --mc-board --machine crane.
EOF
        exit 2 ;;
esac
# single: the reference firmware, scenarios/<name>. Another machine: the
# firmware that claims its address, scenarios/<machine>/<name>, reported as
# <machine>/<name>. Alive: the pump command (0x0CFF2127), which the claiming
# controller sends 250 ms after its claim even without an engine; TSC1
# (0x0C000027) for the reference firmware, as before. The vessel (v0.6): the
# propulsion controller, alive by its OC_ME_TELEGRAPH (0x0CFF3027, every
# 100 ms from the start), and its worst pc_step instead of mc_step.
step_fn=mc_step
if [[ $machine == single ]]; then
    prefix=""
    app=demo
    alive_id=0C000027
    alive_what=TSC1
    machine_args=()
elif [[ $machine == vessel ]]; then
    prefix="vessel/"
    app=propulsion
    alive_id=0CFF3027
    alive_what=OC_ME_TELEGRAPH
    step_fn=pc_step
    machine_args=(--machine vessel)
elif [[ $machine == power ]]; then
    prefix="power/"
    app=pms
    alive_id=0C000027 # TSC1 to set 1, from the first step
    alive_what="TSC1 to set 1"
    step_fn=pms_step
    machine_args=(--machine power)
else
    prefix="$machine/"
    app=demo-claim
    alive_id=0CFF2127
    alive_what=OC_PUMP_CMD
    machine_args=(--machine "$machine")
fi
if [[ ${#scenarios[@]} -eq 0 ]]; then
    for f in "$OC_ROOT"/scenarios/"$prefix"*.accept.csv; do
        scenarios+=("$prefix$(basename "$f" .accept.csv)")
    done
else
    for i in "${!scenarios[@]}"; do
        scenarios[$i]="$prefix${scenarios[$i]}"
    done
fi
for s in "${scenarios[@]}"; do
    [[ -f $OC_ROOT/scenarios/$s.csv ]] || { echo "bench.sh: no scenario scenarios/$s.csv" >&2; exit 2; }
done
out=${out:-$OC_ROOT/bench-$(date +%Y%m%d-%H%M%S)}

step() { printf '\n\033[1m== %s\033[0m\n' "$*"; }

step "1/5 setup"
"$OC_ROOT/tools/board/setup.sh" --check >/dev/null || {
    "$OC_ROOT/tools/board/setup.sh" --check | grep -E 'MISSING' || true
    echo "bench.sh: the PC is not ready; run tools/board/setup.sh" >&2
    exit 2
}
if ! ip link show "$iface" 2>/dev/null | grep -q 'state UP\|,UP'; then
    echo "bench.sh: CAN interface $iface is not up. With a CANable-class adapter (slcan, 250 kbit/s):" >&2
    for p in /dev/serial/by-id/*; do
        [[ -e $p && $p != *STLINK* && $p != *STMicro* ]] && echo "  sudo slcand -o -c -s5 $p $iface && sudo ip link set $iface up txqueuelen 64" >&2
    done
    exit 2
fi
oc_select_stlink # F-105: the board, by its ST-LINK serial
echo "PC ready; $iface is up; the board is ST-LINK $(if [[ $serials == 1 ]]; then echo "$OC_STLINK_SERIAL"; else echo "<serial>"; fi)"
if [[ $machine == power ]]; then
    # The bench sends up to 17 frames in one step (four engines and the switchboard); a shorter queue
    # loses the rest at the source, which the PMS would see as frames lost on the bus.
    qlen=$(cat "/sys/class/net/$iface/tx_queue_len" 2>/dev/null || echo 0)
    if ((qlen < 32)); then
        echo "bench.sh: $iface's transmit queue is $qlen frames; power needs 32 or more:" >&2
        echo "  sudo ip link set $iface txqueuelen 64" >&2
        exit 2
    fi
fi

step "2/5 build (host tools and firmware, this commit)"
oc_use_toolchain
cmake -S "$OC_ROOT" -B "$OC_ROOT/build" >/dev/null
cmake --build "$OC_ROOT/build" --target open-crank-accept >/dev/null
cmake -S "$OC_ROOT/platforms/stm32g4" -B "$OC_FW_BUILD" \
    -DCMAKE_TOOLCHAIN_FILE="$OC_ROOT/cmake/arm-none-eabi.cmake" -DOC_WERROR=ON >/dev/null
cmake --build "$OC_FW_BUILD" >/dev/null
mkdir -p "$out"
[[ -n $prefix ]] && mkdir -p "$out/$prefix"
demo_elf=$OC_FW_BUILD/oc-stm32g4-$app.elf
# Where the firmware keeps its worst observed step (mc_step or pc_step), in the ELF that is programmed.
mc_step_addr=$(arm-none-eabi-nm "$demo_elf" | awk -v s="${step_fn}_cycles_max" '$3 == s { print $1 }')
[[ -n $mc_step_addr ]] || { echo "bench.sh: ${step_fn}_cycles_max not found in $demo_elf" >&2; exit 2; }
commit=$(git -C "$OC_ROOT" rev-parse --short HEAD 2>/dev/null || echo unknown)
git -C "$OC_ROOT" diff --quiet HEAD -- 2>/dev/null || commit="$commit (with local changes)"
# A /dev/serial/by-id name ends in _<serial>-ifNN; mask the serial unless --include-serials.
mask() { if [[ $serials == 1 ]]; then cat; else sed -E 's/_[^_]+(-if[0-9]+)$/_<serial>\1/'; fi; }
by_id() { for p in /dev/serial/by-id/*"$1"*; do [[ -e $p ]] && basename "$p"; done | head -1 | mask; }
{
    echo "date=$(date '+%Y-%m-%d %H:%M:%S %z')"
    echo "commit=$commit"
    echo "firmware=oc-stm32g4-$app.elf $(sha256sum "$demo_elf" | cut -c1-16)…"
    echo "machine=$machine"
    echo "toolchain=$(arm-none-eabi-gcc --version | head -1)"
    echo "openocd=$(openocd --version 2>&1 | head -1)"
    echo "stlink=$(basename "$(oc_stlink_vcp)" 2>/dev/null | mask || echo '?')"
    echo "adapter=$(for p in /dev/serial/by-id/*; do [[ -e $p && $p != *STLINK* ]] && basename "$p"; done | head -1 | mask)"
    echo "iface=$iface"
} > "$out/meta.txt"
echo "commit $commit; results in $out"

if [[ $rtt == 1 ]]; then
    step "3/5 bus round trip (echo firmware, $rtt_count requests)"
    "$OC_ROOT/tools/board/flash.sh" echo --no-build >"$out/flash-echo.log" 2>&1 || {
        echo "bench.sh: programming the echo failed; see $out/flash-echo.log" >&2; exit 1; }
    sleep 0.3
    python3 "$OC_ROOT/tools/can_rtt.py" "$iface" --count "$rtt_count" --csv "$out/rtt.csv" | tee "$out/rtt.txt" || true
else
    step "3/5 bus round trip: skipped"
fi

# The firmware's mc_step_cycles_max (pc_step_cycles_max), read while the core runs: OpenOCD's init does
# not halt it, and mdw goes through the ST-LINK's AHB access port. Halting would
# change the timing being measured. Prints the value in cycles, or "unavailable".
read_mc_step() {
    local word
    word=$("${OC_OPENOCD[@]}" -c "init" -c "mdw 0x$mc_step_addr" -c "shutdown" 2>&1 |
        awk -v a="0x$mc_step_addr:" 'tolower($1) == a { print $2 }')
    if [[ $word =~ ^[0-9a-fA-F]{8}$ ]]; then
        echo "${step_fn}_cycles_max=$((16#$word))"
    else
        echo "${step_fn}_cycles_max=unavailable"
    fi
}

# The PMS's transmit queue and receive FIFO counters (pms/main.c), read the same way.
read_pms_counters() {
    local sym addr word
    for sym in tx_queue_max tx_dropped rx_fifo_lost; do
        addr=$(arm-none-eabi-nm "$demo_elf" | awk -v s="$sym" '$3 == s { print $1 }')
        word=$("${OC_OPENOCD[@]}" -c "init" -c "mdw 0x$addr" -c "shutdown" 2>&1 |
            awk -v a="0x$addr:" 'tolower($1) == a { print $2 }')
        if [[ $word =~ ^[0-9a-fA-F]{8}$ ]]; then
            echo "$sym=$((16#$word))"
        else
            echo "$sym=unavailable"
        fi
    done
}

step "4/5 reference controller, ${#scenarios[@]} scenarios (watch the bus: candump $iface)"
"$OC_ROOT/tools/board/flash.sh" "$app" --no-build >"$out/flash-demo.log" 2>&1 || {
    echo "bench.sh: programming the demo failed; see $out/flash-demo.log" >&2; exit 1; }
i=0
for s in "${scenarios[@]}"; do
    i=$((i + 1))
    # Progress: which scenario, of how many, and how long it plays (its end event).
    dur=$(awk -F, '$2 == "end" { print $1 }' "$OC_ROOT/scenarios/$s.csv")
    printf '\n-- %s (%d of %d, %s s)\n' "$s" "$i" "${#scenarios[@]}" "${dur:-?}"
    "$OC_ROOT/tools/board/reset.sh" >/dev/null || { echo "bench: reset failed" > "$out/$s.txt"; continue; }
    # Alive: the controller sends TSC1 (or, claiming, its pump command) every 10 ms.
    if ! timeout 2 candump -n 1 "$iface,$alive_id:1FFFFFFF" >/dev/null 2>&1; then
        echo "bench: no $alive_what from the board within 2 s of the reset" | tee "$out/$s.txt"
        continue
    fi
    candump_pid=""
    if [[ $machine == power ]]; then
        candump -L "$iface" >"$out/$s.candump.log" &
        candump_pid=$!
    fi
    "$OC_ROOT/build/open-crank-accept" "$iface" "$OC_ROOT/scenarios/$s.csv" "${machine_args[@]}" --trace "$out/$s.csv" \
        --verdicts "$out/$s.verdicts.csv" \
        | tee "$out/$s.txt" || true
    # Before the next reset, which clears it.
    read_mc_step | tee "$out/$s.$step_fn.txt"
    if [[ -n $candump_pid ]]; then
        kill "$candump_pid" 2>/dev/null || true
        wait "$candump_pid" 2>/dev/null || true
        read_pms_counters | tee -a "$out/$s.$step_fn.txt"
        # The first second left out: the bench starts sending only when the run starts.
        python3 "$OC_ROOT/tools/board/busload.py" "$out/$s.candump.log" --skip-s 1 \
            --json "$out/$s.busload.json" | tee "$out/$s.busload.txt" | head -2 || true
    fi
done

step "5/5 report"
scen_list=$(IFS=,; echo "${scenarios[*]}")
set +e
python3 "$OC_ROOT/tools/board/bench_report.py" "$out" \
    --reference "$OC_ROOT/tools/board/bench_reference.csv" --scenarios "$scen_list"
status=$?
set -e
echo
echo "bench.sh: report in $out/report.md; traces in $out/*.csv (open them in open-rig)"
exit $status
