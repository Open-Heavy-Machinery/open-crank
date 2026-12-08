#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Free operation on a virtual CAN bus (v1.2, ROADMAP exit criteria 1 and 2):
# scenarios/crane_mj/free_operation.csv with open-crank-accept --cab, the
# reference controller (open-crank-mc --claim --crane) as its own process, and
# tools/scripted_cab.py as the cab.
#
#   1. with a cab: its levers drive the controller's spools, the bench sends no
#      levers and no OC_OPERATOR, silence brings every spool to 0; the run,
#      stopped with Ctrl+C (SIGINT), passes every criterion and writes them;
#   2. without a cab (nobody at the cab's address): every spool stays at 0 and
#      the run passes;
#   3. --cab refused where it cannot be, and Ctrl+C without --cab still gives
#      no verdict.
#
# Usage: tools/free_vcan_check.sh <build dir> <can interface> [<machine> [<peer command>]]
#   machine: crane (default) or crane_mj, which needs its peer's command, such as
#   "python3 -I tools/cosim/crane_kinematic_peer.py" or open-crane's ohm_cosim.py.
#   Without sudo: unshare -rn sh -c 'ip link add vcan0 type vcan && ip link set up vcan0 &&
#   tools/free_vcan_check.sh build vcan0'
set -uo pipefail
BUILD=$1
IF=$2
MACHINE=${3:-crane}
PEER=${4:-}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
SCEN=$ROOT/scenarios/crane_mj/free_operation.csv
CAB=0x80
CAB_SECONDS=17
W=$(mktemp -d)
pids=()
cleanup() {
    for p in "${pids[@]}"; do kill "$p" 2>/dev/null; done
    rm -rf "$W"
}
trap cleanup EXIT
fails=0
ok() { echo "PASS  $1"; }
bad() { echo "FAIL  $1"; fails=$((fails + 1)); }
peer_args=()
if [[ -n $PEER ]]; then
    peer_args=(--peer "$PEER")
fi
n_criteria=$(grep -c '^[A-Z][A-Z0-9]*,' "${SCEN%.csv}.accept.csv")

# run <name> <cab seconds, or listen seconds> <cab args...>: the controller, the runner and the cab or a listener;
# Ctrl+C to the runner once the cab is done. Leaves the runner's exit status in $W/<name>.rc.
run() {
    local name=$1 seconds=$2
    shift 2
    "$BUILD/open-crank-mc" "$IF" --claim --crane >"$W/$name.mc.log" 2>&1 &
    local mc=$!
    pids+=("$mc")
    sleep 0.2
    "$BUILD/open-crank-accept" "$IF" "$SCEN" --machine "$MACHINE" "${peer_args[@]}" --cab "$CAB" \
        --verdicts "$W/$name.verdicts.csv" >"$W/$name.out" 2>"$W/$name.err" &
    local acc=$!
    pids+=("$acc")
    python3 -I "$ROOT/tools/scripted_cab.py" "$IF" --seconds "$seconds" "$@" >"$W/$name.cab" 2>&1
    echo $? >"$W/$name.cabrc"
    kill -INT "$acc"
    wait "$acc"
    echo $? >"$W/$name.rc"
    kill "$mc" 2>/dev/null
    wait "$mc" 2>/dev/null
}

# grade <name> <what>: the runner's verdict after Ctrl+C, and the cab's checks.
grade() {
    local name=$1 what=$2
    sed 's/^/      cab: /' "$W/$name.cab"
    if [[ $(cat "$W/$name.cabrc") -eq 0 ]]; then
        ok "$what: the cab's checks"
    else
        bad "$what: the cab's checks"
    fi
    local rc
    rc=$(cat "$W/$name.rc")
    if [[ $rc -eq 0 ]] && grep -q "stopped by Ctrl+C at" "$W/$name.out" &&
        grep -q "PASS ($n_criteria of $n_criteria criteria)" "$W/$name.out"; then
        ok "$what: stopped with Ctrl+C, $(grep -o 'stopped by Ctrl+C at [0-9.]* s' "$W/$name.out"), every criterion passes ($n_criteria)"
    else
        bad "$what: the runner exited $rc"
        sed 's/^/      /' "$W/$name.out" "$W/$name.err"
    fi
    if [[ -s $W/$name.verdicts.csv ]] && [[ $(grep -c ',PASS,ok,' "$W/$name.verdicts.csv") -eq $n_criteria ]]; then
        ok "$what: the verdicts written, $n_criteria rows ok"
    else
        bad "$what: the verdicts file"
        cat "$W/$name.verdicts.csv" 2>/dev/null | sed 's/^/      /'
    fi
}

echo "== free operation on $IF, machine $MACHINE${PEER:+, peer: $PEER}"
run cab "$CAB_SECONDS" --cab "$CAB"
grade cab "with a cab at $CAB"
run nocab 8
grade nocab "without a cab"

# expect <name> <exit status> <text in stderr> <command...>
expect() {
    local name=$1 want=$2 text=$3
    shift 3
    "$@" >"$W/x.out" 2>"$W/x.err"
    local rc=$?
    if [[ $rc -eq $want ]] && grep -q -- "$text" "$W/x.err"; then
        ok "$name: exit $rc, '$text'"
    else
        bad "$name: exit $rc, expected $want and '$text'"
        sed 's/^/      /' "$W/x.err"
    fi
}
expect "--cab on a machine without a crane" 2 "is for a machine with a crane" \
    "$BUILD/open-crank-accept" "$IF" "$ROOT/scenarios/hoist_step.csv" --cab "$CAB"
expect "--cab at the bench's address" 2 "the bench's address" \
    "$BUILD/open-crank-accept" "$IF" "$SCEN" --machine "$MACHINE" "${peer_args[@]}" --cab 0xFC
expect "--cab at the device under test's address" 2 "the device under test's address" \
    "$BUILD/open-crank-accept" "$IF" "$SCEN" --machine "$MACHINE" "${peer_args[@]}" --cab 0x27
expect "--cab at engine A's address" 2 "an engine's address" \
    "$BUILD/open-crank-accept" "$IF" "$SCEN" --machine "$MACHINE" "${peer_args[@]}" --cab 0x00
expect "open-crank-sil: --cab on a machine without a crane" 2 "is for a machine with a crane" \
    "$BUILD/open-crank-sil" "$IF" "$ROOT/scenarios/hoist_step.csv" --cab "$CAB"

# Ctrl+C without --cab: no verdict, as before v1.2.
"$BUILD/open-crank-accept" "$IF" "$SCEN" --machine "$MACHINE" "${peer_args[@]}" >"$W/int.out" 2>"$W/int.err" &
acc=$!
pids+=("$acc")
sleep 2
kill -INT "$acc"
wait "$acc"
rc=$?
if [[ $rc -eq 2 ]] && grep -q "no verdict" "$W/int.err"; then
    ok "Ctrl+C without --cab: exit 2, no verdict"
else
    bad "Ctrl+C without --cab: exit $rc"
    sed 's/^/      /' "$W/int.err"
fi

if ((fails > 0)); then
    echo "$fails checks failed"
    exit 1
fi
echo "every check passed"
