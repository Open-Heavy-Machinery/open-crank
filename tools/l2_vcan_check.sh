#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Level 2's external-controller mode (v0.8) on a CAN interface: the reference
# controller (open-crank-mc) and the Level 2 loop (open-crank-l2-run --can,
# the plant and the reference engine-ECU logic in memory) as two processes
# that share one interface through SocketCAN's local loopback. Checks:
#
#   - the controller reached RUN and never faulted: it saw the ECU's EEC1 and
#     the operator's frames, which only the other process sends;
#   - the loop received the controller's frames (TSC1, OC_PUMP_CMD);
#   - the scenario passes its Level 2 criteria.
#
# Not for can0 with the board on it: the ECU in memory would answer at the
# board's address. On the board, open-crank-hil --external-mc refuses a run
# in which the controller sent nothing.
#
# Usage: tools/l2_vcan_check.sh <build dir> [interface]
set -euo pipefail

if [[ $# -lt 1 ]]; then
    echo "usage: $0 <build dir> [interface]" >&2
    exit 2
fi
BUILD=$1
IF=${2:-vcan0}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"; [[ -n "${MC:-}" ]] && kill -INT "$MC" 2>/dev/null || true' EXIT

"$BUILD/open-crank-mc" "$IF" >"$WORK/mc.log" &
MC=$!
sleep 0.5
code=0
timeout -s INT 60 "$BUILD/open-crank-l2-run" "$ROOT/scenarios/l2/start_to_idle.csv" --can "$IF" \
    --trace "$WORK/l2.csv" >"$WORK/l2.log" 2>&1 || code=$?
kill -INT "$MC"
wait "$MC" || true
MC=

status=0
check() {
    if eval "$2"; then
        echo "ok    $1"
    else
        echo "FAIL  $1"
        status=1
    fi
}
check "controller reached RUN" "grep -q -- '-> RUN' '$WORK/mc.log'"
check "controller never faulted" "! grep -q -- '-> FAULT' '$WORK/mc.log'"
check "the loop received the controller's frames" \
    "grep -Eq 'open-crank-l2-run: [1-9][0-9]* frames from the controller' '$WORK/l2.log'"
check "the trace leaves the controller's columns empty" \
    "awk -F, 'NR > 1 && (\$(NF-1) != \"\" || \$NF != \"\") { bad++ } END { exit (NR > 1 && bad == 0) ? 0 : 1 }' '$WORK/l2.csv'"
check "Level 2 criteria pass (exit $code)" "[[ $code -eq 0 ]]"

if [[ $status -ne 0 ]]; then
    echo "--- controller log"
    tail -20 "$WORK/mc.log"
    echo "--- Level 2 loop log"
    tail -20 "$WORK/l2.log"
fi
exit $status
