#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# v1.1 criterion 5 and the link itself, without MuJoCo: the machine crane_mj
# with tools/cosim/crane_kinematic_peer.py (Python's standard library and
# open-tick's otk_cosim.py). A run passes and is byte-identical twice; a peer
# that is missing, slow or gone, and no peer at all, each end the run cleanly
# with the error named, within 1 s of the failure.
#
# Usage: tests/crane_mj_link.sh <build dir> <python3>
set -uo pipefail
BUILD=$1
PY=$2
ROOT=$(cd "$(dirname "$0")/.." && pwd)
RUN=$BUILD/open-crank-run
LOOP=$BUILD/open-crank-accept-loop
SCEN=$ROOT/scenarios/crane_mj/movements_light.csv
PEER="$PY -I $ROOT/tools/cosim/crane_kinematic_peer.py"
W=$(mktemp -d)
trap 'rm -rf "$W"' EXIT
fails=0
ok() { echo "PASS  $1"; }
bad() { echo "FAIL  $1"; fails=$((fails + 1)); }

# expect <name> <exit status> <text in stderr> <most seconds> <command...>
expect() {
    local name=$1 want=$2 text=$3 most=$4
    shift 4
    local t0 t1 rc
    t0=$(date +%s%N)
    "$@" >"$W/out" 2>"$W/err"
    rc=$?
    t1=$(date +%s%N)
    local ms=$(((t1 - t0) / 1000000))
    if [[ $rc -ne $want ]]; then
        bad "$name: exit $rc, expected $want"; sed 's/^/      /' "$W/err"; return
    fi
    if ! grep -q -- "$text" "$W/err"; then
        bad "$name: stderr does not name '$text'"; sed 's/^/      /' "$W/err"; return
    fi
    if ((ms > most * 1000)); then
        bad "$name: took $ms ms, more than $most s"; return
    fi
    ok "$name: exit $rc in $ms ms, '$text'"
}

# The link works: two runs, the same trace and frame log byte for byte.
for r in a b; do
    if ! "$RUN" --machine crane_mj "$SCEN" --peer "$PEER" --quiet --trace "$W/$r.trace.csv" --frames "$W/$r.frames.csv" >/dev/null 2>"$W/err"; then
        bad "run $r with the kinematic peer"; sed 's/^/      /' "$W/err"
    fi
done
if cmp -s "$W/a.trace.csv" "$W/b.trace.csv" && cmp -s "$W/a.frames.csv" "$W/b.frames.csv" && [[ -s $W/a.trace.csv ]]; then
    ok "two runs with the kinematic peer: trace and frame log byte-identical ($(wc -l <"$W/a.trace.csv") rows)"
else
    bad "two runs with the kinematic peer differ"
fi
if head -1 "$W/a.trace.csv" | grep -q "crane.hook_dx_m,crane.hook_dy_m,crane.f_hoist_kn"; then
    ok "crane_mj's trace has the sway and the forces"
else
    bad "crane_mj's trace lacks its columns"
fi

# Criterion 5: each failure ends the run cleanly and names itself.
# The step timeout is 500 ms (open-tick's default): a silent peer fails within 1 s of its last answer.
expect "no --peer on crane_mj" 2 "give its command with --peer" 1 \
    "$RUN" --machine crane_mj "$SCEN" --quiet
expect "--peer on a machine without an external crane" 2 "--peer is for a machine" 1 \
    "$RUN" --machine crane "$SCEN" --peer "$PEER" --quiet
expect "a missing peer" 6 "co-simulation peer_exited" 1 \
    "$RUN" --machine crane_mj "$SCEN" --peer "$W/no-such-peer" --quiet
expect "a peer that stops answering at step 300" 6 "co-simulation timeout" 2 \
    "$RUN" --machine crane_mj "$SCEN" --peer "$PEER --stall-after 300" --quiet
expect "a peer that exits at step 300" 6 "co-simulation peer_exited" 1 \
    "$RUN" --machine crane_mj "$SCEN" --peer "$PEER --exit-after 300" --quiet
expect "a slow peer in the acceptance runner: no verdict" 2 "no verdict" 2 \
    "$LOOP" --machine crane_mj "$SCEN" --peer "$PEER --stall-after 300"

if ((fails > 0)); then
    echo "$fails checks failed"
    exit 1
fi
echo "every check passed"
