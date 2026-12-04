#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The acceptance suite on a virtual CAN bus: for every scenarios/*.accept.csv,
# and every scenarios/<machine>/*.accept.csv of the two-engine machines (v0.5;
# run with --machine <machine>, and the controller with --claim) and of the
# vessel (v0.6; the controller with --propulsion, the reference propulsion
# controller), a fresh reference controller (open-crank-mc: a new process is a reset) and
# open-crank-accept with the matching scenario, paced by the wall clock. The
# runner grades the controller only by the frames it sends; see
# docs/acceptance.md.
#
# Each run's output is printed and kept in <build dir>/accept/<scenario>.log,
# the controller's in <scenario>.mc.log.
#
# A run that is INVALID (late steps: the wall clock fell behind, so the run
# has no verdict) is run once more, with a fresh controller, and only the
# second attempt counts. The first attempt is kept in <scenario>.attempt1.log
# and <scenario>.attempt1.mc.log, and both are printed. A FAIL is never run
# again: a failure is a verdict.
#
# Needs a CAN interface; set one up as the README says.
#
# Usage: tools/accept_vcan.sh <build dir> [interface]
# Exit:  0 every scenario passes; 1 some scenario fails; 3 some scenario is
#        INVALID twice in a row (late steps) and none fails.
set -euo pipefail

if [[ $# -lt 1 ]]; then
    echo "usage: $0 <build dir> [interface]" >&2
    exit 2
fi
BUILD=$1
IF=${2:-vcan0}
ROOT=$(cd "$(dirname "$0")/.." && pwd)
OUT="$BUILD/accept"
mkdir -p "$OUT"
trap '[[ -n "${MC:-}" ]] && kill -INT "$MC" 2>/dev/null || true' EXIT

shopt -s nullglob
# The two-engine machines (v0.5) keep their scenarios in scenarios/<machine>/.
MACHINES=(twin mixed twin_conflict_a_wins twin_conflict_b_wins vessel)
criteria=("$ROOT"/scenarios/*.accept.csv)
for m in "${MACHINES[@]}"; do
    criteria+=("$ROOT"/scenarios/"$m"/*.accept.csv)
done
if [[ ${#criteria[@]} -eq 0 ]]; then
    echo "no scenarios/*.accept.csv found" >&2
    exit 2
fi

summary=()
failed=0
invalid=0
for crit in "${criteria[@]}"; do
    base=$(basename "$crit" .accept.csv)
    dir=$(dirname "$crit")
    scenario="$dir/$base.csv"
    machine_args=()
    mc_args=()
    name=$base
    if [[ $dir != "$ROOT/scenarios" ]]; then
        machine=$(basename "$dir")
        machine_args=(--machine "$machine")
        mc_args=(--claim) # every two-engine machine claims (J1939-81)
        name="${machine}_$base"
    fi
    limit=120
    if [[ ${machine_args[1]:-} == vessel ]]; then
        mc_args=(--propulsion) # the vessel's device under test is the propulsion controller (v0.6)
        limit=200              # its scenarios run up to 110 s of simulated time, in real time here
    fi
    echo "=== $name"

    note=""
    for attempt in 1 2; do
        "$BUILD/open-crank-mc" "$IF" "${mc_args[@]}" >"$OUT/$name.mc.log" &
        MC=$!
        sleep 0.5
        code=0
        timeout -s INT "$limit" "$BUILD/open-crank-accept" "$IF" "$scenario" --criteria "$crit" "${machine_args[@]}" \
            >"$OUT/$name.log" 2>&1 || code=$?
        kill -INT "$MC" 2>/dev/null || true
        wait "$MC" || true
        MC=
        cat "$OUT/$name.log"
        if [[ $code -ne 3 || $attempt -eq 2 ]]; then
            break
        fi
        # INVALID: no verdict. Keep this attempt and run the scenario once more.
        mv "$OUT/$name.log" "$OUT/$name.attempt1.log"
        mv "$OUT/$name.mc.log" "$OUT/$name.attempt1.mc.log"
        echo "--- $name: attempt 1 INVALID (late steps; kept in $name.attempt1.log); running it once more"
        note="  (attempt 1 INVALID, attempt 2 counts)"
    done

    case $code in
    0) verdict=PASS ;;
    3) verdict=INVALID; invalid=1 ;;
    *) verdict=FAIL; failed=1 ;;
    esac
    summary+=("$(printf '%-8s %s%s' "$verdict" "$name" "$note")")
done

echo
echo "=== acceptance suite on $IF"
printf '%s\n' "${summary[@]}"
if [[ $failed -ne 0 ]]; then
    exit 1
fi
if [[ $invalid -ne 0 ]]; then
    exit 3
fi
exit 0
