#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# The acceptance suite on a virtual CAN bus: for every scenarios/*.accept.csv,
# and every scenarios/<machine>/*.accept.csv of the two-engine machines (v0.5;
# run with --machine <machine>, and the controller with --claim) and of the
# vessel (v0.6; the controller with --propulsion, the reference propulsion
# controller) and of power (v0.7; the controller with --pms, the reference
# power management system) and of crane (v0.9; the controller with --claim
# --crane), a fresh reference controller (open-crank-mc: a new process is a reset) and
# open-crank-accept with the matching scenario, paced by the wall clock. The
# runner grades the controller only by the frames it sends; see
# docs/acceptance.md.
#
# Level 2's scenarios (scenarios/l2, v0.8) run the same way with
# open-crank-l2-run --can: the Level 2 plant and the reference engine-ECU
# logic in memory, the controller (open-crank-mc) as its own process on the
# interface, the external-controller mode.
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
# Needs a CAN interface; set one up as docs/guide.md says.
#
# OC_ACCEPT_SHARD=<i>/<n> runs only shard i of n (counted from 1), so that n
# jobs, each with its own bus, can share the suite (CI runs four). The
# scenarios are dealt by their length (the last time_s of the scenario),
# longest first, each to the shard with the least time so far; within a shard
# they run in the usual order.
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
MACHINES=(twin mixed twin_conflict_a_wins twin_conflict_b_wins vessel power crane l2 crane_l2)
criteria=("$ROOT"/scenarios/*.accept.csv)
for m in "${MACHINES[@]}"; do
    criteria+=("$ROOT"/scenarios/"$m"/*.accept.csv)
done
if [[ ${#criteria[@]} -eq 0 ]]; then
    echo "no scenarios/*.accept.csv found" >&2
    exit 2
fi

if [[ -n ${OC_ACCEPT_SHARD:-} ]]; then
    if [[ ! $OC_ACCEPT_SHARD =~ ^([0-9]+)/([0-9]+)$ ]] || ((BASH_REMATCH[1] < 1 || BASH_REMATCH[1] > BASH_REMATCH[2])); then
        echo "OC_ACCEPT_SHARD must be <i>/<n> with 1 <= i <= n, not '$OC_ACCEPT_SHARD'" >&2
        exit 2
    fi
    mapfile -t criteria < <(python3 - "${BASH_REMATCH[1]}" "${BASH_REMATCH[2]}" "${criteria[@]}" <<'EOF'
import sys
i, n, crits = int(sys.argv[1]), int(sys.argv[2]), sys.argv[3:]
def length(crit):
    last = 0.0
    for line in open(crit[: -len(".accept.csv")] + ".csv"):
        cell = line.split(",", 1)[0].strip()
        try:
            last = float(cell)
        except ValueError:
            pass  # comments and the header
    return last
load = [0.0] * n
shard = {}
for c in sorted(crits, key=lambda c: (-length(c), c)):
    k = load.index(min(load))
    shard[c] = k
    load[k] += length(c)
print("\n".join(c for c in crits if shard[c] == i - 1))
print(f"shard {i}/{n}: {sum(1 for c in crits if shard[c] == i - 1)} of {len(crits)} scenarios, {load[i - 1]:.0f} s", file=sys.stderr)
EOF
    )
    if [[ ${#criteria[@]} -eq 0 || -z ${criteria[0]} ]]; then
        echo "shard $OC_ACCEPT_SHARD has no scenarios" >&2
        exit 2
    fi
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
    elif [[ ${machine_args[1]:-} == power ]]; then
        mc_args=(--pms) # power's device under test is the PMS (v0.7)
        limit=200       # its scenarios run up to 140 s of simulated time, in real time here
    elif [[ ${machine_args[1]:-} == crane ]]; then
        mc_args=(--claim --crane) # the crane's levers, sensors and spools (v0.9); its scenarios run up to 45 s
    fi
    runner=("$BUILD/open-crank-accept" "$IF" "$scenario" --criteria "$crit" "${machine_args[@]}")
    if [[ ${machine_args[1]:-} == l2 ]]; then
        mc_args=() # Level 2's machine is single: the controller commands 0x00, no claiming
        runner=("$BUILD/open-crank-l2-run" "$scenario" --can "$IF" --criteria "$crit" --quiet)
    elif [[ ${machine_args[1]:-} == crane_l2 ]]; then
        mc_args=(--claim --crane) # the crane at Level 2 (v0.9): engine A at Level 2, engine B and the crane beside it
        runner=("$BUILD/open-crank-l2-run" "$scenario" --machine crane --can "$IF" --criteria "$crit" --quiet)
    fi
    echo "=== $name"

    note=""
    for attempt in 1 2; do
        "$BUILD/open-crank-mc" "$IF" "${mc_args[@]}" >"$OUT/$name.mc.log" &
        MC=$!
        sleep 0.5
        code=0
        timeout -s INT "$limit" "${runner[@]}" >"$OUT/$name.log" 2>&1 || code=$?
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
