#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Deliberately broken controllers must fail the acceptance suite (exit
# criterion 2 of v0.2.1; docs/acceptance.md). Each mutation below breaks one
# behaviour of the reference controller, in a scratch copy of the tree, as
# tools/mutation_check.sh does; the mutant is then graded on every
# scenario with open-crank-accept-loop (the in-memory loop: deterministic,
# fast, no vcan) and must fail the criteria listed with it.
#
# Level 2's scenarios (scenarios/l2) run too, with open-crank-l2-run: since
# v0.8 their LV criteria grade the controller in the same run (the lever
# steps, SR-36 and SR-37). In a failure list they read l2/<scenario>.
#
# Every mutant runs all the scenarios, without stopping at the first failure:
# the full list says which criteria have teeth.
#
# MuJoCo's crane (v1.3, SR-43): with OC_CRANE_MJ_PEER set to the peer's command
# (open-crane's ohm_cosim.py, as for CTest's crane_mj scenarios), a mutant can
# also be graded on named scenarios of scenarios/crane_mj, which only a crane
# with dynamics can fail. They run for the reference and for the mutants that
# name them, not for every mutant: each takes seconds of MuJoCo. Without the
# peer those mutants are SKIPPED. A criterion written <scenario>:<id> must
# fail in that scenario, as crane_mj/luff_down_held:H1.
#
#   killed      every expected criterion failed (other failures are listed too)
#   accepted    an accepted survivor survived, as documented
#   SURVIVED    no criterion failed
#   WRONG       some criterion failed, but not every expected one
#   UNEXPECTED  an accepted survivor is now killed: update docs/acceptance.md
#   ERROR       the runner did not finish a scenario (exit code other than 0 or 1)
#   STALE       the mutation's code pattern no longer exists: update it
#   NO BUILD    the mutation does not compile
#   SKIPPED     it needs MuJoCo's crane and OC_CRANE_MJ_PEER is not set
#
# Usage: [OC_CRANE_MJ_PEER="<python> <open-crane>/ohm_cosim.py --state-port 0"] tools/accept_mutants.sh
#        (needs cmake, a C compiler, python3; the peer, open-crane's Python with MuJoCo)
set -euo pipefail

ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

tar -C "$ROOT" --exclude=./build --exclude='./build-*' --exclude=./.git --exclude=./.cache --exclude=./open-crane -cf - . | tar -C "$WORK" -xf -
cmake -S "$WORK" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build "$WORK/build" -j >/dev/null

RUNNER="$WORK/build/open-crank-accept-loop"
SCENARIOS=()
for criteria in "$WORK"/scenarios/*.accept.csv; do
    SCENARIOS+=("$(basename "$criteria" .accept.csv)")
done
# The machine crane's scenarios (v0.9), with --machine crane. In a failure list they read crane/<scenario>.
CRANE_SCENARIOS=()
for criteria in "$WORK"/scenarios/crane/*.accept.csv; do
    CRANE_SCENARIOS+=("$(basename "$criteria" .accept.csv)")
done
# v1.0: the crane at Level 2 (scenarios/crane_l2), with open-crank-l2-run --machine crane: F-102's peak in the
# loop (CR1). In a failure list they read crane_l2/<scenario>.
CRANE_L2_SCENARIOS=()
for criteria in "$WORK"/scenarios/crane_l2/*.accept.csv; do
    CRANE_L2_SCENARIOS+=("$(basename "$criteria" .accept.csv)")
done
L2_RUNNER="$WORK/build/open-crank-l2-run"
L2_SCENARIOS=()
for criteria in "$WORK"/scenarios/l2/*.accept.csv; do
    L2_SCENARIOS+=("$(basename "$criteria" .accept.csv)")
done
# crane_mj's scenarios a mutant names (mutate's sixth argument), with --machine crane_mj --peer. In a
# failure list they read crane_mj/<scenario>.
PEER=${OC_CRANE_MJ_PEER:-}
MJ_SCENARIOS=(luff_down_held)
if [[ ${#SCENARIOS[@]} -eq 0 ]]; then
    echo "no scenarios/*.accept.csv found" >&2
    exit 2
fi

# grade [crane_mj scenario...]: runs every scenario, and the crane_mj ones
# named. Sets $failed_ids (space-separated, all scenarios), $failed_pairs
# (" <scenario>:<id> ..."), $failed_list ("<scenario>: <ids>; ...") and
# $errors (scenarios the runner did not finish).
grade() {
    failed_ids=""
    failed_pairs=" "
    failed_list=""
    errors=""
    local name code ids id
    for name in "${SCENARIOS[@]}" "${L2_SCENARIOS[@]/#/l2/}" "${CRANE_SCENARIOS[@]/#/crane/}" "${CRANE_L2_SCENARIOS[@]/#/crane_l2/}" "${@/#/crane_mj/}"; do
        code=0
        if [[ $name == crane_mj/* ]]; then
            "$RUNNER" "$WORK/scenarios/$name.csv" --machine crane_mj --peer "$PEER" >"$WORK/${name//\//_}.out" 2>&1 || code=$?
        elif [[ $name == crane_l2/* ]]; then
            "$L2_RUNNER" "$WORK/scenarios/$name.csv" --machine crane --quiet >"$WORK/${name//\//_}.out" 2>&1 || code=$?
        elif [[ $name == l2/* ]]; then
            "$L2_RUNNER" "$WORK/scenarios/$name.csv" --quiet >"$WORK/${name//\//_}.out" 2>&1 || code=$?
        elif [[ $name == crane/* ]]; then
            "$RUNNER" "$WORK/scenarios/$name.csv" --machine crane >"$WORK/${name//\//_}.out" 2>&1 || code=$?
        else
            "$RUNNER" "$WORK/scenarios/$name.csv" >"$WORK/${name//\//_}.out" 2>&1 || code=$?
        fi
        if [[ $code -ne 0 && $code -ne 1 ]]; then
            errors="$errors $name (exit $code)"
            continue
        fi
        ids=$(sed -n 's/^FAIL  \([^ ]*\)  .*$/\1/p' "$WORK/${name//\//_}.out" | tr '\n' ' ')
        ids=${ids% }
        if [[ -n $ids ]]; then
            failed_ids="$failed_ids $ids"
            for id in $ids; do
                failed_pairs="$failed_pairs$name:$id "
            done
            failed_list="$failed_list${failed_list:+; }$name: ${ids// /, }"
        fi
    done
    errors=${errors# }
}

if [[ -n $PEER ]]; then
    echo "MuJoCo's crane: $PEER (crane_mj: ${MJ_SCENARIOS[*]})"
    grade "${MJ_SCENARIOS[@]}"
else
    echo "MuJoCo's crane: OC_CRANE_MJ_PEER not set; the mutants graded on crane_mj are skipped"
    grade
fi
if [[ -n $failed_ids || -n $errors ]]; then
    echo "The reference controller already fails the acceptance suite; fix that first."
    [[ -n $failed_list ]] && echo "  failed: $failed_list"
    [[ -n $errors ]] && echo "  not finished: $errors"
    exit 1
fi

killed=0
accepted=0
problems=0
skipped=0

# mutate <description> <file> <exact text> <replacement> <criteria that must fail | accepted> [crane_mj scenario...]
mutate() {
    local what=$1 file=$2 from=$3 to=$4 expected=$5
    shift 5
    local mj=("$@")
    local path="$WORK/$file"
    if [[ ${#mj[@]} -gt 0 && -z $PEER ]]; then
        echo "SKIPPED   $what  (needs MuJoCo's crane: set OC_CRANE_MJ_PEER)"
        skipped=$((skipped + 1))
        return
    fi
    cp "$path" "$path.orig"
    if ! python3 - "$path" "$from" "$to" <<'EOF'
import sys
path, old, new = sys.argv[1:4]
text = open(path).read()
if old not in text:
    sys.exit(1)
open(path, "w").write(text.replace(old, new, 1))
EOF
    then
        echo "STALE     $what  (pattern not found in $file)"
        problems=$((problems + 1))
        mv "$path.orig" "$path"
        touch "$path" # newer than the mutated object, so the next build restores it
        return
    fi
    if ! cmake --build "$WORK/build" -j >/dev/null 2>&1; then
        echo "NO BUILD  $what  (the mutation does not compile)"
        problems=$((problems + 1))
    else
        grade "${mj[@]}"
        if [[ -n $errors ]]; then
            echo "ERROR     $what  the runner did not finish: $errors"
            problems=$((problems + 1))
        elif [[ $expected == accepted ]]; then
            if [[ -z $failed_ids ]]; then
                echo "accepted  $what  (survives; accepted survivor, see docs/acceptance.md)"
                accepted=$((accepted + 1))
            else
                echo "UNEXPECTED  $what  the accepted survivor is now killed [$failed_list]; update docs/acceptance.md"
                problems=$((problems + 1))
            fi
        elif [[ -z $failed_ids ]]; then
            echo "SURVIVED  $what"
            problems=$((problems + 1))
        else
            local id missing=""
            for id in $expected; do
                if [[ $id == *:* ]]; then          # <scenario>:<id>: that criterion, in that scenario
                    [[ $failed_pairs != *" $id "* ]] && missing="$missing $id"
                elif [[ " $failed_ids " != *" $id "* ]]; then
                    missing="$missing $id"
                fi
            done
            if [[ -z $missing ]]; then
                echo "killed    $what  [$failed_list]"
                killed=$((killed + 1))
            else
                echo "WRONG     $what  expected $expected, failed [$failed_list]"
                problems=$((problems + 1))
            fi
        fi
    fi
    mv "$path.orig" "$path"
    touch "$path" # newer than the mutated object, so the next build restores it
}

MC=portable/machine_ctrl/src/machine_ctrl.c

mutate "controller: engine status timeout ignored" $MC \
    "if (!status_fresh) {" "if (false) {" \
    "E2"
mutate "controller: overspeed ignored" $MC \
    "} else if (c->engine_rpm > p->overspeed_rpm) {" "} else if (false) {" \
    "V1"
mutate "controller: never checks that the engine honours the override" $MC \
    "} else if (override_rejected(c, now_ms)) {" "} else if (false) {" \
    "O1 L1"
mutate "controller: pump stays commanded outside RUN" $MC \
    "c->pump_cmd_pct = run ? hoist_pct : 0.0f;" "c->pump_cmd_pct = hoist_pct;" \
    "G2 E2"
mutate "controller: override kept outside RUN" $MC \
    ".override_mode = run ? J1939_OVERRIDE_SPEED : J1939_OVERRIDE_DISABLED," ".override_mode = J1939_OVERRIDE_SPEED," \
    "S1 E2 O1 V1 L1"
mutate "controller: operator target not clamped to the governed range" $MC \
    "? clampf(c->op.target_speed_rpm, p->request_min_rpm, p->request_max_rpm)" "? c->op.target_speed_rpm" \
    "G1"
mutate "controller: speed request not slew-limited" $MC \
    "c->requested_rpm += clampf(c->target_rpm - c->requested_rpm, -max_delta, max_delta);" \
    "c->requested_rpm = c->target_rpm; (void)max_delta;" \
    "A3 H1"

# One per link-fault scenario (open-crank v0.3).
mutate "controller: EEC1 timeout multiplied by 5" $MC \
    "!elapsed(now_ms, c->eec1_ms, p->eec1_timeout_ms + 1U)" "!elapsed(now_ms, c->eec1_ms, (5U * p->eec1_timeout_ms) + 1U)" \
    "D1"
mutate "controller: faults on the first late EEC1 (EEC1 timeout cut to 20 ms)" $MC \
    "!elapsed(now_ms, c->eec1_ms, p->eec1_timeout_ms + 1U)" "!elapsed(now_ms, c->eec1_ms, (p->eec1_timeout_ms / 10U) + 1U)" \
    "J1"
mutate "controller: sends only every 150 ms (no margin for a lost frame)" $MC \
    "    if (may_send && bound && (n < cap)) { /* unbound" "    if ((now_ms % 150U) != 0U) { return 0U; }
    if (may_send && bound && (n < cap)) { /* unbound" \
    "I2"
mutate "controller: waits 5 s for the engine to honour the override" $MC \
    ".override_confirm_ms = 500U," ".override_confirm_ms = 5000U," \
    "B1"

# TSC1 counter and checksum (open-crank v0.3.1, step 3b).
mutate "controller: TSC1 checksum not written" portable/j1939/src/j1939.c \
    "f->data[7] = (uint8_t)((uint8_t)(j1939_tsc1_checksum(f, counter) << 4U) | counter);" "f->data[7] = counter;" \
    "G3"
mutate "controller: TSC1 counter frozen" $MC \
    "c->tsc1_counter = (uint8_t)((uint8_t)(c->tsc1_counter + 1U) & 0x0FU);" "(void)0;" \
    "G3"

# The engine's DM1 and limp-home (open-crank v0.3.1, step 3d).
mutate "controller: the engine's red stop lamp ignored" $MC \
    "} else if (c->engine_red_stop) {" "} else if (false) {" \
    "R1 M1"
mutate "controller: the engine's amber lamp ignored (no limp-home)" $MC \
    "c->engine_amber = dm1.amber_warning == J1939_LAMP_ON;" "c->engine_amber = false;" \
    "A1"
mutate "controller: a DM1 that comes as a BAM is ignored" portable/j1939/src/j1939_diag.c \
    "done = bam_data(rx, f, now_ms);" "done = false; (void)bam_data;" \
    "M1"

# The controller's own DM1 (SR-14).
mutate "controller: its own DM1 never shows the red stop lamp" $MC \
    "dm1.red_stop = fault ? J1939_LAMP_ON : J1939_LAMP_OFF;" "dm1.red_stop = J1939_LAMP_OFF; (void)fault;" \
    "F1"
mutate "controller: its own DM1 sent only every 5 s" $MC \
    "elapsed(now_ms, c->dm1_ms, MC_DM1_PERIOD_MS)" "elapsed(now_ms, c->dm1_ms, 5U * MC_DM1_PERIOD_MS)" \
    "F1"
mutate "controller: its own DM1's SPN does not say which fault" $MC \
    "dm1.dtc[0].spn = MC_DM1_SPN_BASE + (uint32_t)c->fault;" "dm1.dtc[0].spn = MC_DM1_SPN_BASE;" \
    "F1"

# v0.8: anti-stall, the pump ramp and the work speed, graded on Level 2's lever steps (SR-36, SR-37).
mutate "controller: no anti-stall (SR-36)" $MC \
    "const float as_target = c->as_engaged ? p->as_floor_pct : 100.0f;" "const float as_target = 100.0f;" \
    "LV4"
mutate "controller: no pump ramp (SR-36)" $MC \
    "    if (hoist_pct > rise_max) {
        hoist_pct = rise_max;
    }" "    (void)rise_max;" \
    "LV2 LV6"
mutate "controller: no work speed (SR-36)" $MC \
    "if (flow_asked && (c->target_rpm < p->work_rpm)) {" "if (false && flow_asked) {" \
    "LV2 LV5"
mutate "controller: the pump command above the lever (SR-37)" $MC \
    "c->pump_cmd_pct = run ? hoist_pct : 0.0f;" "c->pump_cmd_pct = run ? (hoist_pct * 1.05f) : 0.0f;" \
    "LV3"
mutate "controller: the limit does not win over the lever (SR-37)" $MC \
    "hoist_pct = c->pump_limit_eff_pct; /* the limit wins over the lever (SR-37) */" "(void)0;" \
    "LV4"

# v0.9: the crane's controller, graded on scenarios/crane (SR-38 to SR-41).
mutate "crane: no flow sharing, every spool its lever (SR-41)" $MC \
    "c->spool_pct[i] = c->crane_lever_pct[i] * share;" "c->spool_pct[i] = c->crane_lever_pct[i]; (void)share;" \
    "T1 F1"
mutate "crane: no LMB cut (SR-38)" $MC \
    "    if (c->lmb == OC_CRANE_LMB_STOP) { /* cut what increases the load moment (SR-38), at once */" "    if (false) {" \
    "Z7 L1 L2 E1 E2 O1"
mutate "crane: the LMB cuts luffing up instead of down (SR-38)" $MC \
    "    if (lever[1] < 0.0f) {" "    if (lever[1] > 0.0f) {" \
    "Z7 L1 L3"
mutate "crane: the LMB warns from 95 % (SR-39)" $MC \
    "        } else if (c->lmb_pct >= MC_CRANE.warn_pct) {" "        } else if (c->lmb_pct >= (MC_CRANE.warn_pct + 5.0f)) {" \
    "Z9"
mutate "crane: a release falls at once (F-102, SR-42)" $MC \
    "c->crane_lever_pct[i] = held ? ease_down(c->crane_lever_pct[i], lever, release_step) : lever; /* F-102 */" \
    "c->crane_lever_pct[i] = lever; (void)release_step;" \
    "CR1"
mutate "crane: a release never falls (F-102, SR-42)" $MC \
    "const float release_step = MC_CRANE.release_pct_per_s * dt_s;" "const float release_step = 0.0f * dt_s;" \
    "Z3 RS2 CR2"
mutate "crane: no speed with flow" $MC \
    "        c->target_rpm = crane_rpm; /* speed with flow (v0.9) */" "        /* mutated */" \
    "M1 M2 M3"

# v1.3: the held cut (SR-43, F-144), which only a crane with dynamics tests: on the kinematic crane the
# utilisation never falls back under 100 % with the lever held, so the hold has nothing to do there.
mutate "crane: the LMB's cut not held (SR-43)" $MC \
    "            c->lmb_held[i] = true;" "            /* mutated */" \
    "crane_mj/luff_down_held:H1" luff_down_held

echo
echo "$killed mutants killed, $accepted accepted survivors, $skipped skipped (no MuJoCo crane), $problems problems"
[[ $problems -eq 0 ]]
