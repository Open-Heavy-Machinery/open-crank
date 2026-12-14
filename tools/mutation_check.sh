#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
#
# Mutation sanity check (ARCHITECTURE.md, section 6): a test that cannot fail
# proves nothing. Each mutation below breaks one safety-relevant behaviour on
# purpose, in a scratch copy of the tree; the test suite must then fail.
#
# A mutation "survives" if the suite still passes: that behaviour is not
# really tested. A mutation is "stale" if its code pattern no longer exists:
# update the pattern when you change the code. A pattern must match exactly
# once in its file: one that matches more often is "ambiguous", since the
# first match may not be the code meant.
#
# Usage: tools/mutation_check.sh   (needs cmake, a C compiler, python3)
#        OC_MUTATION_SHARD=<i>/<n> tools/mutation_check.sh runs only
#        mutations i, i+n, i+2n, ... (counted from 1), so that n jobs can
#        share the list (CI runs four).
set -euo pipefail

SHARD_I=1
SHARD_N=1
if [[ -n ${OC_MUTATION_SHARD:-} ]]; then
    if [[ ! $OC_MUTATION_SHARD =~ ^([0-9]+)/([0-9]+)$ ]] || ((BASH_REMATCH[1] < 1 || BASH_REMATCH[1] > BASH_REMATCH[2])); then
        echo "OC_MUTATION_SHARD must be <i>/<n> with 1 <= i <= n, not '$OC_MUTATION_SHARD'" >&2
        exit 2
    fi
    SHARD_I=${BASH_REMATCH[1]}
    SHARD_N=${BASH_REMATCH[2]}
fi
JOBS=$(nproc 2>/dev/null || echo 2) # ctest in parallel: the tests share no files or ports

ROOT=$(cd "$(dirname "$0")/.." && pwd)
WORK=$(mktemp -d)
trap 'rm -rf "$WORK"' EXIT

tar -C "$ROOT" --exclude=./build --exclude='./build-*' --exclude=./.git --exclude=./.cache -cf - . | tar -C "$WORK" -xf -
cmake -S "$WORK" -B "$WORK/build" -DCMAKE_BUILD_TYPE=Debug >/dev/null
cmake --build "$WORK/build" -j >/dev/null
if ! ctest --test-dir "$WORK/build" -j "$JOBS" >/dev/null 2>&1; then
    echo "The unmutated tree already fails its tests; fix that first."
    exit 1
fi

killed=0
problems=0
index=0

# mutate <description> <file> <exact text> <replacement>
mutate() {
    local what=$1 file=$2 from=$3 to=$4
    local path="$WORK/$file"
    index=$((index + 1))
    if (((index - 1) % SHARD_N != SHARD_I - 1)); then
        return # another shard's
    fi
    cp "$path" "$path.orig"
    local found
    found=$(python3 - "$path" "$from" "$to" <<'EOF'
import sys
path, old, new = sys.argv[1:4]
text = open(path).read()
n = text.count(old)
if n == 1:
    open(path, "w").write(text.replace(old, new, 1))
print(n)
EOF
    )
    if [[ $found -ne 1 ]]; then
        if [[ $found -eq 0 ]]; then
            echo "STALE     $what  (pattern not found in $file)"
        else
            echo "AMBIGUOUS $what  (pattern found $found times in $file)"
        fi
        problems=$((problems + 1))
        mv "$path.orig" "$path"
        touch "$path" # newer than the mutated object, so the next build restores it
        return
    fi
    local out code=0
    if ! cmake --build "$WORK/build" -j >/dev/null 2>&1; then
        echo "NO BUILD  $what  (the mutation does not compile)"
        problems=$((problems + 1))
    else
        # One parallel pass; its summary names the tests that failed, after
        # "tests FAILED:". Skipped tests are listed before it, and a test
        # whose fixture failed is "(Not Run)": neither of them caught it.
        out=$(ctest --test-dir "$WORK/build" -j "$JOBS" 2>/dev/null) || code=$?
        if [[ $code -eq 0 ]]; then
            echo "SURVIVED  $what"
            problems=$((problems + 1))
        else
            failing=$(sed -n '/tests FAILED:/,$ { /(Not Run)/d; s/^.*[0-9] - \([a-z0-9_]*\) ([A-Za-z ]*).*$/\1/p; }' <<<"$out" | tr '\n' ' ')
            echo "killed    $what  [${failing% }]"
            killed=$((killed + 1))
        fi
    fi
    mv "$path.orig" "$path"
    touch "$path" # newer than the mutated object, so the next build restores it
}

ECU=sim/engine_ecu/src/engine_ecu.c
MC=portable/machine_ctrl/src/machine_ctrl.c
PLANT=sim/core/src/plant.c
ECU2=portable/engine_ecu/src/ecu.c
L2LOOP=sim/l2/src/l2_loop.c
L2ACC=sim/l2/src/l2_accept.c
L2=sim/l2/src/plant_l2.c
PLANT2S=sim/plants/s50me/src/two_stroke.c
PROP=sim/loads/src/propeller.c
ECS=sim/engine_ecs/src/engine_ecs.c
MECODEC=portable/j1939/src/oc_me_msgs.c
PC=portable/propulsion_ctrl/src/propulsion_ctrl.c
VESSEL=sim/runtime/src/engine_two_stroke.c
VBENCH=sim/runtime/src/bench.c
EXT=sim/runtime/src/load_external.c

mutate "plant: combustion torque on a stationary shaft (self-start)" $PLANT \
    "if (rpm > 0.0) {
        const double full_load_indicated =" "if (rpm >= 0.0) {
        const double full_load_indicated ="
mutate "plant: friction subtracted twice from the full-load table" $PLANT \
    "plant_full_load_brake_nm(p, rpm) + p->friction_c0_nm + p->friction_c1_nm_per_rpm * rpm;" \
    "plant_full_load_brake_nm(p, rpm);"
mutate "plant: no air-path lag" $PLANT \
    "const double burnt_frac = min2(fuel_pct / 100.0, air_frac);" "const double burnt_frac = fuel_pct / 100.0; (void)air_frac;"
mutate "two-stroke: fuel acts against the direction of rotation" $PLANT2S \
    "const bool firing = (dir != 0.0) && (rpm * dir > 0.0);" "const bool firing = (dir != 0.0) && (rpm != 0.0);"
mutate "two-stroke: losses turn the shaft through zero" $PLANT2S \
    "if ((rpm > 0.0 && omega < 0.0) || (rpm < 0.0 && omega > 0.0)) {" "if (false) {"
mutate "two-stroke: a start does not draw the receiver down" $PLANT2S \
    "        receiver -= p->air_use_bar_per_s * dt;" "        (void)p->air_use_bar_per_s;"
mutate "two-stroke: start air admitted below the receiver's minimum" $PLANT2S \
    "(s->receiver_bar >= p->receiver_min_bar)" "(s->receiver_bar >= 0.0)"
mutate "two-stroke: the auxiliary blowers add no air" $PLANT2S \
    "        air = ts_max(air, p->blower_air_frac);" "        air = ts_max(air, 0.0);"
mutate "two-stroke: lube-oil pressure without the pumps" $PLANT2S \
    "    const double oil_target = in->lube_oil_pumps ? p->oil_nominal_kpa : 0.0;" "    const double oil_target = p->oil_nominal_kpa;"
mutate "propeller: torque does not reverse with the shaft" $PROP \
    "* (1.0 - e) * rpm * fabs(rpm);" "* (1.0 - e) * rpm * rpm;"
mutate "propeller: the heavy-running factor ignored" $PROP \
    "return propeller_k_light(p) * h * (1.0 - e)" "return propeller_k_light(p) * (1.0 - e) * (h > 0.0 ? 1.0 : 1.0)"
mutate "engine control: no overspeed shutdown (SR-15)" $ECS \
    "if (moving && speed > p->overspeed_rpm) {" "if (moving && speed > p->overspeed_rpm * 2.0) {"
mutate "engine control: no lube-oil shutdown (SR-16)" $ECS \
    "(in->oil_kpa < p->lube_oil_min_kpa)" "(in->oil_kpa < 0.0)"
mutate "engine control: no slowdown on hot jacket water (SR-17)" $ECS \
    "if (in->coolant_c > p->coolant_slowdown_c) {" "if (in->coolant_c > p->coolant_slowdown_c + 1000.0) {"
mutate "engine control: lost orders stop the engine (SR-18)" $ECS \
    "    return e->order_seen ? e->order_held_rpm : 0.0;" "    return (e->order_seen && !e->remote_lost) ? e->order_held_rpm : 0.0;"
mutate "engine control: no alarm when the orders stop (SR-18)" $ECS \
    "e->remote_lost = e->order_seen && (age_ms > p->order_timeout_ms);" "e->remote_lost = false; (void)age_ms;"
mutate "ME codec: every checksum accepted (SR-19)" $MECODEC \
    "return j1939_tsc1_checksum(f, counter) == received;" "return (j1939_tsc1_checksum(f, counter) | 0x0FU) >= received;"
mutate "engine control: reverses at any speed (SR-20)" $ECS \
    "(order_dir == -e->direction) && (speed < p->reverse_rpm)" "(order_dir == -e->direction) && (speed < p->reverse_rpm * 100.0)"
mutate "engine control: keeps fuelling when the order reverses (SR-20)" $ECS \
    "                e->state = OC_ME_STATE_STOPPING; /* stop, or the first half of a reversal */" "                (void)0;"
mutate "engine control: the setpoint stays in the barred range" $ECS \
    "            e->setpoint_rpm = p->barred_high_rpm;" "            (void)0;"
mutate "engine control: blowers never restart at low load" $ECS \
    "if (fuel < p->blowers_on_below_pct) {" "if (false) {"
mutate "engine control: starts with no air in the receiver" $ECS \
    "                if (in->receiver_bar < p->start_air_min_bar) {" "                if (false) {"
mutate "engine control: a held reset counts as a new press" $ECS \
    "const bool reset_edge = reset && !e->reset_prev;" "const bool reset_edge = reset;"
mutate "propulsion controller: the telegraph's counter does not move (SR-21)" $PC \
    "        c->counter = (uint8_t)((c->counter + 1U) & 0x0FU);" "        (void)0;"
mutate "propulsion controller: the order beyond the engine's range (SR-22)" $PC \
    "o = pc_clampf(c->lever_rpm, -c->p->max_astern_rpm, c->p->max_ahead_rpm);" "o = c->lever_rpm;"
mutate "propulsion controller: control at power-up with the lever ahead (SR-23)" $PC \
    "if (status_ok && !shutdown && lever_ok && pc_lever_at_stop(c)) {" "if (status_ok && !shutdown && lever_ok) {"
mutate "propulsion controller: the engine's reset with the lever ahead (SR-23)" $PC \
    "            reset = c->reset_pressed && pc_lever_at_stop(c); /* the engine resets only once stopped */" "            reset = c->reset_pressed;"
mutate "propulsion controller: a lost status cuts propulsion (SR-24)" $PC \
    "            order = pc_lever_order(c); /* lost status or lever: propulsion is not cut; the lever is held */" "            order = 0.0f;"
mutate "propulsion controller: no red lamp in its DM1 (SR-25)" $PC \
    "dm1.red_stop = fault ? J1939_LAMP_ON : J1939_LAMP_OFF;" "dm1.red_stop = J1939_LAMP_OFF;"
mutate "propulsion controller: a lost lever is not a fault (SR-24)" $PC \
    "            pc_enter_fault(c, PC_FAULT_LEVER_LOST);" "            (void)0;"
mutate "vessel: a corrupted telegraph obeyed (SR-19)" $VESSEL \
    "if (!sig->key_on || !oc_me_telegraph_checksum_ok(f) || !t.order_valid) {" "if (!sig->key_on || !t.order_valid) {"
mutate "vessel: fault.lube_oil_pumps not applied" $VESSEL \
    "        v->cmd.lube_oil_pumps = false;" "        (void)0;"
mutate "vessel: fault.coolant_c not read" $VESSEL \
    ".coolant_c = (sig->fault_coolant_c != 0.0) ? sig->fault_coolant_c : v->plant.coolant_temp_c," ".coolant_c = v->plant.coolant_temp_c,"
mutate "vessel: the propeller never comes out of the water" sim/runtime/src/load.c \
    "heavy_factor(p, v->sig), v->sig->prop_emergence);" "heavy_factor(p, v->sig), 0.0);"
mutate "vessel: fault.engine_tx_lost ignored" $VESSEL \
    "if (!sig->key_on || sig->fault_engine_tx_lost || period == 0U" "if (!sig->key_on || period == 0U"
mutate "L2 plant: a capture's angle ignores its time inside the step" $L2 \
    "(uint64_t)r->inc * (start_tick - j64 * OC_L2_STEP_TICKS)" "0u"
mutate "L2 plant: the accumulator gains one tick less per step than the bridge" $L2 \
    "const uint64_t phase = s->acc + (uint64_t)inc * OC_L2_STEP_TICKS;" "const uint64_t phase = s->acc + (uint64_t)inc * (OC_L2_STEP_TICKS - 1u);"
mutate "L2 plant: an injection on another cylinder's channel is counted" $L2 \
    "if (channel != c) {" "if (0) {"
mutate "L2 plant: the window's closing edge is ignored" $L2 \
    "rel > p->window_after_deg" "rel > p->window_after_deg + 30.0"
mutate "L2 plant: cylinder 1's window does not wrap into the next cycle" $L2 \
    "            k += 1;" "            (void)0;"
mutate "L2 plant: a misfire keeps the cylinder's fuel" $L2 \
    "                s->cyl_fuel_pct[c] = 0.0;" "                (void)0;"
mutate "L2 plant: windows judged before their injection can arrive" $L2 \
    "while (s->checked_through + d < s->step) {" "while (s->checked_through < s->step) { (void)d;"
mutate "L2 plant: the captured fuel is not burnt" $L2 \
    ".fuel_pct = oc_l2_fuel_mean(s)," ".fuel_pct = 0.0,"
mutate "L2 ECU: CRANK without checking 58 teeth between gaps" $ECU2 \
    "} else if (w->counting && (idx_of_gap_edge == (uint8_t)ECU_TEETH)) {" "} else if (w->counting) { (void)idx_of_gap_edge;"
mutate "L2 ECU: a long period is a gap without the next one confirming it" $ECU2 \
    "if (((uint64_t)dt * 2U) < (uint64_t)w->gap_dt) {" "if (true) {"
mutate "L2 ECU: a gap where none belongs keeps the sync" $ECU2 \
    "if ((w->st.sync >= ECU_SYNC_CRANK) && (w->idx != (uint8_t)ECU_TEETH)) {" "if (false) {"
mutate "L2 ECU: no gap where one belongs keeps the sync" $ECU2 \
    "if ((w->st.sync >= ECU_SYNC_CRANK) && (w->idx >= (uint8_t)ECU_TEETH)) {" "if (false) {"
mutate "L2 ECU: one cycle without the cam loses the sync" $ECU2 \
    "if (w->cam_errors >= 2U) {" "if (w->cam_errors >= 1U) {"
mutate "L2 ECU: a missing cam never loses the sync" $ECU2 \
    "if (w->cam_errors >= 2U) {" "if (w->cam_errors >= 200U) {"
mutate "L2 ECU: the cam's window is not checked" $ECU2 \
    "const bool in_window = (off >= -w->p->cam_window_deg) && (off <= w->p->cam_window_deg);" "const bool in_window = (off == off);"
mutate "L2 ECU: injection before FULL sync" $ECU2 \
    "if ((w->st.sync == ECU_SYNC_FULL) && (w->width_ticks != 0U)) {" "if ((w->st.sync >= ECU_SYNC_CRANK) && (w->width_ticks != 0U)) {"
mutate "L2 ECU: the injection delay ignores the tooth period" $ECU2 \
    "const float delay = (a->delay_deg / PITCH_DEG) * (float)w->last_dt;" "const float delay = (a->delay_deg / PITCH_DEG) * 1000.0f;"
mutate "L2 ECU: the reference tooth one too late" $ECU2 \
    "uint32_t ref = (uint32_t)ref_f;" "uint32_t ref = (uint32_t)ref_f + 1U;"
mutate "L2 ECU: the speed counts the gap as one tooth" $ECU2 \
    "speed_update(w, t, positions_gap ? (uint32_t)GAP_POSITIONS : 1U);" "speed_update(w, t, 1U); (void)positions_gap;"
mutate "L2 ECU: a stop is never detected" $ECU2 \
    "if (w->have_edge && ((now - w->last_t) > limit)) {" "if (false && (now > limit)) {"
mutate "L2 ECU: a TSC1 with a wrong checksum is accepted" $ECU2 \
    "if (!m.checksum_valid || repeated) {" "if (repeated) {"
mutate "L2 ECU: a repeated TSC1 counter is accepted" $ECU2 \
    "if (!m.checksum_valid || repeated) {" "if (!m.checksum_valid) {"
mutate "L2 ECU: a stale TSC1 never times out" $ECU2 \
    "const bool fresh = e->request_seen && ((now_ms - e->request_ms) <= p->request_timeout_ms);" "const bool fresh = e->request_seen;"
mutate "L2 ECU: the request is not clamped to the governed range" $ECU2 \
    "e->target_rpm = ecu_clampf(e->request_rpm, p->low_idle_rpm, p->high_idle_rpm);" "e->target_rpm = e->request_rpm;"
mutate "L2 ECU: overspeed never trips" $ECU2 \
    "if (rpm > p->overspeed_trip_rpm) {" "if (false) {"
mutate "L2 ECU: the overspeed trip is not latched until the engine stops" $ECU2 \
    "} else if (ws->sync == ECU_SYNC_NONE) {" "} else if (true) {"
mutate "L2 ECU: fuel without FULL sync" $ECU2 \
    "if (phase_known && !e->overspeed_tripped) {" "if (!e->overspeed_tripped) {"
mutate "L2 ECU: no anti-windup" $ECU2 \
    "if (!up_into_limit && !down_into_limit) {" "if (true) {"
mutate "L2 loop: an injection starts on the edge that armed it, not the next" $L2LOOP \
    "    if (l->arm_pending) {
        l->arm_pending = false;
        inject(l, b);
    }
    l->teeth_seen++;" "    l->teeth_seen++;"
mutate "L2 loop: the ECU's clock without the HSI's bias" $L2LOOP \
    "static uint32_t ecu_ticks(const OcL2Loop *l, double bridge_tick) {
    const double ratio = TIMER_HZ_NOMINAL * (1.0 + l->cfg->hsi_bias) / (double)OC_L2_TICK_HZ;" "static uint32_t ecu_ticks(const OcL2Loop *l, double bridge_tick) {
    const double ratio = TIMER_HZ_NOMINAL / (double)OC_L2_TICK_HZ; (void)l;"
mutate "L2 loop: the cam never reaches the ECU" $L2LOOP \
    "ecu_wheel_cam(&l->wheel, ecu_ticks(l, (double)b));" "(void)b;"
mutate "L2 loop: a lost tooth still reaches the ECU" $L2LOOP \
    "if (l->teeth_to_drop > 0U) {" "if (false) {"
mutate "L2 loop: captures reach the plant one step after they end" $L2LOOP \
    "c->due = (uint32_t)((c->start + c->width) / OC_L2_STEP_TICKS) + l->cfg->capture_delay_steps;" "c->due = (uint32_t)((c->start + c->width) / OC_L2_STEP_TICKS) + 1U;"
mutate "L2 loop: misfires counted since the start, not in the last second" $L2LOOP \
    "    l->misfire_hist[slot] = l->plant.misfires;" "    (void)slot;"
mutate "L2 loop: the ECU's width is never handed to the wheel" $L2LOOP \
    "ecu_wheel_set_width(&l->wheel, ecu_width_ticks(&l->ecu));" "(void)0;"
mutate "L2 observables: misplaced always 0" $L2ACC \
    "obs(&out[1], OC_L2_OBS_MISPLACED, false, (double)l->plant.misplaced);" "obs(&out[1], OC_L2_OBS_MISPLACED, false, 0.0);"
mutate "L2 observables: no gap before the first injection" $L2ACC \
    "obs(&out[3], OC_L2_OBS_FIRST_INJECTION_REV, !l->first_injection_seen, l->first_injection_rev);" "obs(&out[3], OC_L2_OBS_FIRST_INJECTION_REV, false, l->first_injection_rev);"
mutate "L2 observables: another node's EEC1 is taken as the ECU's" $L2ACC \
    "if (src == ecu && j1939_decode_eec1(&jf, &m)) {" "if (j1939_decode_eec1(&jf, &m)) {"
mutate "engine ECU: stale speed requests never time out" $ECU \
    "age_ms <= p->request_timeout_ms" "(age_ms <= p->request_timeout_ms || true)"
mutate "engine ECU: overspeed never trips" $ECU \
    "e->overspeed_tripped = true;" "e->overspeed_tripped = false;"
mutate "engine ECU: overspeed trip not latched until standstill" $ECU \
    "} else if (e->overspeed_tripped && rpm < ECU_STOPPED_RPM) {" "} else if (e->overspeed_tripped) {"
mutate "engine ECU: fuel below synchronisation speed" $ECU \
    "fuel = (rpm >= p->fuel_enable_rpm) ? p->start_fuel_pct : 0.0;" "fuel = p->start_fuel_pct;"
mutate "engine ECU: stall not detected" $ECU \
    "if (rpm < p->stall_rpm) {" "if (false) {"
mutate "engine ECU: speed requests not clamped to the governed range" $ECU \
    "clamp(e->request.speed_rpm, p->low_idle_rpm, p->high_idle_rpm)" "e->request.speed_rpm"
mutate "controller: engine status timeout ignored" $MC \
    "if (!status_fresh) {" "if (false) {"
mutate "controller: overspeed ignored" $MC \
    "} else if (c->engine_rpm > p->overspeed_rpm) {" "} else if (false) {"
mutate "controller: never checks that the engine honours the override" $MC \
    "} else if (override_rejected(c, now_ms)) {" "} else if (false) {"
mutate "controller: pump stays commanded outside RUN" $MC \
    "c->pump_cmd_pct = run ? hoist_pct : 0.0f;" "c->pump_cmd_pct = hoist_pct;"
mutate "controller: override kept outside RUN" $MC \
    ".override_mode = run ? J1939_OVERRIDE_SPEED : J1939_OVERRIDE_DISABLED," ".override_mode = J1939_OVERRIDE_SPEED,"
mutate "controller: speed request not slew-limited" $MC \
    "c->requested_rpm += clampf(c->target_rpm - c->requested_rpm, -max_delta, max_delta);" \
    "c->requested_rpm = c->target_rpm; (void)max_delta;"
mutate "controller: operator target not clamped to the governed range" $MC \
    "? clampf(c->op.target_speed_rpm, p->request_min_rpm, p->request_max_rpm)" "? c->op.target_speed_rpm"
mutate "codec: 16-bit values do not saturate" portable/j1939/src/j1939_scaling.h \
    "const float raw = j1939_clampf((value - offset) / resolution, 0.0f, (float)J1939_U16_MAX_VALID);" \
    "const float raw = (value - offset) / resolution;"
mutate "codec: 'not available' decoded as a value" portable/j1939/src/j1939_scaling.h \
    "if (raw <= J1939_U16_MAX_VALID) {" "if (true) {"
# The parser now lives in open-tick, whose own mutation check covers it. This
# one breaks open-crank's binding to it instead.
mutate "scenario: events never reach the bench's signals" sim/runtime/src/bench.c \
    "oc_signals_set((OcSignals *)ctx, (OcSignalId)signal, value);" "(void)ctx; (void)signal; (void)value;"
mutate "controller: after a watchdog restart it starts in WAIT_ENGINE" $MC \
    "    c->state = MC_STATE_FAULT;
    c->fault = MC_FAULT_WATCHDOG_RESET;" "    c->fault = MC_FAULT_NONE;"
mutate "controller: a button held through a watchdog restart counts as a press" $MC \
    "c->reset_was_pressed = true; /* a button held through the restart is not a new press */" "(void)0;"
mutate "codec: DM1 drops the SPN's high bits" portable/j1939/src/j1939_diag.c \
    "((uint32_t)((p[2] >> 5U) & 0x07U) << 16U)" "0U"
mutate "codec: BAM accepts a packet out of sequence" portable/j1939/src/j1939_diag.c \
    "if (late || (seq != rx->next_seq)) {" "if (late) {"
mutate "codec: BAM ignores the T1 timeout" portable/j1939/src/j1939_diag.c \
    "if (late || (seq != rx->next_seq)) {" "if (seq != rx->next_seq) {"
mutate "controller: limp-home pump limit steps instead of ramping" $MC \
    "c->pump_limit_pct += clampf(limit_target - c->pump_limit_pct, -limit_step, limit_step);" "c->pump_limit_pct = limit_target; (void)limit_step;"
mutate "controller: limp-home does not cap the requested speed" $MC \
    "c->target_rpm = p->limp_rpm; /* limp-home; the slew limit makes the change smooth */" "(void)0;"
mutate "controller: the red stop lamp does not block a new RUN" $MC \
    "if (status_fresh && (c->engine_rpm >= p->running_rpm) && !c->engine_red_stop) {" "if (status_fresh && (c->engine_rpm >= p->running_rpm)) {"
# v0.8: anti-stall, the power cap, the pump ramp and the work speed (SR-36, SR-37).
mutate "controller: no anti-stall (SR-36)" $MC \
    "const float as_target = c->as_engaged ? p->as_floor_pct : 100.0f;" "const float as_target = 100.0f;"
mutate "controller: anti-stall without hysteresis (SR-36)" $MC \
    "} else if (!governing || (deficit_rpm < p->as_off_rpm)) {" "} else if (!governing || (deficit_rpm < p->as_on_rpm)) {"
mutate "controller: anti-stall engages with no pump to unload" $MC \
    "if (governing && (deficit_rpm > p->as_on_rpm) && (c->pump_cmd_pct > 0.0f)) { /* a pump to unload */" "if (governing && (deficit_rpm > p->as_on_rpm)) {"
mutate "controller: anti-stall's limit steps instead of moving at its rates (SR-36)" $MC \
    "c->as_limit_pct += clampf(as_target - c->as_limit_pct, -p->as_down_pct_per_s * dt_s, p->as_up_pct_per_s * dt_s);" "c->as_limit_pct = as_target;"
mutate "controller: the power cap ignored" $MC \
    "c->pump_limit_eff_pct = minf(minf(c->pump_limit_pct, c->as_limit_pct), c->power_cap_pct);" "c->pump_limit_eff_pct = minf(c->pump_limit_pct, c->as_limit_pct);"
mutate "controller: the power cap reads the full-load curve wrongly" $MC \
    "nm = p->full_load_nm[i - 1U] + (f * (p->full_load_nm[i] - p->full_load_nm[i - 1U]));" "nm = p->full_load_nm[i];"
mutate "controller: the limit does not win over the lever (SR-37)" $MC \
    "hoist_pct = c->pump_limit_eff_pct; /* the limit wins over the lever (SR-37) */" "(void)0;"
mutate "controller: no pump ramp" $MC \
    "    if (hoist_pct > rise_max) {
        hoist_pct = rise_max;
    }" "    (void)rise_max;"
mutate "controller: no work speed" $MC \
    "if (flow_asked && (c->target_rpm < p->work_rpm)) {" "if (false && flow_asked) {"
mutate "codec: TSC1 checksum not written" portable/j1939/src/j1939.c \
    "f->data[7] = (uint8_t)((uint8_t)(j1939_tsc1_checksum(f, counter) << 4U) | counter);" "f->data[7] = counter;"
mutate "codec: TSC1 checksum leaves out the identifier" portable/j1939/src/j1939.c \
    "sum += (f->id >> 24U) & 0xFFU;" "sum = (uint32_t)counter & 0x0FU; for (uint32_t k = 0U; k < 7U; k++) { sum += (uint32_t)f->data[k]; }"
mutate "four-stroke: the engine ECU accepts a TSC1 with a wrong checksum" sim/runtime/src/engine_four_stroke.c \
    "if (!tsc1->checksum_valid || repeated) {" "if (repeated) {"
mutate "four-stroke: the engine ECU accepts a repeated TSC1 counter" sim/runtime/src/engine_four_stroke.c \
    "if (!tsc1->checksum_valid || repeated) {" "if (!tsc1->checksum_valid) {"
mutate "oracle: tsc1_intact ignores the counter" sim/accept/src/accept.c \
    "(tsc1.checksum_valid && next) ? 1.0 : 0.0" "(tsc1.checksum_valid || !next) ? 1.0 : 0.0"

# J1939-81 (portable/j1939/src/j1939_81.c, docs/bus-interface.md "Address claiming")
J81=portable/j1939/src/j1939_81.c
mutate "J1939-81: the higher NAME wins" $J81 \
    "    return a < b;" "    return a > b;"
mutate "J1939-81: a NAME wins against itself" $J81 \
    "    return a < b;" "    return a <= b;"
mutate "J1939-81: the manufacturer code one bit off" $J81 \
    "#define NAME_MANUFACTURER_SHIFT 21U" "#define NAME_MANUFACTURER_SHIFT 22U"
mutate "J1939-81: the NAME sent most significant byte first" $J81 \
    "        f->data[i] = (uint8_t)((name >> shift) & 0xFFU);" "        f->data[i] = (uint8_t)((name >> (56U - shift)) & 0xFFU);"
mutate "J1939-81: Cannot Claim sent from the global address" $J81 \
    "    j1939_encode_address_claimed(name, J1939_ADDR_NULL, f);" "    j1939_encode_address_claimed(name, J1939_ADDR_GLOBAL, f);"
mutate "J1939-81: a Request's third byte ignored" $J81 \
    "| ((uint32_t)f->data[2] << 16);" ";"
mutate "J1939-81: a short Address Claimed accepted" $J81 \
    "    const bool ok = j1939_frame_is(f, J1939_PGN_ADDRESS_CLAIMED);" "    const bool ok = j1939_id_pgn(f->id) == J1939_PGN_ADDRESS_CLAIMED;"

# J1939-81 in the simulated engines (sim/runtime/src/engine_four_stroke.c since
# v0.6, bench.c in v0.5): one per claiming rule, caught by
# tests/test_two_engines.c or the two-engine scenarios.
BENCH=sim/runtime/src/engine_four_stroke.c
mutate "bench: in a conflict the higher NAME keeps the address" $BENCH \
    "    if (j1939_name_wins(e->name, name)) {" "    if (!j1939_name_wins(e->name, name)) {"
mutate "bench: the loser sends no Cannot Claim" $BENCH \
    "        e->cannot_claim_due = true;
    }" "        e->cannot_claim_due = false;
    }"
mutate "bench: a Request for Address Claimed is not answered" $BENCH \
    "        (dest == J1939_ADDR_GLOBAL || dest == e->ecu_params.source_address)) {
        e->claim_due = true;" "        (dest == J1939_ADDR_GLOBAL || dest == e->ecu_params.source_address)) {
        e->claim_due = false;"
mutate "bench: no 250 ms wait after the claim" $BENCH \
    "(uint32_t)(t - e->claim_ms) >= OC_BENCH_CLAIM_WAIT_MS" "true"
mutate "bench: an engine that lost its address still takes TSC1" $BENCH \
    "    return !e->machine->address_claiming || e->claim == OC_CLAIM_WAITING || e->claim == OC_CLAIM_CLAIMED;" "    return !e->machine->address_claiming || e->claim != OC_CLAIM_NONE;"
mutate "bench: engine A shows engine B's red stop lamp" $BENCH \
    "        e = (EngineSig){ s->key_on, s->start, s->fault_engine_tx_lost, s->fault_engine_dtc_red," "        e = (EngineSig){ s->key_on, s->start, s->fault_engine_tx_lost, s->fault_engine_dtc_red || s->engine[1].fault_engine_dtc_red,"
mutate "bench: engines C and D answer to engine B's signals" $BENCH \
    "        const OcEngineSignals *n = &s->engine[(i < OC_SIG_MAX_ENGINES) ? i : (OC_SIG_MAX_ENGINES - 1U)];" "        const OcEngineSignals *n = &s->engine[1];"

# Machines of up to four engines (v0.7), caught by tests/test_four_engines.c
# and tests/test_engine_ecu.c.
mutate "signals: engine3.* and engine4.* set engine B's signals" sim/runtime/src/signals.c \
    "        OcEngineSignals *e = &s->engine[i];" "        OcEngineSignals *e = &s->engine[1];"
mutate "bench: every engine after A takes engine B's link faults" $VBENCH \
    "(i == 0U) ? &b->sig.link_engine : &b->sig.engine[i].link" "(i == 0U) ? &b->sig.link_engine : &b->sig.engine[1].link"
mutate "engine ECU: no fallback speed, always low idle" $ECU \
    "        e->target_rpm = clamp(p->fallback_rpm, p->low_idle_rpm, p->high_idle_rpm);" "        e->target_rpm = p->low_idle_rpm;"

# The electrical plant (v0.7): sim/elec behind the load port, caught by
# tests/test_elec.c.
ELEC=sim/elec/src/elec.c
mutate "elec: no angles, so no synchronising power" $ELEC \
    "        s->theta_rad[i] = wrap(s->theta_rad[i] + (s->speed_pu[i] - 1.0) * w_rated * dt);" \
    "        s->theta_rad[i] = wrap(s->theta_rad[i]);"
mutate "elec: angles from the speeds of the step before (not symplectic)" $ELEC \
    "        s->speed_pu[i] = in->rpm[i] / p->rated_rpm;
        s->theta_rad[i] = wrap(s->theta_rad[i] + (s->speed_pu[i] - 1.0) * w_rated * dt);" \
    "        s->theta_rad[i] = wrap(s->theta_rad[i] + (s->speed_pu[i] - 1.0) * w_rated * dt);
        s->speed_pu[i] = in->rpm[i] / p->rated_rpm;"
mutate "elec: no damping power" $ELEC \
    "            s->gen_kw[i] = ps * delta + pd * (s->speed_pu[i] - s->bus_speed_pu);" \
    "            s->gen_kw[i] = ps * delta;"
mutate "elec: a breaker closes at once" $ELEC \
    "            if (s->closing_ms[i] >= p->breaker_close_ms) {" "            if (true) {"
mutate "elec: the synchronism check ignores the slip" $ELEC \
    "        ok = (fabs(slip_hz) <= p->sync_max_slip_hz) && (fabs(angle_deg) <= p->sync_max_angle_deg);" \
    "        ok = fabs(angle_deg) <= p->sync_max_angle_deg;"
mutate "elec: the synchronism check ignores the angle" $ELEC \
    "        ok = (fabs(slip_hz) <= p->sync_max_slip_hz) && (fabs(angle_deg) <= p->sync_max_angle_deg);" \
    "        ok = fabs(slip_hz) <= p->sync_max_slip_hz;"
mutate "elec: onto a dead bus at any speed" $ELEC \
    "        ok = !any_closing(s) && (fabs(s->speed_pu[i] - 1.0) * 100.0 <= p->dead_bus_max_dev_pct);" \
    "        ok = !any_closing(s);"
mutate "elec: two sets onto a dead bus at once" $ELEC \
    "        ok = !any_closing(s) && (fabs(s->speed_pu[i] - 1.0) * 100.0 <= p->dead_bus_max_dev_pct);" \
    "        ok = fabs(s->speed_pu[i] - 1.0) * 100.0 <= p->dead_bus_max_dev_pct;"
mutate "elec: reverse power trips at once" $ELEC \
    "            if (s->reverse_ms[i] >= p->reverse_power_ms) {" "            if (true) {"
mutate "elec: no reverse-power trip" $ELEC \
    "        if (s->breaker[i] == ELEC_BREAKER_CLOSED && s->gen_kw[i] < reverse_kw) {" \
    "        if (false) {"
mutate "elec: no pole-slip trip" $ELEC \
    "            if (fabs(delta) > ELEC_POLE_SLIP_RAD && slipped == n) {" "            if (false) {"
mutate "elec: the shaft power ignores the generator's efficiency" $ELEC \
    "((kw >= 0.0) ? (kw / p->efficiency) : (kw * p->efficiency))" "kw"
mutate "elec: the load does not follow the frequency" $ELEC \
    "    double load = at_rated * (1.0 + p->load_freq_factor * (s->bus_speed_pu - 1.0));" \
    "    double load = at_rated;"
mutate "elec: shedding sheds nothing" $ELEC \
    "    const double at_rated = in->essential_kw + (s->shed ? 0.0 : in->nonessential_kw);" \
    "    const double at_rated = in->essential_kw + in->nonessential_kw;"
mutate "elec: no overload reported" $ELEC \
    "    s->overload = load > (double)m * rated_kw;" "    s->overload = false;"
mutate "elec: no torque floor at low speed" $ELEC \
    "        if (w < min_w) {
            w = min_w;
        }" "        if (w < 0.0) {
            w = min_w;
        }"
mutate "elec: no overload trip" $ELEC \
    "    if (overload_trip(s, p, n, dt_ms)) {" "    if (false) {"
mutate "elec: the overload trip does not wait for its delay" $ELEC \
    "    if (s->overload_ms < p->overload_ms) {" "    if (false) {"
mutate "elec: the overload trip at the rating, not its setting" $ELEC \
    "    const double setting_kw = p->overload_pct / 100.0 * (double)closed * elec_rated_kw(p);" \
    "    const double setting_kw = (double)closed * elec_rated_kw(p);"
mutate "elec: the overload trip opens the first set, not the most loaded" $ELEC \
    "            if (most == n || s->gen_kw[i] > s->gen_kw[most]) {" "            if (most == n) {"
mutate "elec: the overload delay does not start over when the load dips" $ELEC \
    "        s->overload_ms = 0U;
        return false;" "        return false;"

# The switchboard on the bus (v0.7 step 3): open-crank's power management
# interface, caught by tests/test_switchboard.c and tests/test_oc_ep_msgs.c.
SB=sim/runtime/src/switchboard.c
EPCODEC=portable/j1939/src/oc_ep_msgs.c
mutate "ep codec: any checksum matches" $EPCODEC \
    "    return j1939_tsc1_checksum(f, counter) == received;" "    (void)received; return true;"
mutate "switchboard: a wrong checksum is taken" $SB \
    "    if (!oc_ep_breaker_checksum_ok(f) || repeated) {" "    if (repeated) {"
mutate "switchboard: a repeated counter is taken" $SB \
    "    const bool repeated = sb->counter_seen && (m.counter == sb->last_counter);" "    const bool repeated = false;"
mutate "switchboard: an open order on an open breaker clears its last event" $SB \
    "    } else if (order == OC_EP_ORDER_OFF && now != ELEC_BREAKER_OPEN) {" "    } else if (order == OC_EP_ORDER_OFF) {"
mutate "switchboard: the shed order is ignored" $SB \
    "        oc_load_elec_shed(elec, true);" "        /* mutated */"
mutate "switchboard: generator N's frame one step early, with the status" $SB \
    "            if (phase == (uint32_t)(i + 1U) * step_ms) {" "            if (phase == (uint32_t)i * step_ms) {"
mutate "switchboard: the status never reports a blackout" $SB \
    "    m.blackout = s->blackout;" "    m.blackout = false;"
mutate "switchboard: fault.switchboard_tx_lost is ignored" $SB \
    "    if (sig->fault_switchboard_tx_lost) {" "    if (false) {"
mutate "bench: the switchboard's link takes no faults" sim/runtime/src/bench.c \
    "        otk_link_set_faults(&b->switchboard.link, &b->sig.link_switchboard);" "        /* mutated */"
mutate "bench: the PMS's orders never reach the switchboard" sim/runtime/src/bench.c \
    "    } else if (b->switchboard.cfg != NULL && oc_switchboard_rx(&b->switchboard, elec_load(b), b->n_engines, f)) {" \
    "    } else if (false) {"
mutate "load port: the switchboard's close signals are ignored" sim/runtime/src/load.c \
    "            elec_order_breaker(&e->state, e->params, i, sig->elec_close[i]);" "            /* mutated */"
mutate "load port: the generators load no engine" sim/runtime/src/load.c \
    "            torque[i] = e->state.torque_nm[i];" "            torque[i] = 0.0;"
mutate "loop: power runs the machine controller" sim/runtime/src/loop.c \
    "        dut = OC_LOOP_DUT_PMS;" "        dut = OC_LOOP_DUT_MC;"

# The reference PMS (portable/pms_ctrl, v0.7 step 4): at least one per
# requirement SR-26 to SR-35, caught by tests/test_pms_ctrl.c, test_elec.c or
# scenarios/power/; then the set panels, the codec's set orders and the oracle.
PMS=portable/pms_ctrl/src/pms_ctrl.c
mutate "PMS: the breaker order's counter never moves (SR-26)" $PMS \
    "        c->breaker_counter = (uint8_t)((uint8_t)(c->breaker_counter + 1U) & 0x0FU);" "        /* mutated */"
mutate "PMS: a close without the switchboard's permission (SR-27)" $PMS \
    "    if (pms_gen_fresh(c, s, now_ms) && s->gen.close_permitted) {" "    if (pms_gen_fresh(c, s, now_ms)) {"
mutate "PMS: a close at any phase angle (SR-27)" $PMS \
    "(s->gen.angle_deg >= p->sync_angle_min_deg) &&" "true &&"
mutate "PMS: two sets close onto the dead bus at once (SR-27)" $PMS \
    "            } else if (!pms_count(c).closing && pms_may_close(c, i, now_ms)) {" \
    "            } else if (pms_may_close(c, i, now_ms)) {"
mutate "PMS: a set's TSC1 counter never moves (SR-28)" $PMS \
    "    s->tsc1_counter = (uint8_t)((uint8_t)(s->tsc1_counter + 1U) & 0x0FU); /* SPN 4206: 15 wraps to 0 */" \
    "    /* mutated */"
mutate "PMS: sets 3 and 4 get no TSC1 (SR-28)" $PMS \
    "    const uint32_t base = (c->step_count % 2U) * 2U;" "    const uint32_t base = 0U;"
mutate "PMS: nothing shed on a blackout (SR-29)" $PMS \
    "    const bool blackout_edge = c->status.blackout && !c->was_blackout;" "    const bool blackout_edge = false;"
mutate "PMS: no frequency trim (SR-30)" $PMS \
    "        c->trim_rpm += p->freq_ki_rpm_per_hz_s * (p->rated_hz - c->status.bus_hz) * dt_s;" "        /* mutated */"
mutate "PMS: no load sharing (SR-30)" $PMS \
    "            s->share_rpm += p->share_ki_rpm_per_pu_s * ((mean_kw - s->gen.kw) / p->rated_kw) * dt_s;" \
    "            /* mutated */"
mutate "PMS: no standby start on load (SR-31)" $PMS \
    "    const bool heavy = load > (pms_rating_kw(c, n.online) * p->start_load_pct / PMS_PCT);" \
    "    const bool heavy = false;"
mutate "PMS: no set stopped on a light load (SR-31)" $PMS \
    "            pms_enter(&c->set[last], PMS_SET_UNLOADING, now_ms);" "            /* mutated */"
mutate "PMS: nothing shed on a set lost (SR-32)" $PMS \
    "        const bool set_lost = tripped || status_lost;" "        const bool set_lost = false;"
mutate "PMS: a connected set's lost engine status goes unseen (SR-32)" $PMS \
    "        const bool lost = connected && !pms_fresh(s->eec1_seen, s->eec1_ms, now_ms, c->p->eec1_timeout_ms);" \
    "        const bool lost = false;"
mutate "PMS: its DM1 never lights the amber lamp (SR-33)" $PMS \
    "    dm1.amber_warning = alarm ? J1939_LAMP_ON : J1939_LAMP_OFF;" "    dm1.amber_warning = J1939_LAMP_OFF;"
mutate "PMS: it decides on a stale switchboard status (SR-34)" $PMS \
    "    if (c->status_seen && !c->switchboard_lost) {" "    if (c->status_seen) {"
mutate "PMS: a set that ignores its TSC1 is never out of control (SR-35)" $PMS \
    "            s->control_lost = true;" "            s->control_lost = false;"
mutate "switchboard: a set's start or stop order is ignored" $SB \
    "        set_order(&sb->panel[i], m.set[i]);" "        /* mutated */"
mutate "switchboard: a held start is never released" $SB \
    "            if (rpm[i] >= running_rpm[i] || panel->held_ms > hold_limit_ms[i]) {" "            if (false) {"
mutate "switchboard: a held start is released only once the engine runs" $SB \
    "            if (rpm[i] >= running_rpm[i] || panel->held_ms > hold_limit_ms[i]) {" \
    "            if (rpm[i] >= running_rpm[i]) {"
mutate "switchboard: a stop order does not cut the key" $SB \
    "        *key_on = *key_on && !panel->stopped;" "        (void)key_on;"
mutate "ep codec: the set orders are not encoded" $EPCODEC \
    "    f->data[2] = sets;" "    f->data[2] = 0xFFU;"
mutate "oracle: a close without permission goes unseen" sim/accept/src/accept_power.c \
    "            if (m.breaker[i] == OC_EP_ORDER_ON && !(a->gen_seen[i] && a->gen_permitted[i])) {" "            if (false) {"
mutate "oracle: open-crank-accept-loop does not read what the PMS receives" platforms/host/accept_loop_main.c \
    "        for (size_t i = 0; reads_rx && i < otk_can_queue_count(&g_loop.dut_rx); i++) {" \
    "        for (size_t i = 0; false && i < otk_can_queue_count(&g_loop.dut_rx); i++) {"

# J1939-81 in the reference controller (portable/machine_ctrl, v0.5): one per
# claiming rule, caught by tests/test_mc_claim.c, tests/test_two_engines.c or
# the two-engine scenarios.
mutate "controller: its engine's Cannot Claim does not unbind it" $MC \
    "            set_engine_address(c, src); /* Cannot Claim comes from J1939_ADDR_NULL: unbound */" \
    "            if (src != J1939_ADDR_NULL) { set_engine_address(c, src); }"
mutate "controller: another NAME at its engine's address does not unbind it" $MC \
    "            set_engine_address(c, J1939_ADDR_NULL); /* another NAME took the engine's address */" \
    "            /* mutated */"
mutate "controller: it follows any NAME's claim" $MC \
    "        if (name == p->engine_name) {" "        if (name != 0U) {"
mutate "controller: TSC1 while unbound" $MC \
    "    if (may_send && bound && (n < cap)) {" "    if (may_send && (n < cap)) {"
mutate "controller: no 250 ms wait after its claim" $MC \
    "elapsed(now_ms, c->claim_ms, MC_CLAIM_WAIT_MS)" "true"
mutate "controller: in a conflict for 0x27 the higher NAME keeps it" $MC \
    "            if (j1939_name_wins(p->name, name)) {" "            if (!j1939_name_wins(p->name, name)) {"
mutate "controller: a Request for Address Claimed is not answered" $MC \
    "            } else if (c->claim_started) {
                c->claim_due = true;" "            } else if (c->claim_started) {
                c->claim_due = false;"
mutate "controller: it keeps transmitting after losing 0x27" $MC \
    "        may_send = c->claim_wait_over && !c->own_address_lost;" "        may_send = c->claim_wait_over;"
mutate "controller: unbound in RUN is no fault" $MC \
    "        if (!bound) {
            enter_fault(c, MC_FAULT_ENGINE_ADDRESS_LOST);
        } else if (!status_fresh) {" "        if (!status_fresh) {"

# The machine crane in the reference controller (portable/machine_ctrl, v0.9):
# its load moment limiter, flow sharing and speed with flow, caught by
# tests/test_crane_ctrl.c.
mutate "crane: the LMB's stop cuts nothing" $MC \
    "    if (c->lmb == OC_CRANE_LMB_STOP) { /* cut what increases the load moment (SR-38), at once */" "    if (false) {"
mutate "crane: the LMB's stop does not cut hoisting up" $MC \
    "        lever[0] = 0.0f; /* hoisting up */" "        /* mutated */"
mutate "crane: the LMB's stop does not cut luffing down" $MC \
    "        lever[1] = 0.0f; /* luffing down */" "        /* mutated */"
mutate "crane: the LMB's stop does not cut telescoping out" $MC \
    "        lever[2] = 0.0f; /* telescoping out */" "        /* mutated */"
mutate "crane: stale sensors do not stop the LMB" $MC \
    "const bool fresh = c->sensors_seen && !elapsed(now_ms, c->sensors_ms, MC_CRANE.sensors_timeout_ms + 1U);" \
    "const bool fresh = c->sensors_seen;"
mutate "crane: the cylinder's pressure not available does not stop the LMB" $MC \
    "c->lmb_valid = fresh && s->luff_valid && s->boom_valid && s->cylinder_valid;" \
    "c->lmb_valid = fresh && s->luff_valid && s->boom_valid;"
mutate "crane: the boom's own moment counted as load" $MC \
    "load_t = (moment - boom) / (g * 1000.0f * arm);" "load_t = moment / (g * 1000.0f * arm); (void)boom;"
mutate "crane: the chart's largest load ignored" $MC \
    "const float chart_t = minf(chart_at(MC_CRANE.chart_most_t, s->boom_m)," "const float chart_t = minf(1.0e9f,"
mutate "crane: no warning" $MC \
    "        } else if (c->lmb_pct >= MC_CRANE.warn_pct) {" "        } else if (false) {"
mutate "crane: stale levers still move the crane" $MC \
    "const bool levers_fresh = c->levers_seen && !elapsed(now_ms, c->levers_ms, c->p->operator_timeout_ms + 1U);" \
    "const bool levers_fresh = c->levers_seen;"
mutate "crane: no dead band" $MC \
    "        if (absf(lever) < MC_CRANE.deadband_pct) {" "        if (false) {"
mutate "crane: no speed with flow" $MC \
    "        c->target_rpm = crane_rpm; /* speed with flow (v0.9) */" "        /* mutated */"
mutate "crane: speed with flow above flow_rpm_max" $MC \
    "return minf(((asked_lpm * 1000.0f) / MC_CRANE.pump_cc_rev) * MC_CRANE.flow_rpm_margin, MC_CRANE.flow_rpm_max);" \
    "return ((asked_lpm * 1000.0f) / MC_CRANE.pump_cc_rev) * MC_CRANE.flow_rpm_margin; (void)demand;"
mutate "crane: the flow not limited to the pump's" $MC \
    "float flow = minf(c->crane_demand_lpm, (pump_lpm * c->pump_limit_eff_pct) / 100.0f);" \
    "float flow = c->crane_demand_lpm;"
mutate "crane: the flow not ramped" $MC \
    "flow = minf(flow, c->crane_flow_lpm + (ramp_lpm_per_s * dt_s)); /* rises at most at the ramp; a release is eased in the levers */" \
    "(void)ramp_lpm_per_s;"
# v1.0, F-102: the ease-down at a release (SR-42), caught by tests/test_crane_ctrl.c.
mutate "crane: a release falls at once (F-102)" $MC \
    "c->crane_lever_pct[i] = held ? ease_down(c->crane_lever_pct[i], lever, release_step) : lever; /* F-102 */" \
    "c->crane_lever_pct[i] = lever; (void)release_step;"
mutate "crane: a release never falls (F-102)" $MC \
    "const float release_step = MC_CRANE.release_pct_per_s * dt_s;" "const float release_step = 0.0f * dt_s;"
mutate "crane: a reversed lever eased through 0" $MC \
    "const float floor_pct = (lever > 0.0f) ? lever : 0.0f;" "const float floor_pct = lever;"
mutate "crane: a lost lever eased instead of at once" $MC \
    "c->crane_lever_pct[i] = held ? ease_down(c->crane_lever_pct[i], lever, release_step) : lever; /* F-102 */" \
    "c->crane_lever_pct[i] = ease_down(c->crane_lever_pct[i], lever, release_step); (void)held;"
mutate "crane: the LMB's cut eased instead of at once" $MC \
    "        lmb_cut(c->crane_lever_pct);" "        /* mutated */"
# SR-43, F-144: the cut held until the lever returns to neutral, caught by tests/test_crane_ctrl.c.
mutate "crane: the LMB's cut not held" $MC \
    "            c->lmb_held[i] = true;" "            /* mutated */"
mutate "crane: a stale lever releases the held cut" $MC \
    "        } else if (fresh && !that_way) {" "        } else if (!that_way) {"
mutate "crane: speed with flow from the eased levers" $MC \
    "return minf(((asked_lpm * 1000.0f) / MC_CRANE.pump_cc_rev) * MC_CRANE.flow_rpm_margin, MC_CRANE.flow_rpm_max);" \
    "return minf(((demand * 1000.0f) / MC_CRANE.pump_cc_rev) * MC_CRANE.flow_rpm_margin, MC_CRANE.flow_rpm_max);"
mutate "crane: the eased levers kept through FAULT" $MC \
    "            c->crane_lever_pct[i] = 0.0f; /* nothing eases down out of FAULT (F-102) */" "            /* mutated */"
mutate "crane: the spools not shared" $MC \
    "c->spool_pct[i] = c->crane_lever_pct[i] * share;" "c->spool_pct[i] = c->crane_lever_pct[i]; (void)share;"
mutate "crane: the spools kept outside RUN" $MC \
    "            c->spool_pct[i] = 0.0f;" "            /* mutated */"
mutate "crane: OC_CRANE_VALVES never sent" $MC \
    "    if (p->crane && may_send && (n < cap)) { /* v0.9: the crane's spools and its LMB */" "    if (false) {"
mutate "crane: the crane's frames taken without the crane" $MC \
    "    } else if (c->p->crane && crane_rx(c, f, now_ms)) {" "    } else if (crane_rx(c, f, now_ms)) {"

# J1939-81 in the reference ECU (portable/engine_ecu, v0.9), with
# address_claiming on: caught by tests/test_ecu.c.
mutate "reference ECU: no Address Claimed at power-on" $ECU2 \
    "            e->claim_due = true;
        }
        if (e->cannot_claim_due && (n < cap)) {" "        }
        if (e->cannot_claim_due && (n < cap)) {"
mutate "reference ECU: EEC1 before the 250 ms wait" $ECU2 \
    "        may_send = e->claim_wait_over && !e->address_lost;" "        may_send = !e->address_lost;"
mutate "reference ECU: it keeps sending after losing its address" $ECU2 \
    "        may_send = e->claim_wait_over && !e->address_lost;" "        may_send = e->claim_wait_over;"
mutate "reference ECU: in a conflict the higher NAME keeps the address" $ECU2 \
    "            if (j1939_name_wins(p->name, name)) {" "            if (!j1939_name_wins(p->name, name)) {"
mutate "reference ECU: a Request for Address Claimed is not answered" $ECU2 \
    "        if (!e->address_lost && e->claim_started && ((to == J1939_ADDR_GLOBAL) || (to == p->source_address))) {
            e->claim_due = true;" "        if (!e->address_lost && e->claim_started && ((to == J1939_ADDR_GLOBAL) || (to == p->source_address))) {
            e->claim_due = false;"
mutate "reference ECU: no Cannot Claim on a lost conflict" $ECU2 \
    "            j1939_encode_cannot_claim(p->name, &out[n]);
            n++;" "            (void)out;"
mutate "reference ECU: it takes TSC1 after losing its address" $ECU2 \
    "    if (e->p->address_claiming && (e->address_lost || claim_rx(e, f))) {" \
    "    if (e->p->address_claiming && claim_rx(e, f)) {"

# v1.0, F-99: EEC1's torque in the reference ECU as J1939 defines it, caught by tests/test_ecu.c.
mutate "reference ECU: EEC1's torque is the fuel again (F-99)" $ECU2 \
    "const float torque = torque_known ? torque_pct(p, fuel, rpm) : 0.0f; /* F-99: J1939's meaning */" \
    "const float torque = torque_known ? fuel : 0.0f;"
mutate "reference ECU: EEC1's torque without friction (F-99)" $ECU2 \
    "return nm + p->friction_c0_nm + (p->friction_c1_nm_per_rpm * rpm);" "return nm;"
mutate "reference ECU: EEC1's torque over a wrong reference (F-99)" $ECU2 \
    "return (fuel_pct * full_load_indicated_nm(p, rpm)) / p->reference_torque_nm;" \
    "return (fuel_pct * full_load_indicated_nm(p, rpm)) / 1500.0f;"

# v1.1: the external crane's half of the link (OC_LOAD_EXTERNAL), caught by tests/test_crane_external.c.
mutate "external: the luffing pressure from the rope's pull" $EXT \
    "          positive(e->force[CRANE_LUFF]) / crane_disp_m3(p, CRANE_LUFF) / EXT_PA_PER_BAR," \
    "          positive(e->force[CRANE_HOIST]) / crane_disp_m3(p, CRANE_LUFF) / EXT_PA_PER_BAR,"
mutate "external: the speed target without the share" $EXT \
    "out[(2U * i)] = moving ? (u[i] * crane_full_speed(p, a) * s->share) : 0.0;" \
    "out[(2U * i)] = moving ? (u[i] * crane_full_speed(p, a)) : 0.0;"
mutate "external: a stalled movement keeps its speed target" $EXT \
    "        const bool moving = !s->stalled[i];" "        const bool moving = true;"
mutate "external: a brake valve holds no more than relief minus the margin" $EXT \
    "out[(2U * i) + 1U] = (raising ? pmax_pa : hold_pa) * crane_disp_m3(p, a);" \
    "out[(2U * i) + 1U] = pmax_pa * crane_disp_m3(p, a);"
mutate "external: a failed exchange is forgotten" $EXT \
    "    if (e->failed || e->exchange == NULL || !e->exchange(e->ctx, out, in)) {" \
    "    if (e->exchange == NULL || !e->exchange(e->ctx, out, in)) {"
mutate "external: no peer is no failure" $EXT \
    "    if (e->failed || e->exchange == NULL || !e->exchange(e->ctx, out, in)) {" \
    "    if (e->exchange != NULL && !e->exchange(e->ctx, out, in)) {"
mutate "external: the sensor's cylinder is the kinematic plant's" sim/runtime/src/crane_bus.c \
    "        .cylinder_bar = (float)(c->external ? s->cylinder_bar" "        .cylinder_bar = (float)(false ? s->cylinder_bar"

# The API check (tools/check_api.py, docs/api.md "How the contract is checked"): the
# reference's INPUT and the contract's headers agree, caught by api_snapshot.
mutate "API check: a contract header left out of the reference's INPUT" docs/api-reference/Doxyfile \
    "                         portable/pms_ctrl/include/opencrank/pms_ctrl.h \\
" ""

echo
if ((SHARD_N > 1)); then
    echo "shard $SHARD_I/$SHARD_N, of $index mutations in all:"
fi
echo "$killed mutations killed, $problems problems"
[[ $problems -eq 0 ]]
