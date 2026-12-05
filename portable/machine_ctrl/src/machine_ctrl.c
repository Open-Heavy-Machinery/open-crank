/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file machine_ctrl.c
 * @brief Reference Level 1 machine controller. See machine_ctrl.h.
 */

#include <opencrank/machine_ctrl.h>

const McParams MC_DEFAULT_PARAMS = {
    .source_address = OC_ADDR_MACHINE_CTRL,
    .engine_address = J1939_ADDR_ENGINE_1,
    .eec1_timeout_ms = 200U,
    .operator_timeout_ms = 200U,
    .run_confirm_ms = 500U,
    .override_confirm_ms = 500U,
    .running_rpm = 600.0f,
    .stall_rpm = 400.0f,
    .overspeed_rpm = 2300.0f,
    .request_min_rpm = 750.0f,
    .request_max_rpm = 2100.0f,
    .slew_rpm_per_s = 500.0f,
    .limp_rpm = 1200.0f,
    .limp_pump_pct = 50.0f,
    .limp_pump_rate_pct_per_s = 100.0f,
    .address_claiming = false,
    .name = MC_NAME_DEFAULT,
    .engine_name = MC_ENGINE_NAME_DEFAULT,
    .work_rpm = 1000.0f,
    .as_on_rpm = 120.0f,
    .as_off_rpm = 40.0f,
    .as_down_pct_per_s = 300.0f,
    .as_up_pct_per_s = 20.0f,
    .as_floor_pct = 20.0f,
    .pump_rate_pct_per_s = 50.0f,
    .pump_full_torque_nm = 743.0f,
    .full_load_rpm = { 600.0f, 1000.0f, 1350.0f, 1600.0f, 1900.0f, 2100.0f },
    .full_load_nm = { 950.0f, 1280.0f, 1450.0f, 1380.0f, 1200.0f, 1090.0f },
};

static float clampf(float v, float lo, float hi) {
    float r = v;
    if (!(v >= lo)) { /* NaN maps to lo */
        r = lo;
    } else if (v > hi) {
        r = hi;
    } else {
        /* within range */
    }
    return r;
}

static float minf(float a, float b) {
    return (a < b) ? a : b;
}

/* The engine's full-load brake torque at @p rpm: linear between the points, flat beyond the ends. */
static float full_load_nm(const McParams *p, float rpm) {
    float nm = p->full_load_nm[0];
    if (rpm >= p->full_load_rpm[MC_FULL_LOAD_POINTS - 1U]) {
        nm = p->full_load_nm[MC_FULL_LOAD_POINTS - 1U];
    } else {
        for (uint32_t i = 1U; i < MC_FULL_LOAD_POINTS; i++) {
            if ((rpm < p->full_load_rpm[i]) && (rpm > p->full_load_rpm[i - 1U])) {
                const float f = (rpm - p->full_load_rpm[i - 1U]) / (p->full_load_rpm[i] - p->full_load_rpm[i - 1U]);
                nm = p->full_load_nm[i - 1U] + (f * (p->full_load_nm[i] - p->full_load_nm[i - 1U]));
                break;
            }
            if (rpm >= p->full_load_rpm[i]) {
                nm = p->full_load_nm[i];
            }
        }
    }
    return nm;
}

/* The pump command that absorbs the engine's full-load torque at @p rpm at relief pressure, in %
 * (WO 2013/007120; LTM 1130-5.1's pump power control). The pressure is not on the bus: the worst case. */
static float power_cap_pct(const McParams *p, float rpm) {
    return (100.0f * full_load_nm(p, rpm)) / p->pump_full_torque_nm;
}

static bool elapsed(uint32_t now_ms, uint32_t since_ms, uint32_t span_ms) {
    return (uint32_t)(now_ms - since_ms) >= span_ms; /* wrap-safe */
}

void mc_init(McCtx *c, const McParams *p) {
    McCtx zero = { 0 };
    *c = zero;
    c->p = p;
    c->state = MC_STATE_WAIT_ENGINE;
    c->fault = MC_FAULT_NONE;
    c->controlling_address = J1939_ADDR_GLOBAL;
    c->target_rpm = p->request_min_rpm;
    c->requested_rpm = p->request_min_rpm;
    j1939_bam_rx_init(&c->engine_bam);
    c->pump_limit_pct = 100.0f;
    c->as_limit_pct = 100.0f;
    c->power_cap_pct = 100.0f;
    c->pump_limit_eff_pct = 100.0f;
    c->engine_sa = p->address_claiming ? J1939_ADDR_NULL : p->engine_address;
}

void mc_init_after_watchdog(McCtx *c, const McParams *p) {
    mc_init(c, p);
    c->state = MC_STATE_FAULT;
    c->fault = MC_FAULT_WATCHDOG_RESET;
    c->reset_was_pressed = true; /* a button held through the restart is not a new press */
}

/* The engine's lamps, from a DM1 (one frame or a reassembled BAM). */
static void take_dm1(McCtx *c, const uint8_t *data, size_t len) {
    J1939Dm1 dm1;
    if (j1939_decode_dm1(data, len, &dm1)) {
        c->engine_red_stop = dm1.red_stop == J1939_LAMP_ON;
        c->engine_amber = dm1.amber_warning == J1939_LAMP_ON;
    }
}

/* Diagnostics from the engine: DM1 in one frame, or DM1 in a BAM. */
static void handle_engine_diag(McCtx *c, const J1939Frame *f, uint32_t now_ms) {
    uint32_t pgn = 0U;
    if ((f->dlc == 8U) && (j1939_id_pgn(f->id) == J1939_PGN_DM1)) {
        take_dm1(c, f->data, 8U);
    } else if (j1939_bam_rx_frame(&c->engine_bam, f, now_ms, &pgn) && (pgn == J1939_PGN_DM1)) {
        take_dm1(c, c->engine_bam.buf, (size_t)c->engine_bam.size);
    } else {
        /* another engine message, or a BAM still arriving */
    }
}

/* What the controller knew of its engine belongs to that address only: a new
 * address, or none, starts from nothing. */
static void set_engine_address(McCtx *c, uint8_t sa) {
    if (sa != c->engine_sa) {
        c->engine_sa = sa;
        c->eec1_seen = false;
        c->controlling_address = J1939_ADDR_GLOBAL;
        c->engine_red_stop = false;
        c->engine_amber = false;
        j1939_bam_rx_init(&c->engine_bam);
    }
}

/* J1939-81 (address_claiming): Address Claimed, Cannot Claim and Requests.
 * True if the frame was one of them. */
static bool handle_claims(McCtx *c, const J1939Frame *f) {
    const McParams *p = c->p;
    uint64_t name = 0U;
    uint8_t src = 0U;
    uint32_t pgn = 0U;
    bool handled = true;
    if (j1939_decode_address_claimed(f, &name, &src)) {
        if (name == p->engine_name) {
            set_engine_address(c, src); /* Cannot Claim comes from J1939_ADDR_NULL: unbound */
        } else if ((src == c->engine_sa) && (src != J1939_ADDR_NULL)) {
            set_engine_address(c, J1939_ADDR_NULL); /* another NAME took the engine's address */
        } else {
            /* another node's claim */
        }
        if ((src == p->source_address) && (name != p->name) && !c->own_address_lost) {
            if (j1939_name_wins(p->name, name)) {
                c->claim_due = true; /* defend the address */
            } else {
                c->own_address_lost = true;
                c->claim_due = false;
                c->cannot_claim_due = true;
            }
        }
    } else if (j1939_decode_request(f, &pgn) && (pgn == J1939_PGN_ADDRESS_CLAIMED)) {
        const uint8_t dest = j1939_id_dest(f->id);
        if ((dest == J1939_ADDR_GLOBAL) || (dest == p->source_address)) {
            if (c->own_address_lost) {
                c->cannot_claim_due = true;
            } else if (c->claim_started) {
                c->claim_due = true;
            } else {
                /* the first claim is about to go out anyway */
            }
        }
    } else {
        handled = false;
    }
    return handled;
}

void mc_handle_frame(McCtx *c, const J1939Frame *f, uint32_t now_ms) {
    const uint8_t src = j1939_id_source(f->id);
    const bool from_engine = (src == c->engine_sa) && (src != J1939_ADDR_NULL);
    J1939Eec1 eec1;
    OcOperator op;

    if (c->p->address_claiming && handle_claims(c, f)) {
        /* network management, handled */
    } else if (from_engine && j1939_decode_eec1(f, &eec1)) {
        if (eec1.engine_speed_valid) { /* status without a valid speed is no status */
            c->eec1_seen = true;
            c->eec1_ms = now_ms;
            c->engine_rpm = eec1.engine_speed_rpm;
            c->controlling_address = eec1.controlling_address;
        }
    } else if (from_engine) {
        handle_engine_diag(c, f, now_ms);
    } else if (oc_decode_operator(f, &op)) {
        c->operator_seen = true;
        c->operator_ms = now_ms;
        c->op = op;
        if (op.fault_reset_pressed && !c->reset_was_pressed) {
            c->reset_requested = true; /* act on the press, not on holding it */
        }
        c->reset_was_pressed = op.fault_reset_pressed;
    } else {
        /* not for us */
    }
}

void mc_clear_fault(McCtx *c) {
    c->reset_requested = true;
}

static void enter_fault(McCtx *c, McFault fault) {
    c->state = MC_STATE_FAULT;
    c->fault = fault;
}

static void enter_run(McCtx *c) {
    c->state = MC_STATE_RUN;
    c->requested_rpm = clampf(c->engine_rpm, c->p->request_min_rpm, c->p->request_max_rpm);
    c->override_mismatch = false;
}

/* While RUN: the engine must show this controller in control (SPN 1483). */
static bool override_rejected(McCtx *c, uint32_t now_ms) {
    if (c->controlling_address == c->p->source_address) {
        c->override_mismatch = false;
        return false; /* DEV-004: in control, nothing to time */
    }
    if (!c->override_mismatch) {
        c->override_mismatch = true;
        c->override_mismatch_since_ms = now_ms;
        return false; /* DEV-004: mismatch starts, timing begins */
    }
    return elapsed(now_ms, c->override_mismatch_since_ms, c->p->override_confirm_ms);
}

/* This controller's DM1: red stop and one DTC in FAULT, nothing outside it.
 * It is always one frame (one DTC at most). */
static void encode_own_dm1(const McCtx *c, J1939Frame *f) {
    J1939Dm1 dm1 = { 0 };
    const bool fault = c->state == MC_STATE_FAULT;
    dm1.mil = J1939_LAMP_OFF;
    dm1.red_stop = fault ? J1939_LAMP_ON : J1939_LAMP_OFF;
    dm1.amber_warning = J1939_LAMP_OFF;
    dm1.protect = J1939_LAMP_OFF;
    if (fault) {
        dm1.dtc[0].spn = MC_DM1_SPN_BASE + (uint32_t)c->fault;
        dm1.dtc[0].fmi = MC_DM1_FMI;
        dm1.dtc[0].oc = 1U;
        dm1.n_dtc = 1U;
    }
    f->id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, c->p->source_address);
    f->dlc = 8U;
    (void)j1939_encode_dm1(&dm1, f->data, sizeof(f->data)); /* one DTC: always 8 bytes */
}

/* J1939-81 (address_claiming): the claim at the first step, then the frames
 * due. The Request goes before the claim, so that nothing but answers
 * follows the claim within MC_CLAIM_WAIT_MS. Returns the frames written. */
static size_t claim_step(McCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap) {
    const McParams *p = c->p;
    size_t n = 0U;
    if (!c->claim_started) {
        c->claim_started = true;
        c->claim_ms = now_ms;
        c->claim_due = true;
        if (n < cap) {
            j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, p->source_address, J1939_ADDR_GLOBAL, &out[n]);
            n++;
        }
    }
    if (c->cannot_claim_due && (n < cap)) {
        j1939_encode_cannot_claim(p->name, &out[n]);
        c->cannot_claim_due = false;
        n++;
    }
    if (c->claim_due && !c->own_address_lost && (n < cap)) {
        j1939_encode_address_claimed(p->name, p->source_address, &out[n]);
        c->claim_due = false;
        n++;
    }
    /* the wait counts from the first Address Claimed, whatever is sent meanwhile */
    if (!c->claim_wait_over && elapsed(now_ms, c->claim_ms, MC_CLAIM_WAIT_MS)) {
        c->claim_wait_over = true;
    }
    return n;
}

size_t mc_step(McCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap) {
    const McParams *p = c->p;
    size_t n = 0U;
    bool may_send = true;
    if (p->address_claiming) {
        n = claim_step(c, now_ms, out, cap);
        may_send = c->claim_wait_over && !c->own_address_lost;
    }
    const bool bound = c->engine_sa != J1939_ADDR_NULL;
    const float dt_s = c->stepped ? ((float)(uint32_t)(now_ms - c->last_step_ms) / 1000.0f) : 0.0f;
    c->stepped = true;
    c->last_step_ms = now_ms;

    const bool status_fresh = c->eec1_seen && !elapsed(now_ms, c->eec1_ms, p->eec1_timeout_ms + 1U);
    const bool operator_fresh = c->operator_seen && !elapsed(now_ms, c->operator_ms, p->operator_timeout_ms + 1U);

    c->target_rpm = (operator_fresh && c->op.target_speed_valid)
                        ? clampf(c->op.target_speed_rpm, p->request_min_rpm, p->request_max_rpm)
                        : p->request_min_rpm;
    /* Work speed (v0.8): while the lever asks for flow the engine is asked for at least work_rpm, as a
     * crane's control raises the diesel's speed with the pumps (LTM 1130-5.1, LICCON). Below it, the
     * governor cannot hold a heavy pump load (F-101). Limp-home's cap below still wins. */
    const bool flow_asked = operator_fresh && c->op.hoist_demand_valid && (c->op.hoist_demand_pct > 0.0f);
    if (flow_asked && (c->target_rpm < p->work_rpm)) {
        c->target_rpm = p->work_rpm;
    }
    if (c->engine_amber && (c->target_rpm > p->limp_rpm)) {
        c->target_rpm = p->limp_rpm; /* limp-home; the slew limit makes the change smooth */
    }
    /* Limp-home pump limit: it moves at limp_pump_rate_pct_per_s, so entering
     * and leaving limp-home never steps the pump. Releasing the lever is not
     * slowed: the limit only caps the lever. */
    const float limit_target = c->engine_amber ? p->limp_pump_pct : 100.0f;
    const float limit_step = p->limp_pump_rate_pct_per_s * dt_s;
    c->pump_limit_pct += clampf(limit_target - c->pump_limit_pct, -limit_step, limit_step);
    /* Anti-stall (v0.8, SR-36): the speed deficit against this controller's own request is an indirect
     * measure of the engine's power (EP 0 497 293); with hysteresis, its limit falls while engaged and
     * recovers once released. Only in RUN with the engine's status fresh: elsewhere the pump is at 0. */
    const bool governing = (c->state == MC_STATE_RUN) && status_fresh;
    const float deficit_rpm = c->requested_rpm - c->engine_rpm;
    if (governing && (deficit_rpm > p->as_on_rpm) && (c->pump_cmd_pct > 0.0f)) { /* a pump to unload */
        c->as_engaged = true;
    } else if (!governing || (deficit_rpm < p->as_off_rpm)) {
        c->as_engaged = false;
    } else {
        /* within the hysteresis: unchanged */
    }
    const float as_target = c->as_engaged ? p->as_floor_pct : 100.0f;
    c->as_limit_pct += clampf(as_target - c->as_limit_pct, -p->as_down_pct_per_s * dt_s, p->as_up_pct_per_s * dt_s);
    c->power_cap_pct = status_fresh ? power_cap_pct(p, c->engine_rpm) : 100.0f;
    c->pump_limit_eff_pct = minf(minf(c->pump_limit_pct, c->as_limit_pct), c->power_cap_pct);
    float hoist_pct =
        (operator_fresh && c->op.hoist_demand_valid) ? clampf(c->op.hoist_demand_pct, 0.0f, 100.0f) : 0.0f;
    if (hoist_pct > c->pump_limit_eff_pct) {
        hoist_pct = c->pump_limit_eff_pct; /* the limit wins over the lever (SR-37) */
    }
    /* The command rises at most pump_rate_pct_per_s; it falls at once (releasing the lever, a limit). */
    const float rise_max = c->pump_cmd_pct + (p->pump_rate_pct_per_s * dt_s);
    if (hoist_pct > rise_max) {
        hoist_pct = rise_max;
    }
    const bool reset = c->reset_requested;
    c->reset_requested = false;

    if (c->own_address_lost) {
        enter_fault(c, MC_FAULT_OWN_ADDRESS_LOST); /* silent until restarted: no reset clears it */
    }

    switch (c->state) {
    case MC_STATE_WAIT_ENGINE:
        if (status_fresh && (c->engine_rpm >= p->running_rpm) && !c->engine_red_stop) {
            if (!c->running_seen) {
                c->running_seen = true;
                c->running_since_ms = now_ms;
            } else if (elapsed(now_ms, c->running_since_ms, p->run_confirm_ms)) {
                enter_run(c);
            } else {
                /* keep confirming */
            }
        } else {
            c->running_seen = false;
        }
        break;

    case MC_STATE_RUN:
        if (!bound) {
            enter_fault(c, MC_FAULT_ENGINE_ADDRESS_LOST);
        } else if (!status_fresh) {
            enter_fault(c, MC_FAULT_ENGINE_STATUS_LOST);
        } else if (c->engine_rpm > p->overspeed_rpm) {
            enter_fault(c, MC_FAULT_OVERSPEED);
        } else if (c->engine_rpm < p->stall_rpm) {
            enter_fault(c, MC_FAULT_STALL);
        } else if (c->engine_red_stop) {
            enter_fault(c, MC_FAULT_ENGINE_RED_STOP);
        } else if (override_rejected(c, now_ms)) {
            enter_fault(c, MC_FAULT_OVERRIDE_REJECTED);
        } else {
            const float max_delta = p->slew_rpm_per_s * dt_s;
            c->requested_rpm += clampf(c->target_rpm - c->requested_rpm, -max_delta, max_delta);
        }
        break;

    case MC_STATE_FAULT:
    default:
        if (reset && !c->own_address_lost) {
            c->state = MC_STATE_WAIT_ENGINE;
            c->fault = MC_FAULT_NONE;
            c->running_seen = false;
        }
        break;
    }

    const bool run = (c->state == MC_STATE_RUN);
    c->pump_cmd_pct = run ? hoist_pct : 0.0f;

    if (may_send && bound && (n < cap)) { /* unbound: there is no engine to address */
        J1939Tsc1 tsc1 = {
            .override_mode = run ? J1939_OVERRIDE_SPEED : J1939_OVERRIDE_DISABLED,
            .speed_conditions = 0U,
            .mode_priority = 3U,
            .requested_speed_valid = run,
            .requested_speed_rpm = c->requested_rpm,
            .requested_torque_valid = false,
            .requested_torque_pct = 0.0f,
            .message_counter = c->tsc1_counter,
            .checksum_valid = false, /* decode only */
        };
        j1939_encode_tsc1(&tsc1, p->source_address, c->engine_sa, &out[n]);
        c->tsc1_counter = (uint8_t)((uint8_t)(c->tsc1_counter + 1U) & 0x0FU); /* SPN 4206: 15 wraps to 0 */
        n++;
    }
    if (may_send && (n < cap)) {
        OcPumpCmd pump = { .displacement_valid = true, .displacement_pct = c->pump_cmd_pct };
        oc_encode_pump_cmd(&pump, p->source_address, &out[n]);
        n++;
    }
    const bool dm1_due = !c->dm1_sent || elapsed(now_ms, c->dm1_ms, MC_DM1_PERIOD_MS);
    if (may_send && dm1_due && (n < cap)) {
        encode_own_dm1(c, &out[n]);
        c->dm1_sent = true;
        c->dm1_ms = now_ms;
        n++;
    }
    return n;
}

const char *mc_state_name(McState s) {
    const char *name = "?";
    switch (s) {
    case MC_STATE_WAIT_ENGINE:
        name = "WAIT_ENGINE";
        break;
    case MC_STATE_RUN:
        name = "RUN";
        break;
    case MC_STATE_FAULT:
        name = "FAULT";
        break;
    default:
        break;
    }
    return name;
}

const char *mc_fault_name(McFault f) {
    const char *name = "?";
    switch (f) {
    case MC_FAULT_NONE:
        name = "none";
        break;
    case MC_FAULT_ENGINE_STATUS_LOST:
        name = "engine status lost";
        break;
    case MC_FAULT_OVERSPEED:
        name = "overspeed";
        break;
    case MC_FAULT_STALL:
        name = "stall";
        break;
    case MC_FAULT_OVERRIDE_REJECTED:
        name = "override rejected";
        break;
    case MC_FAULT_WATCHDOG_RESET:
        name = "watchdog reset";
        break;
    case MC_FAULT_ENGINE_RED_STOP:
        name = "engine red stop lamp";
        break;
    case MC_FAULT_ENGINE_ADDRESS_LOST:
        name = "engine address lost";
        break;
    case MC_FAULT_OWN_ADDRESS_LOST:
        name = "own address lost";
        break;
    default:
        break;
    }
    return name;
}
