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

/* The machine crane's calibration (v0.9): the controller's own copy of the crane boom60 and its pump ls180
 * (docs/parameters.md), as a crane's LMB carries its crane's data. tests/test_crane_ctrl.c checks that its
 * flows and its utilisation agree with the plant's. Every number is an Estimate or a Choice there. */
#define MC_CRANE_CHART_POINTS 4U
typedef struct {
    float full_lpm[OC_CRANE_AXES]; /* each movement's flow at full speed: hoist, luff, telescope, slew */
    float pump_cc_rev;             /* the pump's displacement: the flow it gives at a speed */
    float pump_full_torque_nm;     /* the pump at full displacement and relief (300 bar, 90 %): the power cap */
    float flow_rpm_max;            /* speed with flow: the highest speed it asks for */
    float flow_rpm_margin;         /* and it asks for this much more than the flow needs: the governor's error */
    float deadband_pct;            /* a lever closer to 0 than this asks for nothing */
    float release_pct_per_s;       /* a lever moving towards 0 is followed down at most this fast (F-102) */
    float luff_m3_per_rad;         /* the luffing cylinder: displacement per radian */
    float boom_t;                  /* the boom's mass */
    float boom_cg;                 /* its centre of gravity, a fraction of its length from the pivot */
    float pivot_offset_m;          /* the pivot from the slewing axis, along the boom */
    float chart_boom_m[MC_CRANE_CHART_POINTS];  /* the load chart's boom lengths */
    float chart_moment_tm[MC_CRANE_CHART_POINTS]; /* the largest load moment at each */
    float chart_most_t[MC_CRANE_CHART_POINTS];  /* the largest load at each */
    float warn_pct;                /* the LMB warns from this utilisation (BAL 4.01: 90 %) */
    float stop_pct;                /* and cuts from this (BAL 4.01: 100 %) */
    uint32_t sensors_timeout_ms;   /* older sensors count as lost: the LMB stops */
} McCrane;

static const McCrane MC_CRANE = {
    .full_lpm = { 338.8f, 328.1784f, 87.3216f, 188.5f },
    .pump_cc_rev = 180.0f,
    .pump_full_torque_nm = 955.0f,
    .flow_rpm_max = 1900.0f,
    .flow_rpm_margin = 1.05f,
    .deadband_pct = 1.0f,
    .release_pct_per_s = 100.0f,
    .luff_m3_per_rad = 0.25210143f,
    .boom_t = 25.0f,
    .boom_cg = 0.4f,
    .pivot_offset_m = -1.0f,
    .chart_boom_m = { 12.7f, 30.0f, 45.0f, 60.0f },
    .chart_moment_tm = { 400.0f, 330.0f, 250.0f, 160.0f },
    .chart_most_t = { 120.0f, 60.0f, 40.0f, 15.0f },
    .warn_pct = 90.0f,
    .stop_pct = 100.0f,
    .sensors_timeout_ms = 200U,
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

static float absf(float v) {
    return (v < 0.0f) ? -v : v;
}

/* cos(x) for x in radians, from -0.1 to 1.5 (the luffing range, 1.2° .. 82°): its series to x^10, within 2e-7 there.
 * portable/ has no libm. */
static float cos_rad(float x) {
    const float x2 = x * x;
    float c = 1.0f - (x2 / 90.0f);
    c = 1.0f - ((x2 / 56.0f) * c);
    c = 1.0f - ((x2 / 30.0f) * c);
    c = 1.0f - ((x2 / 12.0f) * c);
    return 1.0f - ((x2 / 2.0f) * c);
}

/* Linear between the chart's lengths, flat beyond its ends. */
static float chart_at(const float *y, float boom_m) {
    float v = y[0];
    if (boom_m >= MC_CRANE.chart_boom_m[MC_CRANE_CHART_POINTS - 1U]) {
        v = y[MC_CRANE_CHART_POINTS - 1U];
    } else {
        for (uint32_t i = 1U; i < MC_CRANE_CHART_POINTS; i++) {
            const float lo = MC_CRANE.chart_boom_m[i - 1U];
            const float hi = MC_CRANE.chart_boom_m[i];
            if ((boom_m > lo) && (boom_m < hi)) {
                v = y[i - 1U] + (((boom_m - lo) / (hi - lo)) * (y[i] - y[i - 1U]));
                break;
            }
            if (boom_m >= hi) {
                v = y[i];
            }
        }
    }
    return v;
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
    const float pump_nm = p->crane ? MC_CRANE.pump_full_torque_nm : p->pump_full_torque_nm; /* v0.9: its own pump */
    return (100.0f * full_load_nm(p, rpm)) / pump_nm;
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

/* The crane's levers and sensors (v0.9). True if the frame was one of them. */
static bool crane_rx(McCtx *c, const J1939Frame *f, uint32_t now_ms) {
    bool taken = true;
    if (oc_decode_crane_levers(f, &c->levers)) {
        c->levers_seen = true;
        c->levers_ms = now_ms;
    } else if (oc_decode_crane_sensors(f, &c->sensors)) {
        c->sensors_seen = true;
        c->sensors_ms = now_ms;
    } else {
        taken = false;
    }
    return taken;
}

/* The load moment limiter (v0.9): the load from the luffing cylinder's pressure, the boom's own moment taken
 * off, against the chart at the boom's length and the hook's radius (BAL 4.02 §1.1). Lost or invalid
 * sensors stop it, as a limiter that cannot see the load must. */
static void lmb_update(McCtx *c, uint32_t now_ms) {
    const OcCraneSensors *s = &c->sensors;
    const bool fresh = c->sensors_seen && !elapsed(now_ms, c->sensors_ms, MC_CRANE.sensors_timeout_ms + 1U);
    c->lmb_valid = fresh && s->luff_valid && s->boom_valid && s->cylinder_valid;
    c->lmb_pct = 0.0f;
    c->lmb = OC_CRANE_LMB_STOP;
    if (c->lmb_valid) {
        const float g = 9.81f;
        const float arm = s->boom_m * cos_rad(s->luff_deg * 0.017453293f);
        float load_t = 0.0f;
        if (arm > 0.001f) {
            const float moment = s->cylinder_bar * 1.0e5f * MC_CRANE.luff_m3_per_rad;
            const float boom = g * 1000.0f * MC_CRANE.boom_t * MC_CRANE.boom_cg * arm;
            load_t = (moment - boom) / (g * 1000.0f * arm);
        }
        if (load_t < 0.0f) {
            load_t = 0.0f;
        }
        float radius = arm + MC_CRANE.pivot_offset_m;
        if (radius < 0.5f) {
            radius = 0.5f; /* the chart is read at no less than 0.5 m */
        }
        const float chart_t = minf(chart_at(MC_CRANE.chart_most_t, s->boom_m),
                                   chart_at(MC_CRANE.chart_moment_tm, s->boom_m) / radius);
        c->lmb_pct = (chart_t > 0.0f) ? ((100.0f * load_t) / chart_t) : 1000.0f;
        if (c->lmb_pct >= MC_CRANE.stop_pct) {
            c->lmb = OC_CRANE_LMB_STOP;
        } else if (c->lmb_pct >= MC_CRANE.warn_pct) {
            c->lmb = OC_CRANE_LMB_WARNING;
        } else {
            c->lmb = OC_CRANE_LMB_NORMAL;
        }
    }
}

/* Easing down at a release (v1.0, F-102): a lever moving towards 0 is followed from @p held at most @p step
 * towards it, so a released movement's flow comes off engine A over a set time instead of in one step, as a
 * crane's soft stop does. A lever moving away from 0 is followed at once: the flow's ramp limits the rise.
 * It reaches 0 within 100 / release_pct_per_s seconds and never crosses 0 before it has. */
static float ease_down(float held, float lever, float step) {
    float r = lever;
    if ((held > 0.0f) && (lever < held)) {
        const float floor_pct = (lever > 0.0f) ? lever : 0.0f;
        r = held - step;
        if (r < floor_pct) {
            r = floor_pct;
        }
    } else if ((held < 0.0f) && (lever > held)) {
        const float ceil_pct = (lever < 0.0f) ? lever : 0.0f;
        r = held + step;
        if (r > ceil_pct) {
            r = ceil_pct;
        }
    } else {
        /* at rest, or moving away from 0: at once */
    }
    return r;
}

/* The LMB's stop (SR-38): cut what increases the load moment, in @p lever (hoist, luff, telescope, slew). */
static void lmb_cut(float *lever) {
    if (lever[0] > 0.0f) {
        lever[0] = 0.0f; /* hoisting up */
    }
    if (lever[1] < 0.0f) {
        lever[1] = 0.0f; /* luffing down */
    }
    if (lever[2] > 0.0f) {
        lever[2] = 0.0f; /* telescoping out */
    }
}

/* True if the LMB's stop cuts @p lever on @p axis: hoisting up, luffing down, telescoping out (SR-38). */
static bool lmb_cuts(uint32_t axis, float lever) {
    return ((axis == 0U) && (lever > 0.0f)) || ((axis == 1U) && (lever < 0.0f)) || ((axis == 2U) && (lever > 0.0f));
}

/* The levers the crane acts on (v0.9): fresh, past the dead band, eased down at a release (v1.0), with the
 * LMB's cut, and the flow they ask for. A lost or invalid lever and the LMB's cut are not eased: they act at
 * once. Returns the speed at which the pump gives the flow the levers themselves ask for (not eased: the
 * request falls from the release, as in v0.9), 5 % more for the governor's error under load (speed with
 * flow), at most flow_rpm_max. */
static float crane_demand(McCtx *c, uint32_t now_ms, float dt_s) {
    const bool levers_fresh = c->levers_seen && !elapsed(now_ms, c->levers_ms, c->p->operator_timeout_ms + 1U);
    const float release_step = MC_CRANE.release_pct_per_s * dt_s;
    float asked[OC_CRANE_AXES];
    lmb_update(c, now_ms);
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        const bool held = levers_fresh && c->levers.valid[i];
        float lever = held ? clampf(c->levers.lever_pct[i], -100.0f, 100.0f) : 0.0f;
        if (absf(lever) < MC_CRANE.deadband_pct) {
            lever = 0.0f;
        }
        asked[i] = lever;
        c->crane_lever_pct[i] = held ? ease_down(c->crane_lever_pct[i], lever, release_step) : lever; /* F-102 */
    }
    if (c->lmb == OC_CRANE_LMB_STOP) { /* cut what increases the load moment (SR-38), at once */
        lmb_cut(asked);
        lmb_cut(c->crane_lever_pct);
    }
    /* The cut held until the lever returns to the dead band (SR-43, F-144): a movement the stop cut stays cut
     * while its lever is held that way, even once the utilisation falls back under 100 %. Only a fresh, valid
     * lever in the dead band or the other way releases it. */
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        const bool fresh = levers_fresh && c->levers.valid[i];
        const float lever = fresh ? c->levers.lever_pct[i] : 0.0f;
        const bool that_way = lmb_cuts(i, lever) && (absf(lever) >= MC_CRANE.deadband_pct);
        if ((c->lmb == OC_CRANE_LMB_STOP) && that_way) {
            c->lmb_held[i] = true;
        } else if (fresh && !that_way) {
            c->lmb_held[i] = false;
        } else {
            /* kept: a stale lever neither holds nor releases */
        }
        if (c->lmb_held[i] && (c->lmb != OC_CRANE_LMB_STOP)) { /* under the stop, lmb_cut() above cuts */
            if (lmb_cuts(i, asked[i])) {
                asked[i] = 0.0f;
            }
            if (lmb_cuts(i, c->crane_lever_pct[i])) {
                c->crane_lever_pct[i] = 0.0f;
            }
        }
    }
    float demand = 0.0f;
    float asked_lpm = 0.0f;
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        demand += (absf(c->crane_lever_pct[i]) / 100.0f) * MC_CRANE.full_lpm[i];
        asked_lpm += (absf(asked[i]) / 100.0f) * MC_CRANE.full_lpm[i];
    }
    c->crane_demand_lpm = demand;
    return minf(((asked_lpm * 1000.0f) / MC_CRANE.pump_cc_rev) * MC_CRANE.flow_rpm_margin, MC_CRANE.flow_rpm_max);
}

/* Flow sharing (v0.9, SR-41): the flow commanded is the lowest of the flow asked for, the flow the pump gives
 * at the engine's speed under the pump limit, and the ramp; every spool gets its lever times the same share.
 * Returns the pump command: that flow as the pump's displacement at the engine's speed. */
static float crane_share(McCtx *c, float dt_s, bool status_fresh) {
    const McParams *p = c->p;
    const float pump_lpm = status_fresh ? ((MC_CRANE.pump_cc_rev * c->engine_rpm) / 1000.0f) : 0.0f;
    const float ramp_lpm_per_s = (p->pump_rate_pct_per_s / 100.0f) * ((MC_CRANE.pump_cc_rev * MC_CRANE.flow_rpm_max) / 1000.0f);
    float flow = minf(c->crane_demand_lpm, (pump_lpm * c->pump_limit_eff_pct) / 100.0f);
    flow = minf(flow, c->crane_flow_lpm + (ramp_lpm_per_s * dt_s)); /* rises at most at the ramp; a release is eased in the levers */
    if (flow < 0.0f) {
        flow = 0.0f;
    }
    c->crane_flow_lpm = flow;
    const float share = (c->crane_demand_lpm > 0.0f) ? (flow / c->crane_demand_lpm) : 0.0f;
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        c->spool_pct[i] = c->crane_lever_pct[i] * share;
    }
    return (pump_lpm > 0.0f) ? clampf((100.0f * flow) / pump_lpm, 0.0f, 100.0f) : 0.0f;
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
    } else if (c->p->crane && crane_rx(c, f, now_ms)) {
        /* the crane's levers or sensors (v0.9) */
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
    const float crane_rpm = p->crane ? crane_demand(c, now_ms, dt_s) : 0.0f; /* v0.9: the levers, the LMB */
    const bool flow_asked = p->crane ? (c->crane_demand_lpm > 0.0f)
                                     : (operator_fresh && c->op.hoist_demand_valid && (c->op.hoist_demand_pct > 0.0f));
    if (flow_asked && (c->target_rpm < p->work_rpm)) {
        c->target_rpm = p->work_rpm;
    }
    if (flow_asked && (c->target_rpm < crane_rpm)) {
        c->target_rpm = crane_rpm; /* speed with flow (v0.9) */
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
    if (p->crane) {
        hoist_pct = crane_share(c, dt_s, status_fresh); /* v0.9: the crane's levers, not OC_OPERATOR's */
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
    if (!run) {
        c->crane_flow_lpm = 0.0f; /* the crane's spools are 0 outside RUN, and its ramp starts again */
        for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
            c->spool_pct[i] = 0.0f;
            c->crane_lever_pct[i] = 0.0f; /* nothing eases down out of FAULT (F-102) */
        }
    }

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
    if (p->crane && may_send && (n < cap)) { /* v0.9: the crane's spools and its LMB */
        OcCraneValves valves = { 0 };
        for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
            valves.valid[i] = true;
            valves.spool_pct[i] = c->spool_pct[i];
        }
        valves.utilisation_valid = c->lmb_valid;
        valves.utilisation_pct = c->lmb_pct;
        valves.lmb = c->lmb;
        oc_encode_crane_valves(&valves, p->source_address, &out[n]);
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
