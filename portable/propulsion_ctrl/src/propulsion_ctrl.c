/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file propulsion_ctrl.c
 * @brief Reference propulsion controller for the two-stroke engine. See propulsion_ctrl.h.
 */

#include <opencrank/propulsion_ctrl.h>

#include <opencrank/j1939_diag.h>
#include <opencrank/oc_msgs.h>


/* Parameters and their provenance: docs/parameters.md. */
const PcParams PC_DEFAULT_PARAMS = {
    .source_address = OC_ADDR_MACHINE_CTRL,
    .engine_address = J1939_ADDR_ENGINE_1,
    .status_timeout_ms = 500U,
    .lever_timeout_ms = 500U,
    .max_ahead_rpm = 127.0f,
    .max_astern_rpm = 100.0f,
    .stop_band_rpm = 0.5f,
};

static float pc_clampf(float v, float lo, float hi) {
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

static bool pc_fresh(bool seen, uint32_t then_ms, uint32_t now_ms, uint32_t timeout_ms) {
    return seen && ((uint32_t)(now_ms - then_ms) <= timeout_ms); /* wrap-safe */
}

static bool pc_lever_at_stop(const PcCtx *c) {
    return (c->lever_rpm < c->p->stop_band_rpm) && (c->lever_rpm > -c->p->stop_band_rpm);
}

/* The lever's order within the engine's range; a lever at stop orders exactly 0. */
static float pc_lever_order(const PcCtx *c) {
    float o = 0.0f;
    if (!pc_lever_at_stop(c)) {
        o = pc_clampf(c->lever_rpm, -c->p->max_astern_rpm, c->p->max_ahead_rpm);
    }
    return o;
}

void pc_init(PcCtx *c, const PcParams *p) {
    const PcCtx zero = { 0 };
    *c = zero;
    c->p = p;
    c->state = PC_STATE_STANDBY;
    c->fault = PC_FAULT_NONE;
}

void pc_handle_frame(PcCtx *c, const J1939Frame *f, uint32_t now_ms) {
    OcMeStatus s;
    OcMeBridge b;
    if ((j1939_id_source(f->id) == c->p->engine_address) && oc_decode_me_status(f, &s)) {
        c->status = s;
        c->status_seen = true;
        c->status_ms = now_ms;
    } else if (oc_decode_me_bridge(f, &b)) {
        if (b.lever_valid) {
            c->lever_rpm = b.lever_rpm;
            c->lever_seen = true;
            c->lever_ms = now_ms;
        }
        c->reset_pressed = b.reset_pressed;
    } else {
        /* not for this controller */
    }
}

static void pc_enter_fault(PcCtx *c, PcFault fault) {
    c->state = PC_STATE_FAULT;
    c->fault = fault;
    c->reset_requested = false;
}

/* The state machine, once per step. */
static void pc_update_state(PcCtx *c, uint32_t now_ms) {
    const bool status_ok = pc_fresh(c->status_seen, c->status_ms, now_ms, c->p->status_timeout_ms);
    const bool lever_ok = pc_fresh(c->lever_seen, c->lever_ms, now_ms, c->p->lever_timeout_ms);
    const bool shutdown = status_ok && c->status.shutdown;

    const bool reset_edge = c->reset_pressed && !c->reset_prev;
    c->reset_prev = c->reset_pressed;

    switch (c->state) {
    case PC_STATE_STANDBY:
        if (status_ok && !shutdown && lever_ok && pc_lever_at_stop(c)) {
            c->state = PC_STATE_CONTROL;
        }
        break;
    case PC_STATE_CONTROL:
        if (shutdown) {
            pc_enter_fault(c, PC_FAULT_ENGINE_SHUTDOWN);
        } else if (!status_ok) {
            pc_enter_fault(c, PC_FAULT_ENGINE_STATUS_LOST);
        } else if (!lever_ok) {
            pc_enter_fault(c, PC_FAULT_LEVER_LOST);
        } else {
            /* in control */
        }
        break;
    case PC_STATE_FAULT:
        if (shutdown && (c->fault != PC_FAULT_ENGINE_SHUTDOWN)) {
            pc_enter_fault(c, PC_FAULT_ENGINE_SHUTDOWN); /* a shutdown outranks the other causes */
        }
        if (reset_edge) {
            c->reset_requested = true;
        }
        if (c->reset_requested && status_ok && !shutdown && lever_ok &&
            ((c->fault != PC_FAULT_ENGINE_SHUTDOWN) || pc_lever_at_stop(c))) {
            c->state = PC_STATE_CONTROL;
            c->fault = PC_FAULT_NONE;
            c->reset_requested = false;
        }
        break;
    default:
        c->state = PC_STATE_STANDBY;
        break;
    }
}

/* The order and the telegraph's reset for the current state. */
static void pc_update_order(PcCtx *c) {
    float order = 0.0f;
    bool reset = false;
    if (c->state == PC_STATE_CONTROL) {
        order = pc_lever_order(c);
    } else if (c->state == PC_STATE_FAULT) {
        if (c->fault == PC_FAULT_ENGINE_SHUTDOWN) {
            reset = c->reset_pressed && pc_lever_at_stop(c); /* the engine resets only once stopped */
        } else {
            order = pc_lever_order(c); /* lost status or lever: propulsion is not cut; the lever is held */
        }
    } else {
        /* STANDBY: stop */
    }
    c->order_rpm = order;
    c->order_reset = reset;
}

/* This controller's DM1: red stop and one DTC in FAULT, nothing outside it. Always one frame. */
static void pc_encode_own_dm1(const PcCtx *c, J1939Frame *f) {
    J1939Dm1 dm1 = { 0 };
    const bool fault = c->state == PC_STATE_FAULT;
    dm1.mil = J1939_LAMP_OFF;
    dm1.red_stop = fault ? J1939_LAMP_ON : J1939_LAMP_OFF;
    dm1.amber_warning = J1939_LAMP_OFF;
    dm1.protect = J1939_LAMP_OFF;
    if (fault) {
        dm1.dtc[0].spn = PC_DM1_SPN_BASE + (uint32_t)c->fault;
        dm1.dtc[0].fmi = PC_DM1_FMI;
        dm1.dtc[0].oc = 1U;
        dm1.n_dtc = 1U;
    }
    f->id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, c->p->source_address);
    f->dlc = 8U;
    (void)j1939_encode_dm1(&dm1, f->data, sizeof(f->data)); /* one DTC: always 8 bytes */
}

size_t pc_step(PcCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap) {
    size_t n = 0U;
    const size_t room = (cap < PC_STEP_MAX_FRAMES) ? cap : PC_STEP_MAX_FRAMES;
    const bool first = !c->stepped;
    c->stepped = true;

    pc_update_state(c, now_ms);
    pc_update_order(c);

    if ((first || ((uint32_t)(now_ms - c->telegraph_ms) >= PC_TELEGRAPH_PERIOD_MS)) && (n < room)) {
        const OcMeTelegraph t = {
            .order_valid = true,
            .speed_order_rpm = c->order_rpm,
            .reset = c->order_reset,
            .counter = c->counter,
        };
        oc_encode_me_telegraph(&t, c->p->source_address, &out[n]);
        n++;
        c->counter = (uint8_t)((c->counter + 1U) & 0x0FU);
        c->telegraph_ms = now_ms;
    }
    if ((first || ((uint32_t)(now_ms - c->dm1_ms) >= PC_DM1_PERIOD_MS)) && (n < room)) {
        pc_encode_own_dm1(c, &out[n]);
        n++;
        c->dm1_ms = now_ms;
    }
    return n;
}
