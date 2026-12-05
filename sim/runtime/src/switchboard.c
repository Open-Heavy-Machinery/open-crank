/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file switchboard.c
 * @brief The main switchboard on the bus. See switchboard.h.
 */

#include <opencrank/runtime/switchboard.h>

#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/oc_ep_msgs.h>

#include "engine_kinds.h"

#define SB_LINK_NAME "switchboard"

void oc_switchboard_init(OcSwitchboard *sb, const OcSwitchboardBus *cfg) {
    memset(sb, 0, sizeof(*sb));
    sb->cfg = cfg;
    otk_link_init(&sb->link, OTK_CAN_QUEUE_MAX, OC_SWITCHBOARD_LINK_SEED);
}

/* One breaker's order, acted on only when it changes something. */
static void breaker_order(OcLoad *elec, size_t i, OcEpOrder order) {
    const ElecBreaker now = elec->u.elec.state.breaker[i];
    if (order == OC_EP_ORDER_ON && now == ELEC_BREAKER_OPEN) {
        oc_load_elec_breaker(elec, i, true);
    } else if (order == OC_EP_ORDER_OFF && now != ELEC_BREAKER_OPEN) {
        oc_load_elec_breaker(elec, i, false);
    } else {
        /* no order, or nothing to change */
    }
}

/* A set's start or stop order, to its local panel. */
static void set_order(OcSetPanel *panel, OcEpOrder order) {
    if (order == OC_EP_ORDER_ON) {
        panel->stopped = false;
        panel->start_held = true;
        panel->held_ms = 0U;
    } else if (order == OC_EP_ORDER_OFF) {
        panel->stopped = true;
        panel->start_held = false;
    } else {
        /* no order */
    }
}

bool oc_switchboard_rx(OcSwitchboard *sb, OcLoad *elec, size_t n_generators, const J1939Frame *f) {
    OcEpBreaker m;
    if (!oc_decode_ep_breaker(f, &m)) {
        return false;
    }
    const bool repeated = sb->counter_seen && (m.counter == sb->last_counter);
    if (!oc_ep_breaker_checksum_ok(f) || repeated) {
        sb->refused++;
        return true;
    }
    sb->counter_seen = true;
    sb->last_counter = m.counter;
    sb->orders++;
    const size_t n = (n_generators < OC_EP_MAX_GENERATORS) ? n_generators : OC_EP_MAX_GENERATORS;
    for (size_t i = 0U; i < n; i++) {
        breaker_order(elec, i, m.breaker[i]);
        set_order(&sb->panel[i], m.set[i]);
    }
    if (m.shed == OC_EP_ORDER_ON && !elec->u.elec.state.shed) {
        oc_load_elec_shed(elec, true);
    } else if (m.shed == OC_EP_ORDER_OFF && elec->u.elec.state.shed) {
        oc_load_elec_shed(elec, false);
    } else {
        /* no order, or nothing to change */
    }
    return true;
}

void oc_switchboard_panel_step(OcSwitchboard *sb, size_t n_generators, const double rpm[], const double running_rpm[],
                               const uint32_t hold_limit_ms[], uint32_t step_ms) {
    const size_t n = (n_generators < OC_EP_MAX_GENERATORS) ? n_generators : OC_EP_MAX_GENERATORS;
    for (size_t i = 0U; i < n; i++) {
        OcSetPanel *panel = &sb->panel[i];
        if (panel->start_held) {
            panel->held_ms += step_ms;
            if (rpm[i] >= running_rpm[i] || panel->held_ms > hold_limit_ms[i]) {
                panel->start_held = false;
            }
        }
    }
}

void oc_switchboard_panel_apply(const OcSwitchboard *sb, size_t n_generators, OcSignals *sig) {
    const size_t n = (n_generators < OC_EP_MAX_GENERATORS) ? n_generators : OC_EP_MAX_GENERATORS;
    for (size_t i = 0U; i < n; i++) {
        const OcSetPanel *panel = &sb->panel[i];
        bool *key_on = (i == 0U) ? &sig->key_on : &sig->engine[i].key_on; /* engine A: the unprefixed signals */
        bool *start = (i == 0U) ? &sig->start : &sig->engine[i].start;
        *key_on = *key_on && !panel->stopped;
        *start = *start || panel->start_held;
    }
}

static OcEpBreakerState ep_breaker(ElecBreaker b) {
    OcEpBreakerState s;
    switch (b) {
    case ELEC_BREAKER_CLOSED:
        s = OC_EP_BREAKER_CLOSED;
        break;
    case ELEC_BREAKER_CLOSING:
        s = OC_EP_BREAKER_CLOSING;
        break;
    case ELEC_BREAKER_OPEN:
    default:
        s = OC_EP_BREAKER_OPEN;
        break;
    }
    return s;
}

static OcEpEvent ep_event(ElecEvent e) {
    OcEpEvent out;
    switch (e) {
    case ELEC_EVENT_REFUSED:
        out = OC_EP_EVENT_REFUSED;
        break;
    case ELEC_EVENT_REVERSE_POWER:
        out = OC_EP_EVENT_REVERSE_POWER;
        break;
    case ELEC_EVENT_POLE_SLIP:
        out = OC_EP_EVENT_POLE_SLIP;
        break;
    case ELEC_EVENT_OVERLOAD:
        out = OC_EP_EVENT_OVERLOAD;
        break;
    case ELEC_EVENT_NONE:
    default:
        out = OC_EP_EVENT_NONE;
        break;
    }
    return out;
}

static void status_frame(const ElecState *s, size_t n, uint8_t src, J1939Frame *f) {
    OcEpStatus m;
    memset(&m, 0, sizeof(m));
    m.bus_hz_valid = true;
    m.bus_hz = (float)s->bus_hz;
    for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        m.breaker[i] = (i < n) ? ep_breaker(s->breaker[i]) : OC_EP_BREAKER_NA;
        m.event[i] = (i < n) ? ep_event(s->event[i]) : OC_EP_EVENT_NA;
    }
    m.blackout = s->blackout;
    m.shed = s->shed;
    m.overload = s->overload;
    m.load_valid = true;
    m.load_kw = (float)s->load_kw;
    oc_encode_ep_status(&m, src, f);
}

static void gen_frame(const ElecState *s, const ElecParams *p, size_t i, uint8_t src, J1939Frame *f) {
    OcEpGen m;
    memset(&m, 0, sizeof(m));
    m.generator = (uint8_t)(i + 1U);
    m.kw_valid = true;
    m.kw = (float)s->gen_kw[i];
    double slip_hz = 0.0;
    double angle_deg = 0.0;
    if (elec_sync_state(s, p, i, &slip_hz, &angle_deg)) {
        m.slip_valid = true;
        m.slip_hz = (float)slip_hz;
        m.angle_valid = true;
        m.angle_deg = (float)angle_deg;
    }
    m.close_permitted = elec_close_permitted(s, p, i);
    oc_encode_ep_gen(&m, src, f);
}

void oc_switchboard_transmit(OcSwitchboard *sb, const OcLoad *elec, size_t n_generators, uint32_t step_ms,
                             const OcSignals *sig, uint32_t t_ms, OtkFrameLog *log) {
    const OcSwitchboardBus *cfg = sb->cfg;
    if (sig->fault_switchboard_tx_lost) {
        return;
    }
    const ElecState *s = &elec->u.elec.state;
    const size_t n = (n_generators < OC_EP_MAX_GENERATORS) ? n_generators : OC_EP_MAX_GENERATORS;
    J1939Frame f;
    if (cfg->status_period_ms != 0U && (t_ms % cfg->status_period_ms) == 0U) {
        status_frame(s, n, cfg->address, &f);
        oc_engine_send(&sb->link, SB_LINK_NAME, &f, t_ms, log);
    }
    if (cfg->gen_period_ms != 0U) {
        const uint32_t phase = t_ms % cfg->gen_period_ms;
        for (size_t i = 0U; i < n; i++) {
            if (phase == (uint32_t)(i + 1U) * step_ms) {
                gen_frame(s, elec->u.elec.params, i, cfg->address, &f);
                oc_engine_send(&sb->link, SB_LINK_NAME, &f, t_ms, log);
            }
        }
    }
}
