/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file pms_ctrl.c
 * @brief Reference power management system. See pms_ctrl.h.
 */

#include <opencrank/pms_ctrl.h>

#include <opencrank/j1939_diag.h>
#include <opencrank/oc_msgs.h>

#define PMS_PCT 100.0f
#define PMS_MS_PER_S 1000.0f
#define PMS_MAX_DT_S 0.1f      /* a late step integrates no more than this */
#define PMS_RUNNING_FRAC 0.5f  /* an engine above this fraction of rated speed is running */

/* Parameters and their provenance: docs/parameters.md. */
const PmsParams PMS_DEFAULT_PARAMS = {
    .source_address = OC_ADDR_MACHINE_CTRL,
    .switchboard_address = 0x50U,
    .n_sets = 4U,
    .set_address = { 0x00U, 0x01U, 0x02U, 0x03U },
    .status_timeout_ms = 500U,
    .gen_timeout_ms = 300U,
    .eec1_timeout_ms = 500U,
    .rated_kw = 924.0f,
    .rated_hz = 60.0f,
    .rated_rpm = 1800.0f,
    .min_rpm = 1700.0f,
    .max_rpm = 1900.0f,
    .ready_band_pct = 3.0f,
    .blackout_sets = 2U,
    .min_online = 2U,
    .start_load_pct = 85.0f,
    .start_delay_ms = 5000U,
    .stop_load_pct = 70.0f,
    .stop_delay_ms = 20000U,
    .shed_overload_ms = 2000U,
    .restore_pct = 85.0f,
    .restore_delay_ms = 5000U,
    .start_timeout_ms = 20000U,
    .sync_timeout_ms = 40000U,
    .close_timeout_ms = 1000U,
    .close_attempts = 3U,
    .control_timeout_ms = 1000U,
    .sync_slip_hz = 0.07f,
    .sync_angle_min_deg = -6.0f,
    .sync_angle_max_deg = 6.0f,
    .sync_angle_span_deg = 30.0f,
    .sync_kp_rpm_per_hz = 100.0f,
    .sync_ki_rpm_per_hz_s = 60.0f,
    .freq_ki_rpm_per_hz_s = 20.0f,
    .share_ki_rpm_per_pu_s = 50.0f,
    .unload_rpm_per_s = 10.0f,
    .unload_pct = 10.0f,
    .unload_timeout_ms = 15000U,
};

static float pms_clampf(float v, float lo, float hi) {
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

static bool pms_fresh(bool seen, uint32_t then_ms, uint32_t now_ms, uint32_t timeout_ms) {
    return seen && ((uint32_t)(now_ms - then_ms) <= timeout_ms); /* wrap-safe */
}

static bool pms_elapsed(uint32_t since_ms, uint32_t now_ms, uint32_t period_ms) {
    return (uint32_t)(now_ms - since_ms) >= period_ms; /* wrap-safe */
}

static void pms_enter(PmsSet *s, PmsSetState state, uint32_t now_ms) {
    s->state = state;
    s->state_ms = now_ms;
}

static bool pms_engine_running(const PmsCtx *c, const PmsSet *s, uint32_t now_ms) {
    return pms_fresh(s->eec1_seen, s->eec1_ms, now_ms, c->p->eec1_timeout_ms) &&
           (s->rpm >= (PMS_RUNNING_FRAC * c->p->rated_rpm));
}

static bool pms_gen_fresh(const PmsCtx *c, const PmsSet *s, uint32_t now_ms) {
    return pms_fresh(s->gen_seen, s->gen_ms, now_ms, c->p->gen_timeout_ms);
}

void pms_init(PmsCtx *c, const PmsParams *p) {
    const PmsCtx zero = { 0 };
    *c = zero;
    c->p = p;
    for (uint32_t i = 0U; i < PMS_MAX_SETS; i++) {
        c->set[i].state = PMS_SET_OFF;
        c->set[i].request_rpm = p->rated_rpm;
        c->order_breaker[i] = OC_EP_ORDER_NONE;
        c->order_set[i] = OC_EP_ORDER_NONE;
    }
    c->order_shed = OC_EP_ORDER_NONE;
    c->alarm = PMS_ALARM_NONE;
}

static void pms_take_gen(PmsCtx *c, const OcEpGen *g, uint32_t now_ms) {
    if ((g->generator >= 1U) && (g->generator <= c->p->n_sets)) {
        PmsSet *s = &c->set[g->generator - 1U];
        s->gen = *g;
        s->gen_seen = true;
        s->gen_ms = now_ms;
    }
}

static void pms_take_eec1(PmsCtx *c, uint8_t source, const J1939Eec1 *e, uint32_t now_ms) {
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        if ((c->p->set_address[i] == source) && e->engine_speed_valid) {
            c->set[i].eec1_seen = true;
            c->set[i].eec1_ms = now_ms;
            c->set[i].rpm = e->engine_speed_rpm;
            c->set[i].controlling_address = e->controlling_address;
        }
    }
}

void pms_handle_frame(PmsCtx *c, const J1939Frame *f, uint32_t now_ms) {
    const uint8_t source = j1939_id_source(f->id);
    OcEpStatus st;
    OcEpGen g;
    J1939Eec1 e;
    if (source == c->p->switchboard_address) {
        if (oc_decode_ep_status(f, &st)) {
            c->status = st;
            c->status_seen = true;
            c->status_ms = now_ms;
        } else if (oc_decode_ep_gen(f, &g)) {
            pms_take_gen(c, &g, now_ms);
        } else {
            /* not for the PMS */
        }
    } else if (j1939_decode_eec1(f, &e)) {
        pms_take_eec1(c, source, &e, now_ms);
    } else {
        /* not for the PMS */
    }
}

/* Orders, collected for this step's OC_EP_BREAKER. */
static void pms_order_start(PmsCtx *c, uint32_t i, uint32_t now_ms) {
    c->order_set[i] = OC_EP_ORDER_ON;
    pms_enter(&c->set[i], PMS_SET_STARTING, now_ms);
    c->set[i].close_tries = 0U;
}

static void pms_take_out(PmsCtx *c, uint32_t i, PmsSetState state, uint32_t now_ms) {
    c->order_breaker[i] = OC_EP_ORDER_OFF;
    c->order_set[i] = OC_EP_ORDER_OFF;
    pms_enter(&c->set[i], state, now_ms);
}

static void pms_shed(PmsCtx *c, uint32_t now_ms) {
    if (!c->status.shed && !c->shed_by_pms) {
        c->order_shed = OC_EP_ORDER_ON;
        c->shed_by_pms = true;
        c->shed_ms = now_ms;
        c->shed_load_kw = c->load_before_kw;
    }
}

/* Out of the PMS's hands: its engine ignores the TSC1, or its engine status is lost while connected. */
static bool pms_out_of_control(const PmsSet *s) {
    return s->control_lost || s->engine_lost;
}

/* Each engine's control: running but not under the PMS's TSC1 for control_timeout_ms; and a
 * connected set's engine status lost. True if a connected set's engine status was lost this step. */
static bool pms_update_control(PmsCtx *c, uint32_t now_ms) {
    bool newly_lost = false;
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        const bool connected = (s->state == PMS_SET_ONLINE) || (s->state == PMS_SET_UNLOADING);
        const bool lost = connected && !pms_fresh(s->eec1_seen, s->eec1_ms, now_ms, c->p->eec1_timeout_ms);
        newly_lost = newly_lost || (lost && !s->engine_lost);
        s->engine_lost = lost;
        const bool ours = s->controlling_address == c->p->source_address;
        if (!pms_engine_running(c, s, now_ms) || ours) {
            s->control_ms = now_ms;
            s->control_lost = false;
        } else if (pms_elapsed(s->control_ms, now_ms, c->p->control_timeout_ms)) {
            s->control_lost = true;
        } else {
            /* not yet */
        }
    }
    return newly_lost;
}

typedef struct {
    uint32_t online;   /* ONLINE and under control: carrying and sharing the load */
    uint32_t coming;   /* STARTING, READY or CLOSING */
    uint32_t leaving;  /* UNLOADING */
    bool closing;      /* a set is CLOSING */
} PmsCount;

static PmsCount pms_count(const PmsCtx *c) {
    PmsCount n = { 0U, 0U, 0U, false };
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        const PmsSet *s = &c->set[i];
        switch (s->state) {
        case PMS_SET_ONLINE:
            if (!pms_out_of_control(s)) {
                n.online++;
            }
            break;
        case PMS_SET_STARTING:
        case PMS_SET_READY:
            n.coming++;
            break;
        case PMS_SET_CLOSING:
            n.coming++;
            n.closing = true;
            break;
        case PMS_SET_UNLOADING:
            n.leaving++;
            break;
        default:
            /* OFF, FAILED */
            break;
        }
    }
    return n;
}

static float pms_rating_kw(const PmsCtx *c, uint32_t sets) {
    return (float)sets * c->p->rated_kw;
}

/* An ONLINE or UNLOADING set whose breaker opened without the PMS's order. True if one did. */
static bool pms_check_trips(PmsCtx *c, uint32_t now_ms) {
    bool lost = false;
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        const bool connected = (s->state == PMS_SET_ONLINE) || (s->state == PMS_SET_UNLOADING);
        if (connected && (c->status.breaker[i] == OC_EP_BREAKER_OPEN)) {
            const OcEpEvent ev = c->status.event[i];
            if ((ev == OC_EP_EVENT_REVERSE_POWER) || (ev == OC_EP_EVENT_POLE_SLIP)) {
                pms_take_out(c, i, PMS_SET_FAILED, now_ms); /* the set itself failed */
            } else {
                pms_enter(s, PMS_SET_READY, now_ms); /* opened from outside, or by the overload trip: still good */
                s->sync_base_rpm = s->request_rpm;
                s->sync_i_rpm = 0.0f;
            }
            lost = true;
        }
    }
    return lost;
}

/* A READY set may close now: onto a dead bus, the lowest READY set; onto a live one, in synchronism. */
static bool pms_may_close(const PmsCtx *c, uint32_t i, uint32_t now_ms) {
    const PmsSet *s = &c->set[i];
    bool ok = false;
    if (pms_gen_fresh(c, s, now_ms) && s->gen.close_permitted) {
        if (c->status.blackout) {
            ok = true; /* the caller lets one set close at a time: the first one permitted */
        } else {
            const PmsParams *p = c->p;
            ok = s->gen.slip_valid && s->gen.angle_valid && (s->gen.slip_hz > -p->sync_slip_hz) &&
                 (s->gen.slip_hz < p->sync_slip_hz) && (s->gen.angle_deg >= p->sync_angle_min_deg) &&
                 (s->gen.angle_deg <= p->sync_angle_max_deg);
        }
    }
    return ok;
}

/* The online sets' common trim over rated_rpm, without moving any request. */
static void pms_recentre(PmsCtx *c) {
    float sum = 0.0f;
    uint32_t n = 0U;
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        const PmsSet *s = &c->set[i];
        if ((s->state == PMS_SET_ONLINE) && !pms_out_of_control(s)) {
            sum += s->share_rpm;
            n++;
        }
    }
    if (n > 0U) {
        const float mean = sum / (float)n;
        c->trim_rpm += mean;
        for (uint32_t i = 0U; i < c->p->n_sets; i++) {
            PmsSet *s = &c->set[i];
            if ((s->state == PMS_SET_ONLINE) || (s->state == PMS_SET_UNLOADING)) {
                s->share_rpm -= mean;
            }
        }
    }
}

/* Each set's own transitions. */
static void pms_step_sets(PmsCtx *c, uint32_t now_ms) {
    const PmsParams *p = c->p;
    for (uint32_t i = 0U; i < p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        const float band = p->rated_rpm * p->ready_band_pct / PMS_PCT;
        const bool up_to_speed = pms_fresh(s->eec1_seen, s->eec1_ms, now_ms, p->eec1_timeout_ms) &&
                                 (s->rpm >= (p->rated_rpm - band)) && (s->rpm <= (p->rated_rpm + band));
        switch (s->state) {
        case PMS_SET_STARTING:
            if (s->control_lost || pms_elapsed(s->state_ms, now_ms, p->start_timeout_ms)) {
                pms_take_out(c, i, PMS_SET_FAILED, now_ms);
            } else if (up_to_speed) {
                pms_enter(s, PMS_SET_READY, now_ms);
                s->sync_base_rpm = s->request_rpm;
                s->sync_i_rpm = 0.0f;
            } else {
                /* coming up */
            }
            break;
        case PMS_SET_READY:
            if (s->control_lost || pms_elapsed(s->state_ms, now_ms, p->sync_timeout_ms)) {
                pms_take_out(c, i, PMS_SET_FAILED, now_ms);
            } else if (!pms_count(c).closing && pms_may_close(c, i, now_ms)) {
                c->order_breaker[i] = OC_EP_ORDER_ON;
                pms_enter(s, PMS_SET_CLOSING, now_ms);
            } else {
                /* waiting, or synchronising */
            }
            break;
        case PMS_SET_CLOSING:
            if (c->status.breaker[i] == OC_EP_BREAKER_CLOSED) {
                if (pms_count(c).online == 0U) {
                    c->trim_rpm = s->request_rpm - p->rated_rpm; /* the first set: its request becomes the trim */
                }
                s->share_rpm = s->request_rpm - (p->rated_rpm + c->trim_rpm); /* bumpless */
                pms_enter(s, PMS_SET_ONLINE, now_ms);
                pms_recentre(c);
            } else if (pms_elapsed(s->state_ms, now_ms, p->close_timeout_ms)) {
                s->close_tries++;
                if (s->close_tries >= p->close_attempts) {
                    pms_take_out(c, i, PMS_SET_FAILED, now_ms);
                } else {
                    pms_enter(s, PMS_SET_READY, now_ms); /* refused, or the order lost: synchronise again */
                }
            } else {
                /* closing */
            }
            break;
        case PMS_SET_UNLOADING: {
            const PmsCount n = pms_count(c);
            const bool low = pms_gen_fresh(c, s, now_ms) && s->gen.kw_valid &&
                             (s->gen.kw < (p->rated_kw * p->unload_pct / PMS_PCT));
            const bool others_carry = c->status.load_valid && (c->status.load_kw <= pms_rating_kw(c, n.online));
            if (low || (pms_elapsed(s->state_ms, now_ms, p->unload_timeout_ms) && others_carry)) {
                pms_take_out(c, i, pms_out_of_control(s) ? PMS_SET_FAILED : PMS_SET_OFF, now_ms);
            }
            break;
        }
        default:
            /* OFF, ONLINE, FAILED: decided below */
            break;
        }
    }
}

/* The next set to start: the lowest OFF one, or PMS_MAX_SETS if none. */
static uint32_t pms_next_off(const PmsCtx *c) {
    uint32_t next = PMS_MAX_SETS;
    for (uint32_t i = c->p->n_sets; i > 0U; i--) {
        if (c->set[i - 1U].state == PMS_SET_OFF) {
            next = i - 1U;
        }
    }
    return next;
}

/* The highest ONLINE set under control, or PMS_MAX_SETS if none. */
static uint32_t pms_last_online(const PmsCtx *c) {
    uint32_t last = PMS_MAX_SETS;
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        if ((c->set[i].state == PMS_SET_ONLINE) && !pms_out_of_control(&c->set[i])) {
            last = i;
        }
    }
    return last;
}

/* Sets in and out of service, from the load. */
static void pms_plan(PmsCtx *c, uint32_t now_ms) {
    const PmsParams *p = c->p;
    const PmsCount n = pms_count(c);
    const float load = c->status.load_valid ? c->status.load_kw : 0.0f;
    const uint32_t needed = c->status.blackout ? (uint32_t)p->blackout_sets : (uint32_t)p->min_online;

    /* Start: too few sets, too much load, or a shed the online sets cannot restore. */
    const bool heavy = load > (pms_rating_kw(c, n.online) * p->start_load_pct / PMS_PCT);
    if (!heavy || (n.coming > 0U)) {
        c->start_cond_ms = now_ms;
    }
    const bool short_for_shed =
        c->shed_by_pms && ((pms_rating_kw(c, n.online) * p->restore_pct / PMS_PCT) < c->shed_load_kw);
    uint32_t have = n.online + n.coming;
    if (have < needed) {
        const uint32_t ceiling = c->status.blackout ? needed : (have + 1U); /* outside a blackout, one at a time */
        while ((have < ceiling) && (pms_next_off(c) < PMS_MAX_SETS)) {
            pms_order_start(c, pms_next_off(c), now_ms);
            have++;
        }
    } else if ((n.coming == 0U) && (short_for_shed || pms_elapsed(c->start_cond_ms, now_ms, p->start_delay_ms))) {
        if (pms_next_off(c) < PMS_MAX_SETS) {
            pms_order_start(c, pms_next_off(c), now_ms);
        }
        c->start_cond_ms = now_ms;
    } else {
        /* enough sets */
    }

    /* A set out of the PMS's control leaves once the others are enough, or nothing can replace it. */
    const PmsCount m = pms_count(c);
    for (uint32_t i = 0U; i < p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        if ((s->state == PMS_SET_ONLINE) && pms_out_of_control(s) &&
            ((m.online >= p->min_online) || ((m.coming == 0U) && (pms_next_off(c) == PMS_MAX_SETS)))) {
            pms_enter(s, PMS_SET_UNLOADING, now_ms);
        }
    }

    /* Stop: the load allows one set less, nothing coming or going, nothing shed. */
    const PmsCount k = pms_count(c);
    const bool light = (k.online > p->min_online) &&
                       (load < (pms_rating_kw(c, k.online - 1U) * p->stop_load_pct / PMS_PCT));
    if (!light || (k.coming > 0U) || (k.leaving > 0U) || c->status.shed) {
        c->stop_cond_ms = now_ms;
    } else if (pms_elapsed(c->stop_cond_ms, now_ms, p->stop_delay_ms)) {
        const uint32_t last = pms_last_online(c);
        if (last < PMS_MAX_SETS) {
            pms_enter(&c->set[last], PMS_SET_UNLOADING, now_ms);
        }
        c->stop_cond_ms = now_ms;
    } else {
        /* not yet */
    }
}

/* Shedding and restoring the non-essential load. */
static void pms_shedding(PmsCtx *c, bool set_lost, uint32_t now_ms) {
    const PmsParams *p = c->p;
    if (c->status.shed) {
        /* shed: by the PMS, or by the switchboard's own control */
    } else {
        if (pms_elapsed(c->shed_ms, now_ms, p->status_timeout_ms)) {
            c->shed_by_pms = false; /* restored from outside, or the order never taken */
        }
        if (c->status.load_valid && !c->status.blackout) {
            c->load_before_kw = c->status.load_kw;
        }
    }
    if (!c->status.overload) {
        c->overload_ms = now_ms;
    }
    const bool blackout_edge = c->status.blackout && !c->was_blackout;
    c->was_blackout = c->status.blackout;
    if (set_lost || blackout_edge || pms_elapsed(c->overload_ms, now_ms, p->shed_overload_ms)) {
        pms_shed(c, now_ms);
    }
    const PmsCount n = pms_count(c);
    const bool covered = (n.online >= p->min_online) && !c->status.blackout &&
                         ((pms_rating_kw(c, n.online) * p->restore_pct / PMS_PCT) >= c->shed_load_kw);
    if (!(c->shed_by_pms && c->status.shed && covered)) {
        c->restore_cond_ms = now_ms;
    } else if (pms_elapsed(c->restore_cond_ms, now_ms, p->restore_delay_ms)) {
        c->order_shed = OC_EP_ORDER_OFF;
        c->shed_by_pms = false;
    } else {
        /* not yet */
    }
}

/* The speed loops: the online sets' trim and shares, the synchronising sets' slip. */
static void pms_regulate(PmsCtx *c, float dt_s, uint32_t now_ms) {
    const PmsParams *p = c->p;
    float sum_kw = 0.0f;
    uint32_t n_kw = 0U;
    for (uint32_t i = 0U; i < p->n_sets; i++) {
        const PmsSet *s = &c->set[i];
        if ((s->state == PMS_SET_ONLINE) && !pms_out_of_control(s) && pms_gen_fresh(c, s, now_ms) && s->gen.kw_valid) {
            sum_kw += s->gen.kw;
            n_kw++;
        }
    }
    if (c->status.blackout) {
        c->trim_rpm = 0.0f;
    } else if (c->status.bus_hz_valid && (pms_count(c).online > 0U)) {
        c->trim_rpm += p->freq_ki_rpm_per_hz_s * (p->rated_hz - c->status.bus_hz) * dt_s;
    } else {
        /* nothing to regulate */
    }
    c->trim_rpm = pms_clampf(c->trim_rpm, p->min_rpm - p->rated_rpm, p->max_rpm - p->rated_rpm);
    const float mean_kw = (n_kw > 0U) ? (sum_kw / (float)n_kw) : 0.0f;
    for (uint32_t i = 0U; i < p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        if ((s->state == PMS_SET_ONLINE) && !pms_out_of_control(s) && pms_gen_fresh(c, s, now_ms) && s->gen.kw_valid) {
            s->share_rpm += p->share_ki_rpm_per_pu_s * ((mean_kw - s->gen.kw) / p->rated_kw) * dt_s;
        } else if (s->state == PMS_SET_UNLOADING) {
            s->share_rpm -= p->unload_rpm_per_s * dt_s;
        } else {
            /* no share */
        }
    }
    pms_recentre(c);

    for (uint32_t i = 0U; i < p->n_sets; i++) {
        PmsSet *s = &c->set[i];
        float r = s->request_rpm;
        switch (s->state) {
        case PMS_SET_ONLINE:
        case PMS_SET_UNLOADING:
            r = p->rated_rpm + c->trim_rpm + s->share_rpm;
            break;
        case PMS_SET_READY:
            if (c->status.blackout) {
                r = p->rated_rpm;
            } else if (pms_gen_fresh(c, s, now_ms) && s->gen.slip_valid && s->gen.angle_valid) {
                /* The slip aimed at brings the angle to the middle of the window, at most sync_slip_hz. */
                const float mid = 0.5f * (p->sync_angle_min_deg + p->sync_angle_max_deg);
                const float aim = p->sync_slip_hz * pms_clampf((mid - s->gen.angle_deg) / p->sync_angle_span_deg, -1.0f, 1.0f);
                const float e = aim - s->gen.slip_hz;
                s->sync_i_rpm += p->sync_ki_rpm_per_hz_s * e * dt_s;
                s->sync_i_rpm = pms_clampf(s->sync_i_rpm, p->min_rpm - s->sync_base_rpm, p->max_rpm - s->sync_base_rpm);
                r = s->sync_base_rpm + (p->sync_kp_rpm_per_hz * e) + s->sync_i_rpm;
            } else {
                /* hold */
            }
            break;
        case PMS_SET_STARTING:
            r = (c->status.bus_hz_valid && !c->status.blackout) ? (p->rated_rpm * c->status.bus_hz / p->rated_hz)
                                                                 : p->rated_rpm;
            break;
        case PMS_SET_CLOSING:
            break; /* held */
        default:
            r = p->rated_rpm; /* OFF, FAILED */
            break;
        }
        s->request_rpm = pms_clampf(r, p->min_rpm, p->max_rpm);
    }
}

static PmsAlarm pms_alarm(const PmsCtx *c) {
    bool not_controlled = false;
    bool engine_lost = false;
    bool failed = false;
    for (uint32_t i = 0U; i < c->p->n_sets; i++) {
        not_controlled = not_controlled || c->set[i].control_lost;
        engine_lost = engine_lost || c->set[i].engine_lost;
        failed = failed || (c->set[i].state == PMS_SET_FAILED);
    }
    PmsAlarm a = PMS_ALARM_NONE;
    if (c->switchboard_lost) {
        a = PMS_ALARM_SWITCHBOARD_LOST;
    } else if (not_controlled) {
        a = PMS_ALARM_SET_NOT_CONTROLLED;
    } else if (engine_lost) {
        a = PMS_ALARM_SET_STATUS_LOST;
    } else if (failed) {
        a = PMS_ALARM_SET_FAILED;
    } else {
        /* none */
    }
    return a;
}

static void pms_encode_tsc1(PmsCtx *c, uint32_t i, J1939Frame *f) {
    PmsSet *s = &c->set[i];
    const J1939Tsc1 t = {
        .override_mode = J1939_OVERRIDE_SPEED,
        .speed_conditions = 0U,
        .mode_priority = 3U,
        .requested_speed_valid = true,
        .requested_speed_rpm = s->request_rpm,
        .requested_torque_valid = false,
        .requested_torque_pct = 0.0f,
        .message_counter = s->tsc1_counter,
        .checksum_valid = false, /* decode only */
    };
    j1939_encode_tsc1(&t, c->p->source_address, c->p->set_address[i], f);
    s->tsc1_counter = (uint8_t)((uint8_t)(s->tsc1_counter + 1U) & 0x0FU); /* SPN 4206: 15 wraps to 0 */
}

/* The orders collected this step, in one OC_EP_BREAKER; false if there is none. */
static bool pms_encode_orders(PmsCtx *c, J1939Frame *f) {
    OcEpBreaker m;
    bool any = c->order_shed != OC_EP_ORDER_NONE;
    for (uint32_t i = 0U; i < PMS_MAX_SETS; i++) {
        m.breaker[i] = c->order_breaker[i];
        m.set[i] = c->order_set[i];
        any = any || (c->order_breaker[i] != OC_EP_ORDER_NONE) || (c->order_set[i] != OC_EP_ORDER_NONE);
        c->order_breaker[i] = OC_EP_ORDER_NONE;
        c->order_set[i] = OC_EP_ORDER_NONE;
    }
    m.shed = c->order_shed;
    m.counter = c->breaker_counter;
    c->order_shed = OC_EP_ORDER_NONE;
    if (any) {
        oc_encode_ep_breaker(&m, c->p->source_address, f);
        c->breaker_counter = (uint8_t)((uint8_t)(c->breaker_counter + 1U) & 0x0FU);
        c->breaker_frames++;
    }
    return any;
}

/* The PMS's DM1: amber and one DTC with an alarm, nothing without. Always one frame. */
static void pms_encode_own_dm1(const PmsCtx *c, J1939Frame *f) {
    J1939Dm1 dm1 = { 0 };
    const bool alarm = c->alarm != PMS_ALARM_NONE;
    dm1.mil = J1939_LAMP_OFF;
    dm1.red_stop = J1939_LAMP_OFF;
    dm1.amber_warning = alarm ? J1939_LAMP_ON : J1939_LAMP_OFF;
    dm1.protect = J1939_LAMP_OFF;
    if (alarm) {
        dm1.dtc[0].spn = PMS_DM1_SPN_BASE + (uint32_t)c->alarm;
        dm1.dtc[0].fmi = PMS_DM1_FMI;
        dm1.dtc[0].oc = 1U;
        dm1.n_dtc = 1U;
    }
    f->id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, c->p->source_address);
    f->dlc = 8U;
    (void)j1939_encode_dm1(&dm1, f->data, sizeof(f->data)); /* one DTC: always 8 bytes */
}

size_t pms_step(PmsCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap) {
    const PmsParams *p = c->p;
    const size_t room = (cap < PMS_MAX_FRAMES) ? cap : PMS_MAX_FRAMES;
    size_t n = 0U;
    const bool first = !c->stepped;
    float dt_s = 0.0f;
    if (first) {
        c->stepped = true;
        c->status_ms = now_ms; /* the status timeout counts from the first step until the first status */
    } else {
        dt_s = pms_clampf((float)(uint32_t)(now_ms - c->last_ms) / PMS_MS_PER_S, 0.0f, PMS_MAX_DT_S);
    }
    c->last_ms = now_ms;

    c->switchboard_lost = !pms_fresh(true, c->status_ms, now_ms, p->status_timeout_ms);
    const bool status_lost = pms_update_control(c, now_ms);
    if (c->status_seen && !c->switchboard_lost) {
        const bool tripped = pms_check_trips(c, now_ms);
        const bool set_lost = tripped || status_lost;
        pms_step_sets(c, now_ms);
        pms_plan(c, now_ms);
        pms_shedding(c, set_lost, now_ms);
        pms_regulate(c, dt_s, now_ms);
    } else {
        for (uint32_t i = 0U; i < PMS_MAX_SETS; i++) { /* lost: nothing goes to the switchboard */
            c->order_breaker[i] = OC_EP_ORDER_NONE;
            c->order_set[i] = OC_EP_ORDER_NONE;
        }
        c->order_shed = OC_EP_ORDER_NONE;
    }
    c->alarm = pms_alarm(c);

    /* Two sets' TSC1 per step: sets 1 and 2, then 3 and 4. */
    const uint32_t base = (c->step_count % 2U) * 2U;
    c->step_count++;
    for (uint32_t k = base; k < (base + 2U); k++) {
        if ((k < p->n_sets) && (n < room)) {
            pms_encode_tsc1(c, k, &out[n]);
            n++;
        }
    }
    if ((n < room) && pms_encode_orders(c, &out[n])) {
        n++;
    }
    if ((first || pms_elapsed(c->dm1_ms, now_ms, PMS_DM1_PERIOD_MS)) && (n < room)) {
        pms_encode_own_dm1(c, &out[n]);
        n++;
        c->dm1_ms = now_ms;
    }
    return n;
}
