/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file elec.c
 * @brief The electrical plant. See elec.h.
 */

#include <opencrank/elec.h>

#include <math.h>
#include <string.h>

#define ELEC_PI 3.14159265358979323846
#define ELEC_POLE_SLIP_RAD (ELEC_PI / 2.0)
#define ELEC_MIN_SPEED_FRAC 0.1 /* the torque of a set far below speed is computed at 10 % of rated */

static double wrap(double a) {
    double w = fmod(a + ELEC_PI, 2.0 * ELEC_PI);
    if (w < 0.0) {
        w += 2.0 * ELEC_PI;
    }
    return w - ELEC_PI;
}

void elec_init(ElecState *s) {
    memset(s, 0, sizeof(*s));
    s->blackout = true;
}

double elec_rated_kw(const ElecParams *p) {
    return p->rated_kva * p->power_factor;
}

bool elec_sync_state(const ElecState *s, const ElecParams *p, size_t i, double *slip_hz, double *angle_deg) {
    if (i >= ELEC_MAX_GENERATORS || s->blackout) {
        return false;
    }
    *slip_hz = (s->speed_pu[i] - s->bus_speed_pu) * p->rated_hz;
    *angle_deg = wrap(s->theta_rad[i] - s->bus_theta_rad) * 180.0 / ELEC_PI;
    return true;
}

static bool any_closing(const ElecState *s) {
    for (size_t i = 0U; i < ELEC_MAX_GENERATORS; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSING) {
            return true;
        }
    }
    return false;
}

bool elec_close_permitted(const ElecState *s, const ElecParams *p, size_t i) {
    if (i >= ELEC_MAX_GENERATORS || s->breaker[i] != ELEC_BREAKER_OPEN) {
        return false;
    }
    bool ok;
    if (s->blackout) {
        /* A dead bus: the set near rated frequency, and no other set already closing onto it. */
        ok = !any_closing(s) && (fabs(s->speed_pu[i] - 1.0) * 100.0 <= p->dead_bus_max_dev_pct);
    } else {
        double slip_hz = 0.0;
        double angle_deg = 0.0;
        (void)elec_sync_state(s, p, i, &slip_hz, &angle_deg);
        ok = (fabs(slip_hz) <= p->sync_max_slip_hz) && (fabs(angle_deg) <= p->sync_max_angle_deg);
    }
    return ok;
}

void elec_order_breaker(ElecState *s, const ElecParams *p, size_t i, bool close) {
    if (i >= ELEC_MAX_GENERATORS) {
        return;
    }
    s->event[i] = ELEC_EVENT_NONE;
    if (!close) {
        s->breaker[i] = ELEC_BREAKER_OPEN;
        s->closing_ms[i] = 0U;
        return;
    }
    if (s->breaker[i] != ELEC_BREAKER_OPEN) {
        return;
    }
    if (elec_close_permitted(s, p, i)) {
        s->breaker[i] = ELEC_BREAKER_CLOSING;
        s->closing_ms[i] = 0U;
    } else {
        s->event[i] = ELEC_EVENT_REFUSED;
    }
}

void elec_order_shed(ElecState *s, bool shed) {
    s->shed = shed;
}

/* The bus with the breakers as they are: its speed, angle and load, and each
 * connected set's power. Returns the index of a set that has slipped a pole,
 * or n if none has. */
static size_t solve_bus(ElecState *s, const ElecParams *p, const ElecInputs *in, size_t n) {
    const double rated_kw = elec_rated_kw(p);
    const double ps = p->sync_pu_per_rad * rated_kw;
    const double pd = p->damping_pu * rated_kw;
    size_t m = 0U;
    size_t ref = n;
    double speed_sum = 0.0;
    for (size_t i = 0U; i < n; i++) {
        s->gen_kw[i] = 0.0;
        if (s->breaker[i] == ELEC_BREAKER_CLOSED) {
            if (ref == n) {
                ref = i;
            }
            m++;
            speed_sum += s->speed_pu[i];
        }
    }
    s->blackout = m == 0U;
    s->overload = false;
    if (s->blackout) {
        s->bus_speed_pu = 0.0;
        s->bus_hz = 0.0;
        s->load_kw = 0.0;
        return n;
    }
    s->bus_speed_pu = speed_sum / (double)m; /* equal sets: equal weights P_d */
    s->bus_hz = s->bus_speed_pu * p->rated_hz;
    const double at_rated = in->essential_kw + (s->shed ? 0.0 : in->nonessential_kw);
    double load = at_rated * (1.0 + p->load_freq_factor * (s->bus_speed_pu - 1.0));
    if (load < 0.0) {
        load = 0.0;
    }
    s->load_kw = load;
    s->overload = load > (double)m * rated_kw;

    /* The bus angle, relative to the first connected set: sum(P_i) = load. */
    double rel_sum = 0.0;
    for (size_t i = 0U; i < n; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSED) {
            rel_sum += wrap(s->theta_rad[i] - s->theta_rad[ref]);
        }
    }
    const double bus_rel = (ps * rel_sum - load) / (ps * (double)m);
    s->bus_theta_rad = wrap(s->theta_rad[ref] + bus_rel);
    size_t slipped = n;
    for (size_t i = 0U; i < n; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSED) {
            const double delta = wrap(s->theta_rad[i] - s->theta_rad[ref]) - bus_rel;
            s->gen_kw[i] = ps * delta + pd * (s->speed_pu[i] - s->bus_speed_pu);
            if (fabs(delta) > ELEC_POLE_SLIP_RAD && slipped == n) {
                slipped = i;
            }
        }
    }
    return slipped;
}

/* solve_bus(), opening any set that has slipped a pole and solving again. */
static void solve_bus_protected(ElecState *s, const ElecParams *p, const ElecInputs *in, size_t n) {
    for (size_t k = 0U; k <= n; k++) {
        const size_t slipped = solve_bus(s, p, in, n);
        if (slipped == n) {
            return;
        }
        s->breaker[slipped] = ELEC_BREAKER_OPEN;
        s->event[slipped] = ELEC_EVENT_POLE_SLIP;
        s->reverse_ms[slipped] = 0U;
    }
}

/* Counts the time the load has been above the overload setting, and opens
 * one breaker when it reaches the delay. True if it opened one. */
static bool overload_trip(ElecState *s, const ElecParams *p, size_t n, uint32_t dt_ms) {
    size_t closed = 0U;
    size_t most = n;
    for (size_t i = 0U; i < n; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSED) {
            closed++;
            if (most == n || s->gen_kw[i] > s->gen_kw[most]) {
                most = i;
            }
        }
    }
    const double setting_kw = p->overload_pct / 100.0 * (double)closed * elec_rated_kw(p);
    if (closed == 0U || s->load_kw <= setting_kw) {
        s->overload_ms = 0U;
        return false;
    }
    s->overload_ms += dt_ms;
    if (s->overload_ms < p->overload_ms) {
        return false;
    }
    s->breaker[most] = ELEC_BREAKER_OPEN;
    s->event[most] = ELEC_EVENT_OVERLOAD;
    s->reverse_ms[most] = 0U;
    s->overload_ms = 0U;
    return true;
}

void elec_step(ElecState *s, const ElecParams *p, const ElecInputs *in, uint32_t dt_ms) {
    const size_t n = (in->n > ELEC_MAX_GENERATORS) ? ELEC_MAX_GENERATORS : in->n;
    const double dt = (double)dt_ms / 1000.0;
    const double w_rated = 2.0 * ELEC_PI * p->rated_hz;

    /* 1. Angles, from the speeds before the step. */
    for (size_t i = 0U; i < n; i++) {
        s->speed_pu[i] = in->rpm[i] / p->rated_rpm;
        s->theta_rad[i] = wrap(s->theta_rad[i] + (s->speed_pu[i] - 1.0) * w_rated * dt);
    }

    /* 2. Breakers that finish closing. */
    for (size_t i = 0U; i < n; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSING) {
            s->closing_ms[i] += dt_ms;
            if (s->closing_ms[i] >= p->breaker_close_ms) {
                s->breaker[i] = ELEC_BREAKER_CLOSED;
            }
        }
    }

    /* 3. The bus, then reverse power, which may open a breaker and change it. */
    solve_bus_protected(s, p, in, n);
    const double reverse_kw = -p->reverse_power_pct / 100.0 * elec_rated_kw(p);
    bool opened = false;
    for (size_t i = 0U; i < n; i++) {
        if (s->breaker[i] == ELEC_BREAKER_CLOSED && s->gen_kw[i] < reverse_kw) {
            s->reverse_ms[i] += dt_ms;
            if (s->reverse_ms[i] >= p->reverse_power_ms) {
                s->breaker[i] = ELEC_BREAKER_OPEN;
                s->event[i] = ELEC_EVENT_REVERSE_POWER;
                s->reverse_ms[i] = 0U;
                opened = true;
            }
        } else {
            s->reverse_ms[i] = 0U;
        }
    }
    if (opened) {
        solve_bus_protected(s, p, in, n);
    }

    /* 4. The overload trip: the load above its setting for its delay opens the
     *    most loaded set's breaker (the first one on a tie), then the bus is
     *    solved again; the delay starts over for the sets left. */
    if (overload_trip(s, p, n, dt_ms)) {
        solve_bus_protected(s, p, in, n);
    }

    /* 5. Torques on the engines: the mechanical power through the generator's efficiency. */
    for (size_t i = 0U; i < ELEC_MAX_GENERATORS; i++) {
        s->torque_nm[i] = 0.0;
    }
    const double min_w = ELEC_MIN_SPEED_FRAC * p->rated_rpm * 2.0 * ELEC_PI / 60.0;
    for (size_t i = 0U; i < n; i++) {
        const double kw = s->gen_kw[i];
        const double mech_w = 1000.0 * ((kw >= 0.0) ? (kw / p->efficiency) : (kw * p->efficiency));
        double w = fabs(in->rpm[i]) * 2.0 * ELEC_PI / 60.0;
        if (w < min_w) {
            w = min_w;
        }
        s->torque_nm[i] = mech_w / w;
    }
}
