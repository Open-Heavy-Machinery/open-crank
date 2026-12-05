/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_elec.c
 * @brief The electrical plant (v0.7): the switchboard's rules (sim/elec) with
 *        the sets' speeds given by hand, the synchronising coupling's
 *        stability at the bench's 10 ms step, and the machine power on the
 *        bench: load sharing by droop, the breakers driven by elec.genN.close,
 *        a blackout, and the trace's columns.
 *
 * The tolerances were written with the tests, before they were first run
 * (ROADMAP v0.7, exit criterion 3).
 */

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "check.h"
#include <opencrank/elec.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/loop.h>
#include <opencrank/runtime/trace.h>

#define PI 3.14159265358979323846
#define DT_MS 10U

static const ElecParams *msb(void) {
    const OcBenchConfig *c = oc_bench_machine("power");
    CHECK(c != NULL);
    CHECK(c->elec != NULL);
    return c->elec;
}

/* One step with every set at @p rpm, @p kw of essential load. */
static void step_all(ElecState *s, const ElecParams *p, size_t n, double rpm, double kw) {
    ElecInputs in;
    memset(&in, 0, sizeof(in));
    in.n = n;
    for (size_t i = 0U; i < n; i++) {
        in.rpm[i] = rpm;
    }
    in.essential_kw = kw;
    elec_step(s, p, &in, DT_MS);
}

/* Closes set i onto the bus as it is, and steps until the breaker has closed. */
static void close_set(ElecState *s, const ElecParams *p, size_t n, size_t i, double kw) {
    elec_order_breaker(s, p, i, true);
    CHECK(s->breaker[i] == ELEC_BREAKER_CLOSING);
    for (uint32_t t = 0U; t < p->breaker_close_ms; t += DT_MS) {
        step_all(s, p, n, p->rated_rpm, kw);
    }
    CHECK(s->breaker[i] == ELEC_BREAKER_CLOSED);
}

/* A dead bus: the first set closes after the breaker's closing time, not a
 * step sooner, and carries the whole load alone. */
static void test_dead_bus_close(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    CHECK(s.blackout);
    step_all(&s, p, 4U, p->rated_rpm, 500.0);
    CHECK(s.blackout);
    CHECK(s.load_kw == 0.0);
    elec_order_breaker(&s, p, 0U, true);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSING);
    const uint32_t steps = p->breaker_close_ms / DT_MS;
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 4U, p->rated_rpm, 500.0);
        CHECK(s.breaker[0] == ELEC_BREAKER_CLOSING);
        CHECK(s.blackout);
    }
    step_all(&s, p, 4U, p->rated_rpm, 500.0);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
    CHECK(!s.blackout);
    CHECK_NEAR(s.bus_hz, p->rated_hz, 1e-9);
    CHECK_NEAR(s.load_kw, 500.0, 1e-9);
    CHECK_NEAR(s.gen_kw[0], 500.0, 1e-9);
    /* The torque on its engine: the shaft power through the efficiency, at its speed. */
    const double w = p->rated_rpm * 2.0 * PI / 60.0;
    CHECK_NEAR(s.torque_nm[0], 500.0e3 / p->efficiency / w, 1e-6);
    CHECK(s.torque_nm[1] == 0.0);
}

/* Onto a dead bus: within dead_bus_max_dev_pct of rated speed only, and one set at a time. */
static void test_dead_bus_rules(void) {
    const ElecParams *p = msb();
    const double out = p->rated_rpm * (1.0 - (p->dead_bus_max_dev_pct + 0.5) / 100.0);
    const double in = p->rated_rpm * (1.0 - (p->dead_bus_max_dev_pct - 0.5) / 100.0);
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 2U, out, 0.0);
    elec_order_breaker(&s, p, 0U, true);
    CHECK(s.breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(s.event[0] == ELEC_EVENT_REFUSED);
    step_all(&s, p, 2U, in, 0.0);
    elec_order_breaker(&s, p, 0U, true);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSING);
    CHECK(s.event[0] == ELEC_EVENT_NONE);
    /* A second set onto the same dead bus while the first is closing. */
    elec_order_breaker(&s, p, 1U, true);
    CHECK(s.breaker[1] == ELEC_BREAKER_OPEN);
    CHECK(s.event[1] == ELEC_EVENT_REFUSED);
    /* An order to open clears the event and stops a closing breaker. */
    elec_order_breaker(&s, p, 0U, false);
    CHECK(s.breaker[0] == ELEC_BREAKER_OPEN);
    elec_order_breaker(&s, p, 1U, false);
    CHECK(s.event[1] == ELEC_EVENT_NONE);
}

/* A live bus: the synchronism check refuses a slip or an angle outside its window. */
static void test_sync_check(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    close_set(&s, p, 2U, 0U, 0.0);

    /* Slip: set 2 faster than the bus by more than the window, then within it. */
    ElecInputs in;
    memset(&in, 0, sizeof(in));
    in.n = 2U;
    in.rpm[0] = p->rated_rpm;
    in.rpm[1] = p->rated_rpm * (1.0 + 1.5 * p->sync_max_slip_hz / p->rated_hz);
    elec_step(&s, p, &in, DT_MS);
    double slip = 0.0;
    double angle = 0.0;
    CHECK(elec_sync_state(&s, p, 1U, &slip, &angle));
    CHECK_NEAR(slip, 1.5 * p->sync_max_slip_hz, 1e-9);
    elec_order_breaker(&s, p, 1U, true);
    CHECK(s.event[1] == ELEC_EVENT_REFUSED);

    /* Angle: in step, but 1.5 times the window apart, then half of it. */
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    s.theta_rad[1] = s.bus_theta_rad + 1.5 * p->sync_max_angle_deg * PI / 180.0;
    elec_order_breaker(&s, p, 1U, true);
    CHECK(s.event[1] == ELEC_EVENT_REFUSED);
    s.theta_rad[1] = s.bus_theta_rad - 0.5 * p->sync_max_angle_deg * PI / 180.0;
    CHECK(elec_sync_state(&s, p, 1U, &slip, &angle));
    CHECK_NEAR(angle, -0.5 * p->sync_max_angle_deg, 1e-9);
    elec_order_breaker(&s, p, 1U, true);
    CHECK(s.breaker[1] == ELEC_BREAKER_CLOSING);
    CHECK(s.event[1] == ELEC_EVENT_NONE);
}

/* The sets' powers add up to the load, at any speeds and angles. */
static void test_power_balance(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 3U, p->rated_rpm, 0.0);
    close_set(&s, p, 3U, 0U, 0.0);
    close_set(&s, p, 3U, 1U, 0.0);
    close_set(&s, p, 3U, 2U, 0.0);
    ElecInputs in;
    memset(&in, 0, sizeof(in));
    in.n = 3U;
    in.essential_kw = 1500.0;
    in.nonessential_kw = 300.0;
    for (int k = 0; k < 200; k++) {
        in.rpm[0] = p->rated_rpm * (1.0 + 0.002 * sin(0.10 * k));
        in.rpm[1] = p->rated_rpm * (1.0 + 0.002 * sin(0.13 * k + 1.0));
        in.rpm[2] = p->rated_rpm * (1.0 - 0.001 * cos(0.07 * k));
        elec_step(&s, p, &in, DT_MS);
        CHECK_NEAR(s.gen_kw[0] + s.gen_kw[1] + s.gen_kw[2], s.load_kw, 1e-6);
        const double mean = (in.rpm[0] + in.rpm[1] + in.rpm[2]) / 3.0;
        CHECK_NEAR(s.bus_speed_pu, mean / p->rated_rpm, 1e-12);
    }
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED && s.breaker[1] == ELEC_BREAKER_CLOSED &&
          s.breaker[2] == ELEC_BREAKER_CLOSED);
}

/* The load with the frequency (load_freq_factor), shedding, and the overload flag. */
static void test_load(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    ElecInputs in;
    memset(&in, 0, sizeof(in));
    in.n = 1U;
    in.rpm[0] = 0.98 * p->rated_rpm;
    in.essential_kw = 600.0;
    in.nonessential_kw = 200.0;
    elec_step(&s, p, &in, DT_MS);
    CHECK_NEAR(s.load_kw, 800.0 * (1.0 - 0.02 * p->load_freq_factor), 1e-9);
    CHECK(!s.overload);
    elec_order_shed(&s, true);
    elec_step(&s, p, &in, DT_MS);
    CHECK(s.shed);
    CHECK_NEAR(s.load_kw, 600.0 * (1.0 - 0.02 * p->load_freq_factor), 1e-9);
    elec_order_shed(&s, false);
    in.essential_kw = 1.2 * elec_rated_kw(p);
    elec_step(&s, p, &in, DT_MS);
    CHECK(s.overload);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED); /* reported at once; the trip waits for its delay */
}

/* Reverse power above its setting opens the breaker after its delay, not a step sooner. */
static void test_reverse_power(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    close_set(&s, p, 2U, 0U, 0.0);
    close_set(&s, p, 2U, 1U, 0.0);
    /* Set 2 behind set 1 at no load: each is half the lag from the bus, and set 2
     * runs as a motor at twice the reverse-power setting. */
    const double lag = 4.0 * (p->reverse_power_pct / 100.0) / p->sync_pu_per_rad;
    s.theta_rad[1] -= lag;
    const uint32_t steps = p->reverse_power_ms / DT_MS;
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 2U, p->rated_rpm, 0.0);
        CHECK(s.breaker[1] == ELEC_BREAKER_CLOSED);
    }
    CHECK_NEAR(s.gen_kw[1], -2.0 * (p->reverse_power_pct / 100.0) * elec_rated_kw(p), 1e-6);
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    CHECK(s.breaker[1] == ELEC_BREAKER_OPEN);
    CHECK(s.event[1] == ELEC_EVENT_REVERSE_POWER);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
    CHECK_NEAR(s.gen_kw[0], 0.0, 1e-9); /* solved again without set 2 */

    /* At half the setting it never trips. */
    elec_init(&s);
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    close_set(&s, p, 2U, 0U, 0.0);
    close_set(&s, p, 2U, 1U, 0.0);
    s.theta_rad[1] -= 0.25 * lag;
    for (uint32_t k = 0U; k < 2U * steps; k++) {
        step_all(&s, p, 2U, p->rated_rpm, 0.0);
    }
    CHECK(s.breaker[1] == ELEC_BREAKER_CLOSED);
}

/* The overload trip (v0.7 step 3): a load above overload_pct of the closed
 * sets' rated kW for overload_ms opens one breaker, at the delay and not a
 * step sooner; just under the setting it never trips. */
static void test_overload_trip(void) {
    const ElecParams *p = msb();
    const double rated = elec_rated_kw(p);
    const double above = (p->overload_pct + 2.0) / 100.0 * rated;
    const double below = (p->overload_pct - 0.5) / 100.0 * rated;
    const uint32_t steps = p->overload_ms / DT_MS;
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 1U, p->rated_rpm, above);
        CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
        CHECK(s.overload);
    }
    CHECK(s.overload_ms == (steps - 1U) * DT_MS);
    step_all(&s, p, 1U, p->rated_rpm, above);
    CHECK(s.breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(s.event[0] == ELEC_EVENT_OVERLOAD);
    CHECK(s.blackout); /* solved again without it: the last set */
    CHECK(s.torque_nm[0] == 0.0);
    CHECK(s.overload_ms == 0U);

    /* Just under the setting, for twice the delay: overloaded, never tripped. */
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    for (uint32_t k = 0U; k < 2U * steps; k++) {
        step_all(&s, p, 1U, p->rated_rpm, below);
    }
    CHECK(s.overload);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
    CHECK(s.event[0] == ELEC_EVENT_NONE);

    /* A load that dips under the setting starts the delay over. */
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 1U, p->rated_rpm, above);
    }
    step_all(&s, p, 1U, p->rated_rpm, below);
    CHECK(s.overload_ms == 0U);
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 1U, p->rated_rpm, above);
    }
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
}

/* The overload trip opens the most loaded set's breaker only; the others
 * stay on, and the delay starts over for them. */
static void test_overload_trips_most_loaded(void) {
    const ElecParams *p = msb();
    const double rated = elec_rated_kw(p);
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 3U, p->rated_rpm, 0.0);
    close_set(&s, p, 3U, 0U, 0.0);
    close_set(&s, p, 3U, 1U, 0.0);
    close_set(&s, p, 3U, 2U, 0.0);
    s.theta_rad[2] += 0.05; /* set 3 ahead of the others: it carries more */
    const double load = (p->overload_pct + 5.0) / 100.0 * 3.0 * rated;
    const uint32_t steps = p->overload_ms / DT_MS;
    for (uint32_t k = 1U; k < steps; k++) {
        step_all(&s, p, 3U, p->rated_rpm, load);
    }
    CHECK(s.gen_kw[2] > s.gen_kw[0] && s.gen_kw[2] > s.gen_kw[1]);
    step_all(&s, p, 3U, p->rated_rpm, load);
    CHECK(s.breaker[2] == ELEC_BREAKER_OPEN);
    CHECK(s.event[2] == ELEC_EVENT_OVERLOAD);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED && s.breaker[1] == ELEC_BREAKER_CLOSED);
    CHECK(s.event[0] == ELEC_EVENT_NONE && s.event[1] == ELEC_EVENT_NONE);
    CHECK(s.overload_ms == 0U);
    CHECK_NEAR(s.gen_kw[0] + s.gen_kw[1], s.load_kw, 1e-6);
}

/* elec_close_permitted() is the rule elec_order_breaker() applies. */
static void test_close_permitted(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 2U, p->rated_rpm * 0.5, 0.0);
    CHECK(!elec_close_permitted(&s, p, 0U)); /* a dead bus, far from rated */
    step_all(&s, p, 2U, p->rated_rpm, 0.0);
    CHECK(elec_close_permitted(&s, p, 0U));
    close_set(&s, p, 2U, 0U, 0.0);
    CHECK(!elec_close_permitted(&s, p, 0U)); /* not open */
    CHECK(elec_close_permitted(&s, p, 1U));  /* in step with the bus */
    s.theta_rad[1] = s.bus_theta_rad + 1.5 * p->sync_max_angle_deg * PI / 180.0;
    CHECK(!elec_close_permitted(&s, p, 1U));
    CHECK(!elec_close_permitted(&s, p, ELEC_MAX_GENERATORS));
}

/* More than 90 electrical degrees from the bus: opened at once, as the model's limit. */
static void test_pole_slip(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 3U, p->rated_rpm, 0.0);
    close_set(&s, p, 3U, 0U, 0.0);
    close_set(&s, p, 3U, 1U, 0.0);
    close_set(&s, p, 3U, 2U, 0.0);
    /* Set 3 150 degrees ahead of the others, no load: the bus is 50 degrees
     * ahead of sets 1 and 2, and set 3 is 100 degrees ahead of the bus. */
    s.theta_rad[2] += 150.0 * PI / 180.0;
    step_all(&s, p, 3U, p->rated_rpm, 0.0);
    CHECK(s.breaker[2] == ELEC_BREAKER_OPEN);
    CHECK(s.event[2] == ELEC_EVENT_POLE_SLIP);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED && s.breaker[1] == ELEC_BREAKER_CLOSED);
    CHECK(s.event[0] == ELEC_EVENT_NONE && s.event[1] == ELEC_EVENT_NONE);
    CHECK_NEAR(s.gen_kw[0] + s.gen_kw[1], 0.0, 1e-6); /* solved again without set 3 */

    /* A set alone slips only beyond P_s at 90 degrees: just below, it holds. */
    const double limit = p->sync_pu_per_rad * elec_rated_kw(p) * PI / 2.0;
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    step_all(&s, p, 1U, p->rated_rpm, 0.99 * limit);
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED);
    step_all(&s, p, 1U, p->rated_rpm, 1.01 * limit);
    CHECK(s.breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(s.event[0] == ELEC_EVENT_POLE_SLIP);
    CHECK(s.blackout);
}

/* The torque of a set far below speed is computed at 10 % of rated, never divided by zero. */
static void test_torque_floor(void) {
    const ElecParams *p = msb();
    ElecState s;
    elec_init(&s);
    step_all(&s, p, 1U, p->rated_rpm, 0.0);
    close_set(&s, p, 1U, 0U, 0.0);
    step_all(&s, p, 1U, 0.0, 100.0);
    const double w_floor = 0.1 * p->rated_rpm * 2.0 * PI / 60.0;
    CHECK(isfinite(s.torque_nm[0]));
    CHECK_NEAR(s.torque_nm[0], s.gen_kw[0] * 1000.0 / p->efficiency / w_floor, 1e-6);
}

/* The coupling's integration at the bench's step: two sets as bare inertias,
 * exchanging power through the bus and nothing else, stepped as the bench
 * steps them (the switchboard from the speeds before the step, then each
 * speed from its torque). With no damping the swing keeps its amplitude
 * (within 5 % over 60 s: the step is symplectic, it neither grows nor
 * decays); with the profile's damping it falls below 5 % of its start within 5 s. */
static double swing(double damping_pu, double seconds, double *first_peak) {
    ElecParams p = *msb();
    p.damping_pu = damping_pu;
    p.reverse_power_pct = 100.0; /* keep the protection out of the swing */
    const double j = 65.0;       /* the aux4s's inertia */
    ElecState s;
    elec_init(&s);
    step_all(&s, &p, 2U, p.rated_rpm, 0.0);
    close_set(&s, &p, 2U, 0U, 0.0);
    close_set(&s, &p, 2U, 1U, 0.0);
    s.theta_rad[1] += 10.0 * PI / 180.0;
    double rpm[2] = { p.rated_rpm, p.rated_rpm };
    double peak_first = 0.0;
    double peak_last = 0.0;
    const int steps = (int)(seconds * 1000.0 / DT_MS);
    for (int k = 0; k < steps; k++) {
        ElecInputs in;
        memset(&in, 0, sizeof(in));
        in.n = 2U;
        in.rpm[0] = rpm[0];
        in.rpm[1] = rpm[1];
        elec_step(&s, &p, &in, DT_MS);
        for (size_t i = 0U; i < 2U; i++) {
            rpm[i] -= s.torque_nm[i] / j * (DT_MS / 1000.0) * 60.0 / (2.0 * PI);
        }
        const double a = fabs(s.gen_kw[1]);
        if (k < 100 && a > peak_first) {
            peak_first = a; /* the first second */
        }
        if (k >= steps - 100 && a > peak_last) {
            peak_last = a; /* the last second */
        }
    }
    CHECK(s.breaker[0] == ELEC_BREAKER_CLOSED && s.breaker[1] == ELEC_BREAKER_CLOSED);
    *first_peak = peak_first;
    return peak_last;
}

static void test_coupling_stable_at_10ms(void) {
    double first = 0.0;
    double last = swing(0.0, 60.0, &first);
    CHECK(first > 100.0); /* a real swing: 10 degrees is about 200 kW */
    CHECK(last <= 1.05 * first);
    CHECK(last >= 0.95 * first);
    last = swing(msb()->damping_pu, 5.0, &first);
    CHECK(last < 0.05 * first);
}

/* ---- The machine power on the bench ---- */

static OcBench g_b; /* large: keep it off the stack */

static void set(OcBench *b, const char *name, double value) {
    OcSignalId id;
    CHECK(oc_signal_from_name(name, &id));
    oc_signals_set(&b->sig, id, value);
}

static void run_s(OcBench *b, double seconds) {
    J1939Frame tx[64];
    const int steps = (int)(seconds * 1000.0 / (double)b->cfg->step_ms + 0.5);
    for (int k = 0; k < steps; k++) {
        (void)oc_bench_step(b, tx, 64U);
    }
}

/* Starts @p n sets and closes them one after the other at no load. */
static void start_and_close(OcBench *b, const OcBenchConfig *c, size_t n) {
    oc_bench_init(b, c);
    static const char *const KEY[] = { "key_on", "engine2.key_on", "engine3.key_on", "engine4.key_on" };
    static const char *const START[] = { "start", "engine2.start", "engine3.start", "engine4.start" };
    static const char *const CLOSE[] = { "elec.gen1.close", "elec.gen2.close", "elec.gen3.close",
                                         "elec.gen4.close" };
    for (size_t i = 0U; i < n; i++) {
        set(b, KEY[i], 1.0);
    }
    run_s(b, 0.5);
    for (size_t i = 0U; i < n; i++) {
        set(b, START[i], 1.0);
    }
    run_s(b, 3.5);
    for (size_t i = 0U; i < n; i++) {
        set(b, START[i], 0.0);
    }
    run_s(b, 8.0);
    for (size_t i = 0U; i < n; i++) {
        set(b, CLOSE[i], 1.0);
        run_s(b, 0.5);
        CHECK(oc_bench_elec(b)->breaker[i] == ELEC_BREAKER_CLOSED);
    }
}

/* Identical sets share the load equally: each within 2 % of its rated kW of
 * an equal share, and together they carry the load. */
static void test_sharing_equal(void) {
    OcBench *b = &g_b;
    start_and_close(b, oc_bench_machine("power"), 4U);
    const ElecState *e = oc_bench_elec(b);
    CHECK(!e->blackout);
    set(b, "elec.essential_kw", 2000.0);
    run_s(b, 20.0);
    const double rated = elec_rated_kw(msb());
    double sum = 0.0;
    for (size_t i = 0U; i < 4U; i++) {
        CHECK_NEAR(e->gen_kw[i], e->load_kw / 4.0, 0.02 * rated);
        CHECK(e->event[i] == ELEC_EVENT_NONE);
        sum += e->gen_kw[i];
    }
    CHECK_NEAR(sum, e->load_kw, 1e-6);
    CHECK(e->load_kw > 1900.0); /* the frequency is under rated, so is the load */
    CHECK(e->bus_hz < msb()->rated_hz);
}

/* Droop decides the split: set 2 with half set 1's droop takes twice its fuel
 * in steady state (both governors' setpoints equal the common speed), within
 * 1 % of fuel, and so the larger share. Its droop is halved once both are on
 * the bus: with it halved before, the two would idle 0.13 Hz apart, outside
 * the synchronism check, and nothing in the bench yet trims a set's speed. */
static void test_sharing_by_droop(void) {
    OcBench *b = &g_b;
    const OcBenchConfig *power = oc_bench_machine("power");
    start_and_close(b, power, 2U);
    b->engine[1].four.ecu_params.droop_pct = power->engines[0].ecu->droop_pct / 2.0;
    set(b, "elec.essential_kw", 900.0);
    run_s(b, 30.0);
    const ElecState *e = oc_bench_elec(b);
    const double f1 = b->engine[0].four.plant.fuel_pct;
    const double f2 = b->engine[1].four.plant.fuel_pct;
    CHECK_NEAR(f2, 2.0 * f1, 1.0);
    CHECK_NEAR(b->engine[0].four.plant.rpm, b->engine[1].four.plant.rpm, 0.5);
    CHECK(e->gen_kw[1] > e->gen_kw[0]);
    CHECK_NEAR(e->gen_kw[0] + e->gen_kw[1], e->load_kw, 1e-6);
}

/* A torque disturbance on one set (fault.overrun_torque_nm, on engine A)
 * swings the pair; the swing dies out, and the set driven harder carries more. */
static void test_bench_swing_settles(void) {
    OcBench *b = &g_b;
    start_and_close(b, oc_bench_machine("power"), 2U);
    set(b, "elec.essential_kw", 1000.0);
    run_s(b, 20.0);
    const ElecState *e = oc_bench_elec(b);
    CHECK_NEAR(e->gen_kw[0], e->gen_kw[1], 1.0);
    set(b, "fault.overrun_torque_nm", 1000.0);
    run_s(b, 5.0);
    const double d0 = e->gen_kw[0] - e->gen_kw[1];
    run_s(b, 1.0);
    CHECK_NEAR(e->gen_kw[0] - e->gen_kw[1], d0, 1.0); /* settled */
    CHECK(d0 > 100.0);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSED && e->breaker[1] == ELEC_BREAKER_CLOSED);
}

/* Opening every breaker is a blackout: no load, no torque on the engines,
 * which go back to their own fallback speed. */
static void test_bench_blackout(void) {
    OcBench *b = &g_b;
    start_and_close(b, oc_bench_machine("power"), 2U);
    set(b, "elec.essential_kw", 600.0);
    run_s(b, 10.0);
    set(b, "elec.gen1.close", 0.0);
    set(b, "elec.gen2.close", 0.0);
    run_s(b, 0.02);
    const ElecState *e = oc_bench_elec(b);
    CHECK(e->blackout);
    CHECK(e->load_kw == 0.0);
    CHECK(e->bus_hz == 0.0);
    CHECK(e->torque_nm[0] == 0.0 && e->torque_nm[1] == 0.0);
    run_s(b, 10.0);
    const double fallback = b->engine[0].four.ecu.target_rpm;
    CHECK_NEAR(fallback, oc_bench_machine("power")->engines[0].ecu->fallback_rpm, 1e-9);
}

/* The trace of power: the engines' columns, then the bus's, then three per generator, then the PMS's. */
static void test_trace_columns(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    FILE *fp = tmpfile();
    CHECK(fp != NULL);
    if (fp == NULL) {
        return;
    }
    OtkTrace t;
    CHECK(oc_trace_open_machine(&t, fp, b->cfg));
    J1939Frame tx[64];
    (void)oc_bench_step(b, tx, 64U);
    oc_trace_row(&t, b, NULL);
    rewind(fp);
    char header[4096];
    char row[4096];
    CHECK(fgets(header, sizeof(header), fp) != NULL);
    CHECK(fgets(row, sizeof(row), fp) != NULL);
    (void)fclose(fp);
    CHECK(strstr(header, "engine4.oil_kpa,bus_hz,load_kw,blackout,overload,shed,gen1.kw,gen1.breaker,gen1.event,"
                         "gen2.kw") != NULL);
    CHECK(strstr(header, "gen4.kw,gen4.breaker,gen4.event,pms_alarm,pms_trim_rpm,pms_shed,set1.state,"
                         "set1.request_rpm,set2.state") != NULL);
    CHECK(strstr(header, "set4.state,set4.request_rpm\n") != NULL);
    /* Without the PMS (it runs in another process) its columns are empty, and so are the machine
     * controller's four (mc_state … mc_request_rpm): power's controller is the PMS. */
    CHECK(strstr(row, ",0.000,0.0,1,0,0,0.0,OPEN,NONE,0.0,OPEN,NONE,0.0,OPEN,NONE,0.0,OPEN,NONE,,,,,,,,,,,\n") != NULL);
    CHECK(strstr(row, ",,,,") != NULL);
}

/* With the PMS, its columns: alarm, trim, shed, then each set's state and request. */
static void test_trace_pms_columns(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    FILE *fp = tmpfile();
    CHECK(fp != NULL);
    if (fp == NULL) {
        return;
    }
    OtkTrace t;
    CHECK(oc_trace_open_machine(&t, fp, b->cfg));
    static PmsCtx pms;
    pms_init(&pms, &PMS_DEFAULT_PARAMS);
    pms.set[2].state = PMS_SET_READY;
    pms.set[2].request_rpm = 1803.25f;
    oc_trace_row_power(&t, b, &pms);
    rewind(fp);
    char header[4096];
    char row[4096];
    CHECK(fgets(header, sizeof(header), fp) != NULL);
    CHECK(fgets(row, sizeof(row), fp) != NULL);
    (void)fclose(fp);
    CHECK(strstr(row, ",OPEN,NONE,NONE,0.00,0,OFF,1800.00,OFF,1800.00,READY,1803.25,OFF,1800.00\n") != NULL);
}

/* The in-memory loop on power runs the PMS (v0.7 step 4): from a dead bus it
 * starts sets 1 and 2 through the switchboard's panels (the scenario only
 * powers the sets), closes them, and holds the bus at 60 Hz with the load
 * shared and restored. */
static OcLoop g_loop; /* large: keep it off the stack */

static void test_loop_runs_the_pms(void) { /* SR-29, SR-30 */
    OcLoop *l = &g_loop;
    const OcBenchConfig *c = oc_bench_machine("power");
    oc_loop_init(l, c, oc_loop_mc_params(c), NULL);
    CHECK(l->dut == OC_LOOP_DUT_PMS);
    CHECK(l->mc_period_ms == 10U);
    static const char *const KEYS[] = { "key_on", "engine2.key_on", "engine3.key_on", "engine4.key_on" };
    OcSignalId id;
    for (size_t i = 0U; i < 4U; i++) {
        CHECK(oc_signal_from_name(KEYS[i], &id));
        oc_signals_set(&l->bench.sig, id, 1.0);
    }
    CHECK(oc_signal_from_name("elec.essential_kw", &id));
    oc_signals_set(&l->bench.sig, id, 600.0);
    CHECK(oc_signal_from_name("elec.nonessential_kw", &id));
    oc_signals_set(&l->bench.sig, id, 300.0);
    for (int k = 0; k < 3000; k++) { /* 30 s */
        oc_loop_step(l);
    }
    const ElecState *e = oc_bench_elec(&l->bench);
    CHECK(l->queue_overflows == 0U);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSED && e->breaker[1] == ELEC_BREAKER_CLOSED);
    CHECK(e->breaker[2] == ELEC_BREAKER_OPEN && e->breaker[3] == ELEC_BREAKER_OPEN);
    CHECK(!e->shed);
    CHECK_NEAR(e->bus_hz, 60.0, 0.05);
    CHECK_NEAR(e->load_kw, 900.0, 5.0);
    CHECK_NEAR(e->gen_kw[0], e->gen_kw[1], 20.0);
    CHECK(l->pms.set[0].state == PMS_SET_ONLINE && l->pms.set[1].state == PMS_SET_ONLINE);
    CHECK(l->pms.set[2].state == PMS_SET_OFF && l->pms.set[3].state == PMS_SET_OFF);
    CHECK(l->pms.alarm == PMS_ALARM_NONE);
    CHECK(oc_bench_switchboard(&l->bench)->refused == 0U);
}

/* The load port's rule: no machine puts two loads on one engine (load.h). */
static void test_one_load_per_engine(void) {
    static const char *const MACHINES[] = { "single", "twin", "mixed", "twin_conflict_a_wins",
                                            "twin_conflict_b_wins", "vessel", "power" };
    for (size_t m = 0U; m < sizeof(MACHINES) / sizeof(MACHINES[0]); m++) {
        OcBench *b = &g_b;
        oc_bench_init(b, oc_bench_machine(MACHINES[m]));
        size_t loads_on[OC_BENCH_MAX_ENGINES] = { 0U };
        for (size_t k = 0U; k < b->n_loads; k++) {
            if (b->loads[k].kind == OC_LOAD_ELEC) {
                for (size_t i = 0U; i < b->n_engines; i++) {
                    loads_on[i]++;
                }
            } else {
                CHECK(b->loads[k].engine < OC_BENCH_MAX_ENGINES);
                loads_on[b->loads[k].engine]++;
            }
        }
        for (size_t i = 0U; i < OC_BENCH_MAX_ENGINES; i++) {
            CHECK(loads_on[i] <= 1U);
        }
    }
    CHECK(oc_bench_elec(&g_b) != NULL); /* power, last */
    CHECK(oc_bench_pump(&g_b) == NULL);
}

int main(void) {
    RUN_TEST(test_dead_bus_close);
    RUN_TEST(test_dead_bus_rules);
    RUN_TEST(test_sync_check);
    RUN_TEST(test_power_balance);
    RUN_TEST(test_load);
    RUN_TEST(test_reverse_power);
    RUN_TEST(test_overload_trip);
    RUN_TEST(test_overload_trips_most_loaded);
    RUN_TEST(test_close_permitted);
    RUN_TEST(test_pole_slip);
    RUN_TEST(test_torque_floor);
    RUN_TEST(test_coupling_stable_at_10ms);
    RUN_TEST(test_sharing_equal);
    RUN_TEST(test_sharing_by_droop);
    RUN_TEST(test_bench_swing_settles);
    RUN_TEST(test_bench_blackout);
    RUN_TEST(test_trace_columns);
    RUN_TEST(test_trace_pms_columns);
    RUN_TEST(test_loop_runs_the_pms);
    RUN_TEST(test_one_load_per_engine);
    return check_report();
}
