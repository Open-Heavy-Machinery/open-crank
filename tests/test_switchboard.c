/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_switchboard.c
 * @brief The main switchboard on the bus (v0.7 step 3): the machine power's
 *        switchboard takes OC_EP_BREAKER through the bench as a PMS would send
 *        it, refuses corrupted and repeated orders, and reports its state in
 *        OC_EP_STATUS and OC_EP_GEN on their periods, through its own link.
 *        Its set panels (step 4): a start order holds the set's start until
 *        the engine runs; a stop order cuts its key until the next start.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/runtime/bench.h>

#define TX_CAP 64U

static OcBench g_b; /* large: keep it off the stack */

static void set(OcBench *b, const char *name, double value) {
    OcSignalId id;
    CHECK(oc_signal_from_name(name, &id));
    oc_signals_set(&b->sig, id, value);
}

/* Steps @p seconds; returns the switchboard's frames of the last step in @p last (count). */
static size_t run_s(OcBench *b, double seconds, J1939Frame *last) {
    J1939Frame tx[TX_CAP];
    const int steps = (int)(seconds * 1000.0 / (double)b->cfg->step_ms + 0.5);
    size_t n_last = 0U;
    for (int k = 0; k < steps; k++) {
        const size_t n = oc_bench_step(b, tx, TX_CAP);
        n_last = 0U;
        for (size_t i = 0U; i < n; i++) {
            const uint32_t pgn = j1939_id_pgn(tx[i].id);
            if ((pgn == OC_PGN_EP_STATUS || pgn == OC_PGN_EP_GEN) && last != NULL) {
                last[n_last++] = tx[i];
            }
        }
    }
    return n_last;
}

/* Keys on and starts @p n sets, leaving every breaker open. */
static void start_sets(OcBench *b, size_t n) {
    oc_bench_init(b, oc_bench_machine("power"));
    static const char *const KEY[] = { "key_on", "engine2.key_on", "engine3.key_on", "engine4.key_on" };
    static const char *const START[] = { "start", "engine2.start", "engine3.start", "engine4.start" };
    for (size_t i = 0U; i < n; i++) {
        set(b, KEY[i], 1.0);
    }
    (void)run_s(b, 0.5, NULL);
    for (size_t i = 0U; i < n; i++) {
        set(b, START[i], 1.0);
    }
    (void)run_s(b, 3.5, NULL);
    for (size_t i = 0U; i < n; i++) {
        set(b, START[i], 0.0);
    }
    (void)run_s(b, 8.0, NULL);
}

static void order(OcBench *b, OcEpOrder g1, OcEpOrder g2, OcEpOrder shed, uint8_t counter) {
    const OcEpBreaker m = { .breaker = { g1, g2, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .shed = shed,
                            .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .counter = counter };
    J1939Frame f;
    oc_encode_ep_breaker(&m, OC_ADDR_MACHINE_CTRL, &f);
    oc_bench_rx(b, &f);
}

/* Only the machine power has a switchboard on the bus. */
static void test_only_power(void) {
    static const char *const OTHERS[] = { "single", "twin", "mixed", "twin_conflict_a_wins", "twin_conflict_b_wins",
                                          "vessel" };
    for (size_t m = 0U; m < sizeof(OTHERS) / sizeof(OTHERS[0]); m++) {
        oc_bench_init(&g_b, oc_bench_machine(OTHERS[m]));
        CHECK(oc_bench_switchboard(&g_b) == NULL);
    }
    oc_bench_init(&g_b, oc_bench_machine("power"));
    CHECK(oc_bench_switchboard(&g_b) != NULL);
}

/* The PMS closes set 1 onto the dead bus, then set 2 onto the live one; then opens set 1. */
static void test_orders_close_and_open(void) {
    OcBench *b = &g_b;
    start_sets(b, 2U);
    const ElecState *e = oc_bench_elec(b);
    const OcSwitchboard *sb = oc_bench_switchboard(b);
    CHECK(e->blackout);
    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 0U);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSING);
    CHECK(e->breaker[1] == ELEC_BREAKER_OPEN);
    (void)run_s(b, 0.2, NULL);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSED);
    CHECK(!e->blackout);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 1U);
    (void)run_s(b, 0.2, NULL);
    CHECK(e->breaker[1] == ELEC_BREAKER_CLOSED);
    order(b, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 2U);
    CHECK(e->breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(e->breaker[1] == ELEC_BREAKER_CLOSED);
    CHECK(sb->orders == 3U);
    CHECK(sb->refused == 0U);
}

/* A wrong checksum and a repeated counter are refused and counted; nothing moves. */
static void test_corrupt_and_repeated_refused(void) {
    OcBench *b = &g_b;
    start_sets(b, 1U);
    const ElecState *e = oc_bench_elec(b);
    const OcSwitchboard *sb = oc_bench_switchboard(b);
    const OcEpBreaker m = { .breaker = { OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .shed = OC_EP_ORDER_NONE,
                            .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .counter = 5U };
    J1939Frame f;
    oc_encode_ep_breaker(&m, OC_ADDR_MACHINE_CTRL, &f);
    J1939Frame bad = f;
    bad.data[7] = (uint8_t)(bad.data[7] ^ 0x10U);
    oc_bench_rx(b, &bad);
    CHECK(e->breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(sb->refused == 1U);
    CHECK(sb->orders == 0U);
    oc_bench_rx(b, &f);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSING);
    CHECK(sb->orders == 1U);
    /* An open order with the same counter: refused, the breaker keeps closing. */
    order(b, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 5U);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSING);
    CHECK(sb->refused == 2U);
    /* A counter that jumps (frames lost on the way) is taken. */
    order(b, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 9U);
    CHECK(e->breaker[0] == ELEC_BREAKER_OPEN);
    CHECK(sb->orders == 2U);
}

/* A refused close is latched; an order that changes nothing leaves it, and a
 * new close is tried again. */
static void test_refused_close_latched(void) {
    OcBench *b = &g_b;
    start_sets(b, 1U); /* set 2 stands still */
    const ElecState *e = oc_bench_elec(b);
    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 0U);
    (void)run_s(b, 0.2, NULL);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 1U);
    CHECK(e->breaker[1] == ELEC_BREAKER_OPEN);
    CHECK(e->event[1] == ELEC_EVENT_REFUSED);
    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, 2U); /* close a closed one, open an open one */
    CHECK(e->event[1] == ELEC_EVENT_REFUSED);
    CHECK(e->breaker[0] == ELEC_BREAKER_CLOSED);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 3U);
    CHECK(e->event[1] == ELEC_EVENT_REFUSED); /* tried again, refused again */
    CHECK(oc_bench_switchboard(b)->orders == 4U);
}

/* Shed and restore by order; the load follows. */
static void test_shed_order(void) {
    OcBench *b = &g_b;
    start_sets(b, 1U);
    const ElecState *e = oc_bench_elec(b);
    set(b, "elec.essential_kw", 300.0);
    set(b, "elec.nonessential_kw", 200.0);
    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 0U);
    (void)run_s(b, 5.0, NULL);
    CHECK(e->load_kw > 450.0);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, 1U);
    CHECK(e->shed);
    (void)run_s(b, 0.1, NULL);
    CHECK(e->load_kw < 320.0);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_OFF, 2U);
    CHECK(!e->shed);
}

/* Orders for a generator the machine does not have are ignored. */
static void test_missing_generator_ignored(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    OcSwitchboard sb;
    oc_switchboard_init(&sb, b->cfg->switchboard);
    OcLoad *elec = NULL;
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (b->loads[k].kind == OC_LOAD_ELEC) {
            elec = &b->loads[k];
        }
    }
    CHECK(elec != NULL);
    if (elec == NULL) {
        return;
    }
    elec->u.elec.state.speed_pu[2] = 1.0;
    const OcEpBreaker m = { .breaker = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE },
                            .shed = OC_EP_ORDER_NONE,
                            .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .counter = 0U };
    J1939Frame f;
    oc_encode_ep_breaker(&m, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(oc_switchboard_rx(&sb, elec, 2U, &f));
    CHECK(elec->u.elec.state.breaker[2] == ELEC_BREAKER_OPEN);
    CHECK(sb.orders == 1U);
    /* Not an order: not the switchboard's. */
    J1939Frame other = f;
    other.id = j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_EP_STATUS, J1939_ADDR_GLOBAL, 0x50U);
    CHECK(!oc_switchboard_rx(&sb, elec, 2U, &other));
}

/* OC_EP_STATUS every 100 ms at t = 0 mod 100, generator N's OC_EP_GEN N steps
 * after it; never more than one switchboard frame a step. */
static void test_periods(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    const OcSwitchboardBus *cfg = b->cfg->switchboard;
    CHECK(cfg->status_period_ms == 100U && cfg->gen_period_ms == 100U);
    J1939Frame tx[TX_CAP];
    uint32_t status = 0U;
    uint32_t gen[OC_EP_MAX_GENERATORS] = { 0U };
    for (int k = 0; k < 200; k++) { /* 2 s */
        const size_t n = oc_bench_step(b, tx, TX_CAP);
        const uint32_t t = b->t_ms;
        size_t ours = 0U;
        for (size_t i = 0U; i < n; i++) {
            const uint32_t pgn = j1939_id_pgn(tx[i].id);
            if (pgn == OC_PGN_EP_STATUS) {
                CHECK(t % 100U == 0U);
                CHECK(j1939_id_source(tx[i].id) == cfg->address);
                status++;
                ours++;
            } else if (pgn == OC_PGN_EP_GEN) {
                OcEpGen g;
                CHECK(oc_decode_ep_gen(&tx[i], &g));
                CHECK(g.generator >= 1U && g.generator <= OC_EP_MAX_GENERATORS);
                if (g.generator >= 1U && g.generator <= OC_EP_MAX_GENERATORS) {
                    CHECK(t % 100U == 10U * g.generator);
                    gen[g.generator - 1U]++;
                }
                ours++;
            }
        }
        CHECK(ours <= 1U);
    }
    CHECK(status == 20U);
    for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        CHECK(gen[i] == 20U);
    }
}

/* What the frames carry is the plant's state: the bus, each breaker, the load,
 * each set's power, slip and angle, and its close permission. */
static void test_frames_carry_the_state(void) {
    OcBench *b = &g_b;
    start_sets(b, 2U);
    J1939Frame got[8];
    /* A blackout: 0 Hz, every breaker open, generators 3 and 4 standing still. */
    size_t n = run_s(b, 0.1, got); /* ends on a status step */
    CHECK(n == 1U);
    OcEpStatus st;
    CHECK(oc_decode_ep_status(&got[0], &st));
    CHECK(st.blackout);
    CHECK(st.bus_hz_valid && st.bus_hz == 0.0f);
    for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        CHECK(st.breaker[i] == OC_EP_BREAKER_OPEN);
        CHECK(st.event[i] == OC_EP_EVENT_NONE);
    }
    n = run_s(b, 0.01, got); /* generator 1 */
    CHECK(n == 1U);
    OcEpGen g;
    CHECK(oc_decode_ep_gen(&got[0], &g));
    CHECK(g.generator == 1U);
    CHECK(!g.slip_valid && !g.angle_valid); /* a dead bus */
    CHECK(g.close_permitted);              /* near rated speed */

    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 0U);
    (void)run_s(b, 5.0, NULL);
    order(b, OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 1U); /* in step at no load */
    (void)run_s(b, 1.0, NULL);
    set(b, "elec.essential_kw", 600.0);
    (void)run_s(b, 8.88, NULL);
    n = run_s(b, 0.01, got); /* status, at a whole 100 ms */
    CHECK(n == 1U);
    const ElecState *e = oc_bench_elec(b);
    CHECK(oc_decode_ep_status(&got[0], &st));
    CHECK(!st.blackout);
    CHECK_NEAR(st.bus_hz, e->bus_hz, 0.006);
    CHECK(st.breaker[0] == OC_EP_BREAKER_CLOSED && st.breaker[1] == OC_EP_BREAKER_CLOSED);
    CHECK(st.breaker[2] == OC_EP_BREAKER_OPEN);
    CHECK_NEAR(st.load_kw, e->load_kw, 0.26);
    (void)run_s(b, 0.01, NULL); /* generator 1 */
    n = run_s(b, 0.01, got);    /* generator 2 */
    CHECK(n == 1U);
    CHECK(oc_decode_ep_gen(&got[0], &g));
    CHECK(g.generator == 2U);
    CHECK_NEAR(g.kw, e->gen_kw[1], 0.26);
    double slip = 0.0;
    double angle = 0.0;
    CHECK(elec_sync_state(e, b->cfg->elec, 1U, &slip, &angle));
    CHECK(g.slip_valid && g.angle_valid);
    CHECK_NEAR(g.slip_hz, slip, 0.0006);
    CHECK_NEAR(g.angle_deg, angle, 0.006);
    CHECK(!g.close_permitted); /* already closed */
    n = run_s(b, 0.01, got);   /* generator 3, standing still on a live bus */
    CHECK(oc_decode_ep_gen(&got[0], &g));
    CHECK(g.generator == 3U);
    CHECK(g.slip_valid);
    CHECK(g.slip_hz < -30.0); /* saturated near -32 Hz */
    CHECK(!g.close_permitted);
}

/* fault.switchboard_tx_lost silences it at the source; fault.link.switchboard.drop
 * in its link. Neither touches the engines' frames. */
static void test_tx_faults(void) {
    static const char *const FAULTS[] = { "fault.switchboard_tx_lost", "fault.link.switchboard.drop" };
    for (size_t k = 0U; k < 2U; k++) {
        OcBench *b = &g_b;
        oc_bench_init(b, oc_bench_machine("power"));
        set(b, "key_on", 1.0);
        set(b, FAULTS[k], 1.0);
        J1939Frame tx[TX_CAP];
        uint32_t ours = 0U;
        uint32_t engine = 0U;
        for (int s = 0; s < 100; s++) {
            const size_t n = oc_bench_step(b, tx, TX_CAP);
            for (size_t i = 0U; i < n; i++) {
                const uint32_t pgn = j1939_id_pgn(tx[i].id);
                if (pgn == OC_PGN_EP_STATUS || pgn == OC_PGN_EP_GEN) {
                    ours++;
                } else {
                    engine++;
                }
            }
        }
        CHECK(ours == 0U);
        CHECK(engine > 0U);
        set(b, FAULTS[k], 0.0);
        (void)run_s(b, 0.2, NULL);
        J1939Frame got[8];
        CHECK(run_s(b, 0.1, got) == 1U); /* back */
    }
}

/* The overload trip on the bench. One set whose load creeps up past what it
 * can carry (an aux4s gives at most about 104 % of its generator's rating, at
 * a frequency pulled down) settles above the setting; its breaker opens when
 * the load has been above it for the delay, exactly, and the status reports
 * the event and the blackout. (A step to that load stalls the set first: the
 * delivered load falls with the frequency and never reaches the setting.) */
static void test_overload_reported(void) {
    OcBench *b = &g_b;
    start_sets(b, 1U);
    const ElecParams *p = b->cfg->elec;
    const double rated = elec_rated_kw(p);
    const double setting = p->overload_pct / 100.0 * rated;
    order(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, 0U);
    (void)run_s(b, 0.2, NULL);
    const ElecState *e = oc_bench_elec(b);
    J1939Frame tx[TX_CAP];
    uint32_t above_ms = 0U;
    uint32_t above_before_trip = 0U;
    bool tripped = false;
    for (int k = 0; k < 6000 && !tripped; k++) { /* up to 60 s: 900 kW, then +20 kW a second up to 1.08 rated */
        double demand = 900.0 + 20.0 * (double)(k / 100);
        if (demand > 1.08 * rated) {
            demand = 1.08 * rated;
        }
        set(b, "elec.essential_kw", demand);
        (void)oc_bench_step(b, tx, TX_CAP);
        if (e->breaker[0] == ELEC_BREAKER_OPEN) {
            tripped = true;
            above_before_trip = above_ms;
        } else {
            above_ms = (e->load_kw > setting) ? (above_ms + b->cfg->step_ms) : 0U;
        }
    }
    CHECK(tripped);
    CHECK(e->event[0] == ELEC_EVENT_OVERLOAD);
    CHECK(above_before_trip + b->cfg->step_ms == p->overload_ms);
    (void)run_s(b, 0.1 - (double)(b->t_ms % 100U) / 1000.0, NULL);
    J1939Frame got[8];
    const size_t n = run_s(b, 0.1, got);
    CHECK(n == 1U);
    OcEpStatus st;
    CHECK(oc_decode_ep_status(&got[0], &st));
    CHECK(st.blackout);
    CHECK(st.event[0] == OC_EP_EVENT_OVERLOAD);
}

static void set_orders(OcBench *b, OcEpOrder s1, OcEpOrder s2, uint8_t counter) {
    const OcEpBreaker m = { .breaker = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .shed = OC_EP_ORDER_NONE,
                            .set = { s1, s2, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                            .counter = counter };
    J1939Frame f;
    oc_encode_ep_breaker(&m, OC_ADDR_MACHINE_CTRL, &f);
    oc_bench_rx(b, &f);
}

/* The set panels: start held until the engine runs, then released; stop cuts the key, start restores it.
 * The scenario's own key_on still rules: a set with its key off does not start. */
static void test_set_panels(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    set(b, "key_on", 1.0);
    (void)run_s(b, 0.5, NULL);
    CHECK(b->engine[0].four.ecu.state == ECU_STATE_STOPPED);
    set_orders(b, OC_EP_ORDER_ON, OC_EP_ORDER_ON, 0U); /* set 2's key is off */
    CHECK(b->switchboard.panel[0].start_held);
    (void)run_s(b, 0.1, NULL);
    CHECK(b->engine[0].four.ecu.state == ECU_STATE_CRANKING);
    (void)run_s(b, 6.0, NULL);
    CHECK(b->engine[0].four.ecu.state == ECU_STATE_RUNNING);
    CHECK(!b->switchboard.panel[0].start_held); /* released once running */
    CHECK(!b->sig.start);                       /* the scenario's signal untouched */
    CHECK(b->engine[1].four.ecu.state == ECU_STATE_OFF);
    CHECK(b->engine[1].four.plant.rpm < 1.0);
    set_orders(b, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, 1U);
    CHECK(b->switchboard.panel[0].stopped);
    (void)run_s(b, 0.1, NULL);
    CHECK(b->engine[0].four.ecu.state == ECU_STATE_OFF);
    CHECK(b->sig.key_on); /* the panel, not the scenario, cut it */
    (void)run_s(b, 40.0, NULL); /* it runs down */
    CHECK(b->engine[0].four.plant.rpm < 1.0);
    set_orders(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 2U);
    (void)run_s(b, 8.0, NULL);
    CHECK(b->engine[0].four.ecu.state == ECU_STATE_RUNNING);
    CHECK(b->switchboard.refused == 0U);
}

/* A start that never brings the engine up is released after the ECU's longest crank. */
static void test_start_hold_limit(void) {
    OcBench *b = &g_b;
    oc_bench_init(b, oc_bench_machine("power"));
    set(b, "key_on", 1.0);
    set(b, "fault.overrun_torque_nm", -20000.0); /* a seized engine: it never reaches running speed */
    (void)run_s(b, 0.5, NULL);
    set_orders(b, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, 0U);
    const uint32_t limit_ms = (uint32_t)(b->engine[0].four.ecu_params.max_crank_s * 1000.0);
    (void)run_s(b, (double)limit_ms / 1000.0 - 0.5, NULL);
    CHECK(b->switchboard.panel[0].start_held);
    (void)run_s(b, 1.0, NULL);
    CHECK(!b->switchboard.panel[0].start_held);
}

int main(void) {
    RUN_TEST(test_only_power);
    RUN_TEST(test_orders_close_and_open);
    RUN_TEST(test_corrupt_and_repeated_refused);
    RUN_TEST(test_refused_close_latched);
    RUN_TEST(test_shed_order);
    RUN_TEST(test_missing_generator_ignored);
    RUN_TEST(test_periods);
    RUN_TEST(test_frames_carry_the_state);
    RUN_TEST(test_tx_faults);
    RUN_TEST(test_overload_reported);
    RUN_TEST(test_set_panels);
    RUN_TEST(test_start_hold_limit);
    return check_report();
}
