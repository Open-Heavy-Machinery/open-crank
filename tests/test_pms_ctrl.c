/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_pms_ctrl.c
 * @brief The reference power management system (v0.7 step 4), fed with
 *        hand-made frames: its TSC1 pattern, its orders and their counter and
 *        checksum, the dead-bus close, the synchronism rule, a silent
 *        switchboard, a set out of its control, its DM1. The closed loop with
 *        the machine power is in test_elec.c and in scenarios/power/.
 */

#include <string.h>

#include "check.h"
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/pms_ctrl.h>

static const PmsParams *const PP = &PMS_DEFAULT_PARAMS;

/* ---- frames the PMS receives ---- */

static void feed_status(PmsCtx *c, bool blackout, const OcEpBreakerState br[4], float hz, float load_kw, uint32_t now) {
    OcEpStatus s;
    memset(&s, 0, sizeof(s));
    s.bus_hz_valid = true;
    s.bus_hz = blackout ? 0.0f : hz;
    for (size_t i = 0U; i < 4U; i++) {
        s.breaker[i] = br[i];
        s.event[i] = OC_EP_EVENT_NONE;
    }
    s.blackout = blackout;
    s.load_valid = true;
    s.load_kw = load_kw;
    J1939Frame f;
    oc_encode_ep_status(&s, PP->switchboard_address, &f);
    pms_handle_frame(c, &f, now);
}

static void feed_gen(PmsCtx *c, uint8_t gen, bool permitted, bool live, float slip, float angle, float kw,
                     uint32_t now) {
    const OcEpGen g = { .generator = gen, .kw_valid = true, .kw = kw, .slip_valid = live, .slip_hz = slip,
                        .angle_valid = live, .angle_deg = angle, .close_permitted = permitted };
    J1939Frame f;
    oc_encode_ep_gen(&g, PP->switchboard_address, &f);
    pms_handle_frame(c, &f, now);
}

static void feed_eec1(PmsCtx *c, size_t set, float rpm, uint8_t controlling, uint32_t now) {
    const J1939Eec1 e = { .torque_mode = J1939_TORQUE_MODE_NA, .engine_speed_valid = true,
                          .engine_speed_rpm = rpm, .controlling_address = controlling };
    J1939Frame f;
    j1939_encode_eec1(&e, PP->set_address[set], &f);
    pms_handle_frame(c, &f, now);
}

/* ---- what one step sends ---- */

typedef struct {
    size_t n_tsc1;
    uint8_t tsc1_dest[4];
    float tsc1_rpm[4];
    bool tsc1_ok;
    bool breaker;
    OcEpBreaker b;
    bool breaker_checksum_ok;
    bool dm1;
    J1939Dm1 d;
} Out;

static Out step(PmsCtx *c, uint32_t now) {
    J1939Frame f[PMS_MAX_FRAMES];
    Out o;
    memset(&o, 0, sizeof(o));
    o.tsc1_ok = true;
    const size_t n = pms_step(c, now, f, PMS_MAX_FRAMES);
    for (size_t i = 0; i < n; i++) {
        CHECK(j1939_id_source(f[i].id) == OC_ADDR_MACHINE_CTRL);
        J1939Tsc1 t;
        if (j1939_decode_tsc1(&f[i], &t)) {
            o.tsc1_ok = o.tsc1_ok && t.checksum_valid && t.override_mode == J1939_OVERRIDE_SPEED &&
                        t.requested_speed_valid;
            if (o.n_tsc1 < 4U) {
                o.tsc1_dest[o.n_tsc1] = j1939_id_dest(f[i].id);
                o.tsc1_rpm[o.n_tsc1] = t.requested_speed_rpm;
            }
            o.n_tsc1++;
        } else if (oc_decode_ep_breaker(&f[i], &o.b)) {
            o.breaker = true;
            o.breaker_checksum_ok = oc_ep_breaker_checksum_ok(&f[i]);
        } else if (j1939_id_pgn(f[i].id) == J1939_PGN_DM1) {
            o.dm1 = j1939_decode_dm1(f[i].data, 8U, &o.d);
        } else {
            CHECK(false); /* nothing else */
        }
    }
    return o;
}

static const OcEpBreakerState ALL_OPEN[4] = { OC_EP_BREAKER_OPEN, OC_EP_BREAKER_OPEN, OC_EP_BREAKER_OPEN,
                                              OC_EP_BREAKER_OPEN };

/* Two sets' TSC1 per 10 ms step, sets 1 and 2 then 3 and 4: each set every 20 ms, at rated speed while off. */
static void test_tsc1_two_sets_per_step(void) { /* SR-28 */
    PmsCtx c;
    pms_init(&c, PP);
    for (uint32_t k = 0U; k < 4U; k++) {
        const Out o = step(&c, k * 10U);
        CHECK(o.n_tsc1 == 2U);
        CHECK(o.tsc1_ok);
        const uint8_t first = (k % 2U == 0U) ? 0U : 2U;
        CHECK(o.tsc1_dest[0] == PP->set_address[first]);
        CHECK(o.tsc1_dest[1] == PP->set_address[first + 1U]);
        CHECK_NEAR(o.tsc1_rpm[0], PP->rated_rpm, 1e-3);
        CHECK(!o.breaker); /* no switchboard yet: no order */
        CHECK(o.dm1 == (k == 0U));
    }
}

/* A dead bus: shed, start blackout_sets sets in one order with a valid checksum; then the lowest set ready
 * closes onto the dead bus, alone. */
static void test_blackout_start_and_dead_bus_close(void) { /* SR-26, SR-27, SR-29 */
    PmsCtx c;
    pms_init(&c, PP);
    feed_status(&c, true, ALL_OPEN, 0.0f, 0.0f, 0U);
    const Out o = step(&c, 0U);
    CHECK(o.breaker);
    CHECK(o.breaker_checksum_ok);
    CHECK(o.b.shed == OC_EP_ORDER_ON);
    CHECK(o.b.set[0] == OC_EP_ORDER_ON && o.b.set[1] == OC_EP_ORDER_ON);
    CHECK(o.b.set[2] == OC_EP_ORDER_NONE && o.b.set[3] == OC_EP_ORDER_NONE);
    for (size_t i = 0U; i < 4U; i++) {
        CHECK(o.b.breaker[i] == OC_EP_ORDER_NONE);
    }
    CHECK(c.set[0].state == PMS_SET_STARTING && c.set[1].state == PMS_SET_STARTING);
    const uint8_t first_counter = o.b.counter;

    /* Both sets come up to speed; both report the close permitted. */
    uint32_t t = 10U;
    for (; t <= 200U; t += 10U) {
        feed_status(&c, true, ALL_OPEN, 0.0f, 0.0f, t);
        for (size_t i = 0U; i < 2U; i++) {
            feed_eec1(&c, i, 1795.0f, OC_ADDR_MACHINE_CTRL, t);
            feed_gen(&c, (uint8_t)(i + 1U), true, false, 0.0f, 0.0f, 0.0f, t);
        }
        const Out s = step(&c, t);
        if (s.breaker) {
            CHECK(s.breaker_checksum_ok);
            CHECK(s.b.counter == (uint8_t)((first_counter + 1U) & 0x0FU));
            CHECK(s.b.breaker[0] == OC_EP_ORDER_ON);
            CHECK(s.b.breaker[1] == OC_EP_ORDER_NONE); /* one set onto the dead bus */
            break;
        }
    }
    CHECK(t <= 200U);
    CHECK(c.set[0].state == PMS_SET_CLOSING);
    CHECK(c.set[1].state == PMS_SET_READY);
}

/* On a dead bus a set not yet near rated frequency does not hold back another that is: the first one
 * the switchboard permits closes. */
static void test_dead_bus_first_permitted(void) { /* SR-27, SR-29 */
    PmsCtx c;
    pms_init(&c, PP);
    c.set[0].state = PMS_SET_READY;
    c.set[1].state = PMS_SET_READY;
    bool closed = false;
    for (uint32_t t = 0U; t <= 100U && !closed; t += 10U) {
        feed_status(&c, true, ALL_OPEN, 0.0f, 0.0f, t);
        feed_eec1(&c, 0U, 1700.0f, OC_ADDR_MACHINE_CTRL, t);
        feed_eec1(&c, 1U, 1800.0f, OC_ADDR_MACHINE_CTRL, t);
        feed_gen(&c, 1U, false, false, 0.0f, 0.0f, 0.0f, t);
        feed_gen(&c, 2U, true, false, 0.0f, 0.0f, 0.0f, t);
        const Out o = step(&c, t);
        if (o.breaker && o.b.breaker[1] == OC_EP_ORDER_ON) {
            CHECK(o.b.breaker[0] == OC_EP_ORDER_NONE);
            closed = true;
        }
    }
    CHECK(closed);
    CHECK(c.set[1].state == PMS_SET_CLOSING);
}

/* A set on a live bus closes only with the close permitted, the slip within sync_slip_hz and the angle in
 * the window; never on the switchboard's "not permitted". */
static void test_synchronism_rule(void) { /* SR-27 */
    PmsCtx c;
    pms_init(&c, PP);
    const OcEpBreakerState one[4] = { OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_OPEN, OC_EP_BREAKER_OPEN,
                                      OC_EP_BREAKER_OPEN };
    /* Set 2 READY by hand: running, breaker open, bus live. */
    c.set[1].state = PMS_SET_READY;
    c.set[0].state = PMS_SET_ONLINE;
    uint32_t t = 0U;
    struct {
        bool permitted;
        float slip;
        float angle;
        bool close;
    } cases[] = {
        { false, 0.01f, 0.0f, false },  /* the switchboard says no */
        { true, 0.08f, 0.0f, false },   /* slip above sync_slip_hz */
        { true, 0.01f, 9.0f, false },   /* angle outside the window, ahead */
        { true, 0.01f, -9.0f, false },  /* and behind: the switchboard's 10 deg would permit both */
        { true, -0.01f, -3.0f, true },  /* in synchronism */
    };
    for (size_t k = 0U; k < sizeof(cases) / sizeof(cases[0]); k++) {
        bool closed = false;
        for (uint32_t j = 0U; j < 10U; j++, t += 10U) {
            feed_status(&c, false, one, 60.0f, 500.0f, t);
            feed_eec1(&c, 0U, 1800.0f, OC_ADDR_MACHINE_CTRL, t);
            feed_eec1(&c, 1U, 1800.0f, OC_ADDR_MACHINE_CTRL, t);
            feed_gen(&c, 1U, false, true, 0.0f, 0.0f, 500.0f, t);
            feed_gen(&c, 2U, cases[k].permitted, true, cases[k].slip, cases[k].angle, 0.0f, t);
            const Out o = step(&c, t);
            if (o.breaker && o.b.breaker[1] == OC_EP_ORDER_ON) {
                closed = true;
            }
        }
        CHECK(closed == cases[k].close);
    }
    CHECK(c.set[1].state == PMS_SET_CLOSING);
}

/* A silent switchboard: the requests held, no order, the amber lamp with SPN base + 1; back to normal
 * when it talks again. */
static void test_switchboard_lost(void) { /* SR-33, SR-34 */
    PmsCtx c;
    pms_init(&c, PP);
    feed_status(&c, true, ALL_OPEN, 0.0f, 0.0f, 0U);
    (void)step(&c, 0U); /* start orders for sets 1 and 2 */
    Out last;
    memset(&last, 0, sizeof(last));
    bool any_order = false;
    bool amber = false;
    for (uint32_t t = 10U; t <= 2500U; t += 10U) {
        if (t == 600U) {
            c.order_set[2] = OC_EP_ORDER_ON; /* an order left over: it must not go out while lost */
            c.set[0].request_rpm = 1850.0f;  /* the request in force when the switchboard went silent */
        }
        const Out o = step(&c, t);
        if (t > PP->status_timeout_ms + 10U) {
            any_order = any_order || o.breaker;
        }
        if (t >= 600U && o.n_tsc1 == 2U && o.tsc1_dest[0] == PP->set_address[0]) {
            CHECK_NEAR(o.tsc1_rpm[0], 1850.0f, 1e-3); /* held */
        }
        if (o.dm1) {
            last = o;
            amber = amber || (o.d.amber_warning == J1939_LAMP_ON);
        }
    }
    CHECK(!any_order);
    CHECK(amber);
    CHECK(c.alarm == PMS_ALARM_SWITCHBOARD_LOST);
    CHECK(last.d.n_dtc == 1U && last.d.dtc[0].spn == PMS_DM1_SPN_BASE + 1U && last.d.dtc[0].fmi == PMS_DM1_FMI);
    CHECK(last.d.red_stop == J1939_LAMP_OFF);
    feed_status(&c, true, ALL_OPEN, 0.0f, 0.0f, 2510U);
    (void)step(&c, 2510U);
    CHECK(c.alarm == PMS_ALARM_NONE);
}

/* A running set whose EEC1 names another controlling address for control_timeout_ms is out of control. */
static void test_set_not_controlled(void) { /* SR-33, SR-35 */
    PmsCtx c;
    pms_init(&c, PP);
    const OcEpBreakerState two[4] = { OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_OPEN,
                                      OC_EP_BREAKER_OPEN };
    c.set[0].state = PMS_SET_ONLINE;
    c.set[1].state = PMS_SET_ONLINE;
    bool started = false;
    for (uint32_t t = 0U; t <= 1500U; t += 10U) {
        feed_status(&c, false, two, 60.0f, 900.0f, t);
        feed_eec1(&c, 0U, 1800.0f, PP->set_address[0], t); /* set 1 governs itself */
        feed_eec1(&c, 1U, 1800.0f, OC_ADDR_MACHINE_CTRL, t);
        feed_gen(&c, 1U, false, true, 0.0f, 0.0f, 450.0f, t);
        feed_gen(&c, 2U, false, true, 0.0f, 0.0f, 450.0f, t);
        const Out o = step(&c, t);
        if (t < PP->control_timeout_ms) {
            CHECK(!c.set[0].control_lost);
        }
        if (o.breaker && o.b.set[2] == OC_EP_ORDER_ON) {
            started = true; /* its replacement */
        }
    }
    CHECK(c.set[0].control_lost);
    CHECK(c.alarm == PMS_ALARM_SET_NOT_CONTROLLED);
    CHECK(started);
    CHECK(c.set[0].state == PMS_SET_ONLINE); /* it stays until the replacement is on the bus */
}

int main(void) {
    RUN_TEST(test_tsc1_two_sets_per_step);
    RUN_TEST(test_blackout_start_and_dead_bus_close);
    RUN_TEST(test_dead_bus_first_permitted);
    RUN_TEST(test_synchronism_rule);
    RUN_TEST(test_switchboard_lost);
    RUN_TEST(test_set_not_controlled);
    return check_report();
}
