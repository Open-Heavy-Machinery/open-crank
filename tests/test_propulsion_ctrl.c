/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_propulsion_ctrl.c
 * @brief The reference propulsion controller (v0.6): its states, its order,
 *        the telegraph's counter and checksum, its DM1, and a closed loop
 *        through the real frames with the s50me engine control system, the
 *        plant and the propeller.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/j1939_diag.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/plants/s50me.h>
#include <opencrank/propulsion_ctrl.h>

static const PcParams *const PP = &PC_DEFAULT_PARAMS;

/* ---- frames the controller receives ---- */

static void feed_lever(PcCtx *c, float rpm, bool reset, uint32_t now) {
    const OcMeBridge b = { .lever_valid = true, .lever_rpm = rpm, .reset_pressed = reset };
    J1939Frame f;
    oc_encode_me_bridge(&b, OC_ADDR_BENCH, &f);
    pc_handle_frame(c, &f, now);
}

static void feed_status(PcCtx *c, OcMeState state, bool shutdown, uint32_t now) {
    const OcMeStatus s = { .speed_valid = true, .speed_rpm = 0.0f, .state = state, .shutdown = shutdown,
                           .shutdown_cause = shutdown ? OC_ME_SHUTDOWN_OVERSPEED : OC_ME_SHUTDOWN_NONE };
    J1939Frame f;
    oc_encode_me_status(&s, J1939_ADDR_ENGINE_1, &f);
    pc_handle_frame(c, &f, now);
}

typedef struct {
    bool telegraph;
    OcMeTelegraph t;
    bool checksum_ok;
    bool dm1;
    J1939Dm1 d;
} Out;

static Out step(PcCtx *c, uint32_t now) {
    J1939Frame f[2];
    Out o;
    memset(&o, 0, sizeof(o));
    const size_t n = pc_step(c, now, f, 2U);
    for (size_t i = 0; i < n; i++) {
        if (oc_decode_me_telegraph(&f[i], &o.t)) {
            o.telegraph = true;
            o.checksum_ok = oc_me_telegraph_checksum_ok(&f[i]);
            CHECK(j1939_id_source(f[i].id) == OC_ADDR_MACHINE_CTRL);
        } else if (j1939_id_pgn(f[i].id) == J1939_PGN_DM1) {
            o.dm1 = j1939_decode_dm1(f[i].data, 8U, &o.d);
        }
    }
    return o;
}

/* Steps every 10 ms for @p ms, feeding a fresh status and lever every 100 ms; the last telegraph. */
static OcMeTelegraph run(PcCtx *c, uint32_t *now, uint32_t ms, float lever, bool reset, OcMeState state,
                         bool shutdown, bool status_on, bool lever_on) {
    OcMeTelegraph last;
    memset(&last, 0, sizeof(last));
    for (uint32_t t = 0; t < ms; t += 10U) {
        if ((*now % 100U) == 0U) {
            if (status_on) {
                feed_status(c, state, shutdown, *now);
            }
            if (lever_on) {
                feed_lever(c, lever, reset, *now);
            }
        }
        const Out o = step(c, *now);
        if (o.telegraph) {
            last = o.t;
        }
        *now += 10U;
    }
    return last;
}

/* SR-21 */
static void test_telegraph_every_100_ms_with_counter_and_checksum(void) {
    PcCtx c;
    pc_init(&c, PP);
    int telegraphs = 0;
    uint8_t expected = 0U;
    for (uint32_t now = 0; now < 2000U; now += 10U) {
        if ((now % 100U) == 0U) {
            feed_status(&c, OC_ME_STATE_READY, false, now);
            feed_lever(&c, 0.0f, false, now);
        }
        const Out o = step(&c, now);
        if (o.telegraph) {
            CHECK((now % PC_TELEGRAPH_PERIOD_MS) == 0U);
            CHECK(o.checksum_ok);
            CHECK(o.t.counter == expected);
            expected = (uint8_t)((expected + 1U) & 0x0FU);
            telegraphs++;
        }
    }
    CHECK(telegraphs == 20);
}

/* SR-22 */
static void test_order_within_the_engine_range(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    CHECK(c.state == PC_STATE_CONTROL);
    OcMeTelegraph t = run(&c, &now, 300U, 300.0f, false, OC_ME_STATE_RUNNING, false, true, true);
    CHECK_NEAR(t.speed_order_rpm, PP->max_ahead_rpm, 0.01);
    t = run(&c, &now, 300U, -300.0f, false, OC_ME_STATE_RUNNING, false, true, true);
    CHECK_NEAR(t.speed_order_rpm, -PP->max_astern_rpm, 0.01);
    t = run(&c, &now, 300U, 0.3f, false, OC_ME_STATE_RUNNING, false, true, true);
    CHECK(t.speed_order_rpm == 0.0f); /* within the stop band: exactly stop */
    t = run(&c, &now, 300U, -65.5f, false, OC_ME_STATE_RUNNING, false, true, true);
    CHECK_NEAR(t.speed_order_rpm, -65.5, 0.01);
}

/* SR-23 */
static void test_no_start_with_the_lever_left_ahead(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    OcMeTelegraph t = run(&c, &now, 2000U, 80.0f, false, OC_ME_STATE_READY, false, true, true);
    CHECK(c.state == PC_STATE_STANDBY);
    CHECK(t.speed_order_rpm == 0.0f);
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    CHECK(c.state == PC_STATE_CONTROL);
    t = run(&c, &now, 300U, 80.0f, false, OC_ME_STATE_READY, false, true, true);
    CHECK_NEAR(t.speed_order_rpm, 80.0, 0.01);
}

/* SR-23, SR-25 */
static void test_engine_shutdown(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    (void)run(&c, &now, 300U, 90.0f, false, OC_ME_STATE_RUNNING, false, true, true);
    OcMeTelegraph t = run(&c, &now, 1200U, 90.0f, false, OC_ME_STATE_SHUTDOWN, true, true, true);
    CHECK(c.state == PC_STATE_FAULT);
    CHECK(c.fault == PC_FAULT_ENGINE_SHUTDOWN);
    CHECK(t.speed_order_rpm == 0.0f);
    CHECK(!t.reset);
    /* Reset pressed with the lever still ahead: nothing. */
    t = run(&c, &now, 500U, 90.0f, true, OC_ME_STATE_SHUTDOWN, true, true, true);
    CHECK(!t.reset);
    CHECK(c.state == PC_STATE_FAULT);
    /* Lever to stop and reset: the telegraph carries the reset; once the engine clears, control again. */
    t = run(&c, &now, 500U, 0.0f, true, OC_ME_STATE_SHUTDOWN, true, true, true);
    CHECK(t.reset);
    CHECK(t.speed_order_rpm == 0.0f);
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    CHECK(c.state == PC_STATE_CONTROL);
    CHECK(c.fault == PC_FAULT_NONE);
}

/* SR-24, SR-25 */
static void test_lost_engine_status_does_not_cut_propulsion(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    (void)run(&c, &now, 300U, 90.0f, false, OC_ME_STATE_RUNNING, false, true, true);
    OcMeTelegraph t = run(&c, &now, 1100U, 90.0f, false, OC_ME_STATE_RUNNING, false, false, true);
    CHECK(c.state == PC_STATE_FAULT);
    CHECK(c.fault == PC_FAULT_ENGINE_STATUS_LOST);
    CHECK_NEAR(t.speed_order_rpm, 90.0, 0.01); /* still the lever's */
    t = run(&c, &now, 300U, 70.0f, false, OC_ME_STATE_RUNNING, false, false, true);
    CHECK_NEAR(t.speed_order_rpm, 70.0, 0.01); /* and it still follows it */
    /* Status back and a reset press: control again, no stop needed. */
    (void)run(&c, &now, 300U, 70.0f, true, OC_ME_STATE_RUNNING, false, true, true);
    CHECK(c.state == PC_STATE_CONTROL);
}

/* SR-24 */
static void test_lost_lever_holds_its_last_position(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    (void)run(&c, &now, 300U, 0.0f, false, OC_ME_STATE_READY, false, true, true);
    (void)run(&c, &now, 300U, -60.0f, false, OC_ME_STATE_RUNNING, false, true, true);
    const OcMeTelegraph t = run(&c, &now, 1100U, 0.0f, false, OC_ME_STATE_RUNNING, false, true, false);
    CHECK(c.state == PC_STATE_FAULT);
    CHECK(c.fault == PC_FAULT_LEVER_LOST);
    CHECK_NEAR(t.speed_order_rpm, -60.0, 0.01);
}

/* SR-25 */
static void test_own_dm1(void) {
    PcCtx c;
    pc_init(&c, PP);
    uint32_t now = 0;
    int dm1s = 0;
    bool red_in_fault = false;
    for (; now < 3000U; now += 10U) {
        if ((now % 100U) == 0U) {
            feed_status(&c, now < 1000U ? OC_ME_STATE_READY : OC_ME_STATE_SHUTDOWN, now >= 1000U, now);
            feed_lever(&c, 0.0f, false, now);
        }
        const Out o = step(&c, now);
        if (o.dm1) {
            dm1s++;
            CHECK((now % PC_DM1_PERIOD_MS) == 0U);
            if (c.state == PC_STATE_FAULT) {
                red_in_fault = (o.d.red_stop == J1939_LAMP_ON) && (o.d.n_dtc == 1U) &&
                               (o.d.dtc[0].spn == PC_DM1_SPN_BASE + (uint32_t)PC_FAULT_ENGINE_SHUTDOWN) &&
                               (o.d.dtc[0].fmi == PC_DM1_FMI);
            } else {
                CHECK(o.d.red_stop == J1939_LAMP_OFF);
                CHECK(o.d.n_dtc == 0U);
            }
        }
    }
    CHECK(dm1s == 3);
    CHECK(red_in_fault);
}

/* ---- a closed loop through the real frames ---- */

typedef struct {
    PcCtx pc;
    EngineEcs ecs;
    TwoStrokeState plant;
    EngineEcsInputs in;
    float lever;
    bool reset;
    double emergence;
    uint32_t now;
    uint32_t ecs_counter_bad;
} Loop;

static void loop_init(Loop *l) {
    memset(l, 0, sizeof(*l));
    pc_init(&l->pc, PP);
    engine_ecs_init(&l->ecs);
    two_stroke_init(&l->plant, &PLANT2S_S50ME);
    l->in.power_on = true;
}

static void loop_step(Loop *l) {
    if ((l->now % 100U) == 0U) {
        feed_lever(&l->pc, l->lever, l->reset, l->now);
        const OcMeStatus s = {
            .speed_valid = true, .speed_rpm = (float)l->plant.rpm, .state = l->ecs.state,
            .shutdown = l->ecs.state == OC_ME_STATE_SHUTDOWN, .shutdown_cause = l->ecs.shutdown_cause,
        };
        J1939Frame f;
        oc_encode_me_status(&s, J1939_ADDR_ENGINE_1, &f);
        pc_handle_frame(&l->pc, &f, l->now);
    }
    J1939Frame out[2];
    const size_t n = pc_step(&l->pc, l->now, out, 2U);
    for (size_t i = 0; i < n; i++) {
        OcMeTelegraph t;
        if (oc_decode_me_telegraph(&out[i], &t)) {
            if (oc_me_telegraph_checksum_ok(&out[i]) && t.order_valid) {
                engine_ecs_order(&l->ecs, (double)t.speed_order_rpm, t.reset);
            } else {
                l->ecs_counter_bad++;
            }
        }
    }
    l->in.rpm = l->plant.rpm;
    l->in.oil_kpa = l->plant.oil_pressure_kpa;
    l->in.coolant_c = l->plant.coolant_temp_c;
    l->in.receiver_bar = l->plant.receiver_bar;
    TwoStrokeInputs cmd;
    memset(&cmd, 0, sizeof(cmd));
    engine_ecs_step(&l->ecs, &ENGINE_ECS_S50ME, &l->in, 10U, &cmd);
    cmd.load_torque_nm = propeller_torque_nm(&PROPELLER_FPP, l->plant.rpm,
                                             propeller_heavy_curve_factor(&PROPELLER_FPP), l->emergence);
    two_stroke_step(&l->plant, &PLANT2S_S50ME, &cmd, 0.010);
    l->now += 10U;
}

static void loop_run(Loop *l, double seconds) {
    const int steps = (int)(seconds * 100.0 + 0.5);
    for (int i = 0; i < steps; i++) {
        loop_step(l);
    }
}

/* The lever ahead, then astern, then the propeller out of the water: the controller follows
 * the engine through a reversal and a shutdown, and back after its reset. */
static void test_closed_loop_with_the_engine(void) {
    Loop l;
    loop_init(&l);
    loop_run(&l, 10.0);
    CHECK(l.pc.state == PC_STATE_CONTROL);
    l.lever = 80.0f;
    loop_run(&l, 90.0);
    CHECK_NEAR(l.plant.rpm, 80.0, 1.5);
    l.lever = -70.0f;
    loop_run(&l, 150.0);
    CHECK_NEAR(l.plant.rpm, -70.0, 1.5);
    l.lever = 127.0f;
    loop_run(&l, 200.0);
    CHECK_NEAR(l.plant.rpm, 127.0, 2.0);
    l.emergence = 1.0;
    loop_run(&l, 20.0);
    CHECK(l.ecs.state == OC_ME_STATE_SHUTDOWN);
    CHECK(l.pc.state == PC_STATE_FAULT);
    CHECK(l.pc.fault == PC_FAULT_ENGINE_SHUTDOWN);
    l.emergence = 0.0;
    loop_run(&l, 200.0); /* runs down; the lever is still at full ahead */
    CHECK(fabs(l.plant.rpm) < 0.5);
    CHECK(l.ecs.state == OC_ME_STATE_SHUTDOWN);
    l.lever = 0.0f;
    l.reset = true;
    loop_run(&l, 1.0);
    l.reset = false;
    loop_run(&l, 1.0);
    CHECK(l.ecs.state == OC_ME_STATE_READY);
    CHECK(l.pc.state == PC_STATE_CONTROL);
    l.lever = 60.0f;
    loop_run(&l, 90.0);
    CHECK_NEAR(l.plant.rpm, 60.0, 1.5);
    CHECK(l.ecs_counter_bad == 0U);
}

int main(void) {
    RUN_TEST(test_telegraph_every_100_ms_with_counter_and_checksum);
    RUN_TEST(test_order_within_the_engine_range);
    RUN_TEST(test_no_start_with_the_lever_left_ahead);
    RUN_TEST(test_engine_shutdown);
    RUN_TEST(test_lost_engine_status_does_not_cut_propulsion);
    RUN_TEST(test_lost_lever_holds_its_last_position);
    RUN_TEST(test_own_dm1);
    RUN_TEST(test_closed_loop_with_the_engine);
    return check_report();
}
