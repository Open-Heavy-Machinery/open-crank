/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_engine_ecs.c
 * @brief The two-stroke engine control system (v0.6), in a closed loop with
 *        the s50me plant and the fixed-pitch propeller on its heavy curve:
 *        starts ahead and astern, the governor, reversing, the barred range,
 *        the blowers, the shutdowns, the slowdown, lost orders and local
 *        control, a start with no air.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/loads/propeller.h>
#include <opencrank/plants/s50me.h>

static const TwoStrokeParams *const P = &PLANT2S_S50ME;
static const EngineEcsParams *const C = &ENGINE_ECS_S50ME;
static const PropellerParams *const PROP = &PROPELLER_FPP;
static const uint32_t STEP_MS = 10U;

typedef struct {
    TwoStrokeState plant;
    EngineEcs ecs;
    TwoStrokeInputs cmd;
    EngineEcsInputs in;
    double heavy;
    double emergence;
    double order_rpm;
    bool remote_active;     /* the remote control sends its order every 100 ms */
    bool reset;
    bool lube_pumps_failed; /* fault: the pumps stop whatever the control system asks */
    double coolant_override_c; /* < -100: none */
    uint32_t t_ms;
    /* what every step must satisfy */
    int fuel_against_rotation;
    int fuel_while_stopping;
} Sim;

static void sim_init(Sim *s) {
    memset(s, 0, sizeof(*s));
    two_stroke_init(&s->plant, P);
    engine_ecs_init(&s->ecs);
    s->heavy = propeller_heavy_curve_factor(PROP);
    s->remote_active = true;
    s->coolant_override_c = -1000.0;
    s->in.power_on = true;
}

static void sim_step(Sim *s) {
    if (s->remote_active && (s->t_ms % 100U) == 0U) {
        engine_ecs_order(&s->ecs, s->order_rpm, s->reset);
    }
    s->in.rpm = s->plant.rpm;
    s->in.oil_kpa = s->plant.oil_pressure_kpa;
    s->in.coolant_c = (s->coolant_override_c > -100.0) ? s->coolant_override_c : s->plant.coolant_temp_c;
    s->in.receiver_bar = s->plant.receiver_bar;
    engine_ecs_step(&s->ecs, C, &s->in, STEP_MS, &s->cmd);
    if (s->lube_pumps_failed) {
        s->cmd.lube_oil_pumps = false;
    }
    if (s->cmd.fuel_index_pct > 0.0 && s->plant.rpm * (double)s->cmd.direction < 0.0) {
        s->fuel_against_rotation++;
    }
    if (s->cmd.fuel_index_pct > 0.0 && s->ecs.state != OC_ME_STATE_RUNNING) {
        s->fuel_while_stopping++;
    }
    s->cmd.load_torque_nm = propeller_torque_nm(PROP, s->plant.rpm, s->heavy, s->emergence);
    two_stroke_step(&s->plant, P, &s->cmd, (double)STEP_MS / 1000.0);
    s->t_ms += STEP_MS;
}

static void sim_run(Sim *s, double seconds) {
    const int steps = (int)(seconds * 1000.0 / (double)STEP_MS + 0.5);
    for (int i = 0; i < steps; i++) {
        sim_step(s);
    }
}

/* Lube oil builds up once the system is powered, before the first order. */
static void sim_ready(Sim *s) {
    sim_init(s);
    sim_run(s, 10.0);
}

static void test_start_ahead_and_hold(void) {
    Sim s;
    sim_ready(&s);
    CHECK(s.ecs.state == OC_ME_STATE_READY);
    s.order_rpm = 80.0;
    sim_run(&s, 2.0);
    CHECK(s.ecs.state == OC_ME_STATE_STARTING);
    CHECK(s.cmd.start_air && s.cmd.blowers);
    sim_run(&s, 88.0);
    CHECK(s.ecs.state == OC_ME_STATE_RUNNING);
    CHECK(s.ecs.direction == 1);
    CHECK_NEAR(s.plant.rpm, 80.0, 1.5);
    CHECK(!s.cmd.start_air);
    CHECK(s.plant.receiver_bar < P->receiver_max_bar); /* the start drew on the receiver */
}

static void test_start_astern(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = -70.0;
    sim_run(&s, 90.0);
    CHECK(s.ecs.state == OC_ME_STATE_RUNNING);
    CHECK(s.ecs.direction == -1);
    CHECK_NEAR(s.plant.rpm, -70.0, 1.5);
}

/* Full ahead reaches the rated speed; the blowers stop at high load and run at dead slow. */
static void test_full_ahead_and_blowers(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 127.0;
    sim_run(&s, 150.0);
    CHECK_NEAR(s.plant.rpm, 127.0, 2.0);
    CHECK(s.cmd.fuel_index_pct > C->blowers_off_above_pct);
    CHECK(!s.cmd.blowers);
    s.order_rpm = 25.0;
    sim_run(&s, 90.0);
    CHECK_NEAR(s.plant.rpm, 25.0, 1.5);
    CHECK(s.cmd.blowers);
}

/* SR-20 */
static void test_reversal_never_fuels_against_rotation(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 80.0;
    sim_run(&s, 90.0);
    CHECK_NEAR(s.plant.rpm, 80.0, 1.5);
    s.order_rpm = -70.0;
    sim_run(&s, 1.0);
    CHECK(s.ecs.state == OC_ME_STATE_STOPPING);
    CHECK(s.cmd.fuel_index_pct == 0.0);
    sim_run(&s, 150.0);
    CHECK(s.ecs.direction == -1);
    CHECK_NEAR(s.plant.rpm, -70.0, 1.5);
    CHECK(s.fuel_against_rotation == 0);
    CHECK(s.fuel_while_stopping == 0);
}

/* Stop: fuel off, the shaft runs down to rest, READY. */
static void test_stop(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 80.0;
    sim_run(&s, 90.0);
    s.order_rpm = 0.0;
    sim_run(&s, 120.0);
    CHECK(s.ecs.state == OC_ME_STATE_READY);
    CHECK(fabs(s.plant.rpm) < C->stopped_rpm);
    CHECK(s.fuel_while_stopping == 0);
}

/* The setpoint passes the barred range and never stays in it; an order inside it is held below it. */
static void test_barred_range_never_held(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 30.0;
    sim_run(&s, 60.0);
    s.order_rpm = 100.0;
    int inside = 0;
    for (int i = 0; i < 9000; i++) {
        sim_step(&s);
        if (s.ecs.state == OC_ME_STATE_RUNNING && s.ecs.setpoint_rpm > C->barred_low_rpm &&
            s.ecs.setpoint_rpm < C->barred_high_rpm) {
            inside++;
        }
    }
    CHECK(inside == 0);
    CHECK_NEAR(s.plant.rpm, 100.0, 1.5);
    s.order_rpm = 55.0;
    sim_run(&s, 90.0);
    CHECK(s.ecs.target_rpm == C->barred_low_rpm);
    CHECK_NEAR(s.plant.rpm, C->barred_low_rpm, 1.5);
}

/* SR-15 */
static void test_overspeed_shutdown(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 127.0;
    sim_run(&s, 150.0);
    s.emergence = 1.0; /* the propeller comes out of the water and the engine races */
    double max_rpm = 0.0;
    for (int i = 0; i < 2000; i++) {
        sim_step(&s);
        max_rpm = fmax(max_rpm, s.plant.rpm);
    }
    CHECK(max_rpm > C->overspeed_rpm);
    CHECK(s.ecs.state == OC_ME_STATE_SHUTDOWN);
    CHECK(s.ecs.shutdown_cause == OC_ME_SHUTDOWN_OVERSPEED);
    CHECK(s.cmd.fuel_index_pct == 0.0);
    s.emergence = 0.0;
    sim_run(&s, 200.0); /* the order is still 127: shutdown holds */
    CHECK(s.ecs.state == OC_ME_STATE_SHUTDOWN);
    CHECK(fabs(s.plant.rpm) < C->stopped_rpm);
    s.reset = true;
    sim_run(&s, 0.5);
    CHECK(s.ecs.state != OC_ME_STATE_SHUTDOWN);
    CHECK(s.ecs.shutdown_cause == OC_ME_SHUTDOWN_NONE);
}

/* SR-16 */
static void test_lube_oil_shutdown(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 80.0;
    sim_run(&s, 90.0);
    s.lube_pumps_failed = true;
    sim_run(&s, 10.0);
    CHECK(s.ecs.state == OC_ME_STATE_SHUTDOWN);
    CHECK(s.ecs.shutdown_cause == OC_ME_SHUTDOWN_LUBE_OIL);
    CHECK(s.cmd.fuel_index_pct == 0.0);
}

/* A reset held down before the shaft stops does not count: it takes a new press. */
static void test_reset_needs_a_new_press_after_stopping(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 80.0;
    sim_run(&s, 90.0);
    s.lube_pumps_failed = true;
    sim_run(&s, 10.0);
    CHECK(s.ecs.state == OC_ME_STATE_SHUTDOWN);
    s.lube_pumps_failed = false;
    s.reset = true;
    sim_run(&s, 200.0);
    CHECK(s.ecs.state == OC_ME_STATE_SHUTDOWN);
    s.reset = false;
    sim_run(&s, 0.5);
    s.reset = true;
    sim_run(&s, 0.5);
    CHECK(s.ecs.state != OC_ME_STATE_SHUTDOWN);
}

/* SR-17 */
static void test_slowdown_on_high_coolant(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 120.0;
    sim_run(&s, 150.0);
    CHECK_NEAR(s.plant.rpm, 120.0, 1.5);
    s.coolant_override_c = C->coolant_slowdown_c + 2.0;
    sim_run(&s, 120.0);
    CHECK(s.ecs.slowdown);
    CHECK(s.ecs.slowdown_cause == OC_ME_SLOWDOWN_COOLANT);
    CHECK(s.ecs.state == OC_ME_STATE_RUNNING); /* slowed down, not stopped */
    CHECK_NEAR(s.plant.rpm, C->slowdown_rpm, 1.5);
    s.coolant_override_c = C->coolant_reset_c - 2.0;
    sim_run(&s, 120.0);
    CHECK(!s.ecs.slowdown);
    CHECK_NEAR(s.plant.rpm, 120.0, 1.5);
}

/* SR-18 */
static void test_lost_orders_hold_the_last_order(void) {
    Sim s;
    sim_ready(&s);
    s.order_rpm = 80.0;
    sim_run(&s, 90.0);
    s.remote_active = false;
    s.order_rpm = 0.0; /* never sent */
    sim_run(&s, 0.4);
    CHECK(!s.ecs.remote_lost);
    sim_run(&s, 0.3);
    CHECK(s.ecs.remote_lost);
    sim_run(&s, 60.0);
    CHECK(s.ecs.state == OC_ME_STATE_RUNNING);
    CHECK_NEAR(s.plant.rpm, 80.0, 1.5);
    /* Local control takes over. */
    s.in.local_control = true;
    s.in.local_order_rpm = 40.0;
    sim_run(&s, 60.0);
    CHECK(s.ecs.local_control);
    CHECK_NEAR(s.plant.rpm, 40.0, 1.5);
    /* The remote control comes back: the alarm clears; local control keeps the engine until handed back. */
    s.remote_active = true;
    s.order_rpm = 100.0;
    sim_run(&s, 1.0);
    CHECK(!s.ecs.remote_lost);
    CHECK_NEAR(s.plant.rpm, 40.0, 2.0);
}

/* No air in the receiver: the start is blocked, no start air, until the order returns to stop. */
static void test_start_blocked_without_air(void) {
    Sim s;
    sim_ready(&s);
    s.plant.receiver_bar = C->start_air_min_bar - 1.0;
    s.order_rpm = 60.0;
    int air_asked = 0;
    for (int i = 0; i < 500; i++) {
        sim_step(&s);
        if (s.cmd.start_air) {
            air_asked++; /* not even for one step */
        }
    }
    CHECK(air_asked == 0);
    CHECK(s.ecs.start_blocked);
    CHECK(s.ecs.state == OC_ME_STATE_READY);
    CHECK(!s.cmd.start_air);
    CHECK(s.plant.rpm == 0.0);
    s.order_rpm = 0.0;
    sim_run(&s, 0.5);
    CHECK(!s.ecs.start_blocked);
}

/* Power off: everything off, lube-oil pumps included. */
static void test_power_off(void) {
    Sim s;
    sim_ready(&s);
    s.in.power_on = false;
    sim_run(&s, 1.0);
    CHECK(s.ecs.state == OC_ME_STATE_OFF);
    CHECK(!s.cmd.lube_oil_pumps && !s.cmd.start_air && !s.cmd.blowers);
    CHECK(s.cmd.fuel_index_pct == 0.0);
}

int main(void) {
    RUN_TEST(test_start_ahead_and_hold);
    RUN_TEST(test_start_astern);
    RUN_TEST(test_full_ahead_and_blowers);
    RUN_TEST(test_reversal_never_fuels_against_rotation);
    RUN_TEST(test_stop);
    RUN_TEST(test_barred_range_never_held);
    RUN_TEST(test_overspeed_shutdown);
    RUN_TEST(test_lube_oil_shutdown);
    RUN_TEST(test_reset_needs_a_new_press_after_stopping);
    RUN_TEST(test_slowdown_on_high_coolant);
    RUN_TEST(test_lost_orders_hold_the_last_order);
    RUN_TEST(test_start_blocked_without_air);
    RUN_TEST(test_power_off);
    return check_report();
}
