/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_two_stroke.c
 * @brief The two-stroke plant (v0.6): no self-start, air start ahead and
 *        astern from the receiver, no fuel torque against the direction of
 *        rotation, losses never reverse the shaft, the rated point on the
 *        heavy propeller curve, the blowers' air, the receiver refilled,
 *        lube oil, determinism.
 */

#include <string.h>

#include "check.h"
#include <opencrank/loads/propeller.h>
#include <opencrank/plants/s50me.h>

static const TwoStrokeParams *const P = &PLANT2S_S50ME;
static const PropellerParams *const PROP = &PROPELLER_FPP;
static const double DT = 0.010;

/* Run with the propeller as the load, on the curve given by @p heavy. */
static void run(TwoStrokeState *s, TwoStrokeInputs *in, double heavy, double seconds) {
    const int steps = (int)(seconds / DT + 0.5);
    for (int i = 0; i < steps; i++) {
        in->load_torque_nm = propeller_torque_nm(PROP, s->rpm, heavy, 0.0);
        two_stroke_step(s, P, in, DT);
    }
}

/* Fuel alone does nothing on a stationary shaft: firing is the control system's, after air start. */
static void test_no_self_start(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    TwoStrokeInputs in = { .fuel_index_pct = 100.0, .direction = 1, .blowers = true };
    run(&s, &in, 1.0, 5.0);
    CHECK(s.rpm == 0.0);
    CHECK(s.indicated_torque_nm == 0.0);
}

/* Start air turns the engine ahead, above its minimum running speed, and draws the receiver down. */
static void test_air_start_ahead(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    CHECK(s.receiver_bar == P->receiver_max_bar);
    TwoStrokeInputs in = { .direction = 1, .start_air = true, .blowers = true };
    run(&s, &in, propeller_heavy_curve_factor(PROP), 5.0);
    CHECK(s.rpm > 0.15 * 127.0); /* MAN: an ME engine runs down to 15-20 % of L1 speed */
    CHECK(s.rpm < P->air_start_cut_rpm);
    CHECK_NEAR(s.receiver_bar, 30.0 - (0.42 - 0.0042) * 5.0, 0.01);
}

/* The same, astern: the speed is negative. */
static void test_air_start_astern(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    TwoStrokeInputs in = { .direction = -1, .start_air = true, .blowers = true };
    run(&s, &in, propeller_heavy_curve_factor(PROP), 5.0);
    CHECK(s.rpm < -0.15 * 127.0);
    CHECK(s.rpm > -P->air_start_cut_rpm);
}

/* Below the receiver's minimum there is no start. */
static void test_no_start_below_minimum_pressure(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    s.receiver_bar = P->receiver_min_bar - 0.1;
    TwoStrokeInputs in = { .direction = 1, .start_air = true, .blowers = true };
    two_stroke_step(&s, P, &in, DT);
    CHECK(s.air_start_torque_nm == 0.0);
    CHECK(s.rpm == 0.0);
}

/* Fuel only acts in the direction the engine turns: fired astern while turning ahead, no torque. */
/* SR-20 */
static void test_no_fuel_torque_against_rotation(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    s.rpm = 60.0;
    TwoStrokeInputs in = { .fuel_index_pct = 100.0, .direction = -1, .blowers = true };
    two_stroke_step(&s, P, &in, DT);
    CHECK(s.indicated_torque_nm == 0.0);

    two_stroke_init(&s, P);
    s.rpm = 60.0;
    in.direction = 1;
    two_stroke_step(&s, P, &in, DT);
    CHECK(s.indicated_torque_nm > 0.0);

    two_stroke_init(&s, P);
    s.rpm = -60.0;
    in.direction = -1;
    two_stroke_step(&s, P, &in, DT);
    CHECK(s.indicated_torque_nm < 0.0);
}

/* Friction and the propeller slow the shaft to rest and never turn it the other way. */
static void test_losses_never_reverse_the_shaft(void) {
    for (int sign = -1; sign <= 1; sign += 2) {
        TwoStrokeState s;
        two_stroke_init(&s, P);
        s.rpm = 50.0 * sign;
        TwoStrokeInputs in = { .direction = 0 };
        int crossed = 0;
        for (int i = 0; i < 6000; i++) {
            in.load_torque_nm = propeller_torque_nm(PROP, s.rpm, 1.0, 0.0);
            two_stroke_step(&s, P, &in, DT);
            if (s.rpm * sign < 0.0) {
                crossed = 1;
            }
        }
        CHECK(crossed == 0);
        CHECK(s.rpm == 0.0);
    }
}

/* At full fuel on the heavy propeller curve the engine settles at its rated speed. */
static void test_rated_point_on_the_heavy_curve(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    s.rpm = 60.0;
    TwoStrokeInputs in = { .fuel_index_pct = 100.0, .direction = 1, .lube_oil_pumps = true };
    run(&s, &in, propeller_heavy_curve_factor(PROP), 180.0);
    CHECK_NEAR(s.rpm, 127.0, 0.01 * 127.0);
    CHECK_NEAR(s.brake_torque_nm, 1012827.0, 0.02 * 1012827.0);
    CHECK(s.boost_frac > 0.98);
}

/* With no boost yet, the blowers' air lets more fuel burn. */
static void test_blowers_raise_the_air(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    s.rpm = 25.0;
    TwoStrokeInputs in = { .fuel_index_pct = 40.0, .direction = 1, .blowers = false };
    two_stroke_step(&s, P, &in, DT);
    CHECK_NEAR(s.burnt_frac, P->boost_floor_frac, 1e-9);

    two_stroke_init(&s, P);
    s.rpm = 25.0;
    in.blowers = true;
    two_stroke_step(&s, P, &in, DT);
    CHECK_NEAR(s.burnt_frac, 0.40, 1e-9);
    CHECK(s.air_frac >= P->blower_air_frac);
}

/* The compressor refills the receiver, up to full and no further. */
static void test_receiver_refills(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    s.receiver_bar = 20.0;
    TwoStrokeInputs in = { .direction = 0 };
    run(&s, &in, 1.0, 10.0);
    CHECK_NEAR(s.receiver_bar, 20.0 + 0.0042 * 10.0, 1e-6);
    run(&s, &in, 1.0, 3600.0);
    CHECK(s.receiver_bar == P->receiver_max_bar);
}

/* Lube-oil pressure follows the pumps, not the engine. */
static void test_lube_oil_follows_the_pumps(void) {
    TwoStrokeState s;
    two_stroke_init(&s, P);
    TwoStrokeInputs in = { .direction = 0, .lube_oil_pumps = true };
    run(&s, &in, 1.0, 20.0);
    CHECK_NEAR(s.oil_pressure_kpa, P->oil_nominal_kpa, 1.0);
    in.lube_oil_pumps = false;
    run(&s, &in, 1.0, 20.0);
    CHECK(s.oil_pressure_kpa < 1.0);
}

/* Same inputs, same state, bit for bit. */
static void test_deterministic(void) {
    TwoStrokeState a, b;
    two_stroke_init(&a, P);
    two_stroke_init(&b, P);
    TwoStrokeInputs ia = { .direction = -1, .start_air = true, .blowers = true };
    TwoStrokeInputs ib = ia;
    run(&a, &ia, 1.1, 3.0);
    run(&b, &ib, 1.1, 3.0);
    ia.start_air = false;
    ib.start_air = false;
    ia.fuel_index_pct = 60.0;
    ib.fuel_index_pct = 60.0;
    run(&a, &ia, 1.1, 20.0);
    run(&b, &ib, 1.1, 20.0);
    CHECK(memcmp(&a, &b, sizeof(a)) == 0);
    CHECK(a.rpm < 0.0);
}

int main(void) {
    RUN_TEST(test_no_self_start);
    RUN_TEST(test_air_start_ahead);
    RUN_TEST(test_air_start_astern);
    RUN_TEST(test_no_start_below_minimum_pressure);
    RUN_TEST(test_no_fuel_torque_against_rotation);
    RUN_TEST(test_losses_never_reverse_the_shaft);
    RUN_TEST(test_rated_point_on_the_heavy_curve);
    RUN_TEST(test_blowers_raise_the_air);
    RUN_TEST(test_receiver_refills);
    RUN_TEST(test_lube_oil_follows_the_pumps);
    RUN_TEST(test_deterministic);
    return check_report();
}
