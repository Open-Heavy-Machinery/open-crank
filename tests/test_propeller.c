/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_propeller.c
 * @brief Fixed-pitch propeller (v0.6): the square law, its sign, the heavy
 *        curve through the rated point, the light curve, emergence.
 */

#include "check.h"
#include <opencrank/loads/propeller.h>

static const PropellerParams *const P = &PROPELLER_FPP;

/* 13,470 kW at 127 rpm: 13 470 000 / (2 pi 127 / 60) Nm. */
static const double RATED_TORQUE_NM = 1012826.96855803;

static void test_square_law(void) {
    const double t60 = propeller_torque_nm(P, 60.0, 1.0, 0.0);
    CHECK(t60 > 0.0);
    CHECK_NEAR(propeller_torque_nm(P, 120.0, 1.0, 0.0), 4.0 * t60, 1e-6 * t60);
    CHECK(propeller_torque_nm(P, 0.0, 1.0, 0.0) == 0.0);
}

/* It reverses with the shaft: astern, the torque is astern too, so it always opposes motion. */
static void test_reverses_with_the_shaft(void) {
    const double ahead = propeller_torque_nm(P, 80.0, 1.0, 0.0);
    const double astern = propeller_torque_nm(P, -80.0, 1.0, 0.0);
    CHECK(ahead > 0.0);
    CHECK_NEAR(astern, -ahead, 1e-9 * ahead);
}

/* The rated point lies on the heavy curve; the light curve runs lighter by (1 + LRM)^3. */
static void test_heavy_curve_through_the_rated_point(void) {
    const double heavy = propeller_heavy_curve_factor(P);
    CHECK_NEAR(heavy, 1.05 * 1.05 * 1.05, 1e-12);
    CHECK_NEAR(propeller_torque_nm(P, 127.0, heavy, 0.0), RATED_TORQUE_NM, 1.0);
    CHECK_NEAR(propeller_torque_nm(P, 127.0, 1.0, 0.0), RATED_TORQUE_NM / heavy, 1.0);
}

static void test_emergence(void) {
    const double full = propeller_torque_nm(P, 100.0, 1.0, 0.0);
    CHECK_NEAR(propeller_torque_nm(P, 100.0, 1.0, 0.5), 0.5 * full, 1e-6 * full);
    CHECK(propeller_torque_nm(P, 100.0, 1.0, 1.5) == 0.0);       /* clamped to 1: out of the water */
    CHECK_NEAR(propeller_torque_nm(P, 100.0, 1.0, -0.5), full, 1e-6 * full); /* clamped to 0 */
}

int main(void) {
    RUN_TEST(test_square_law);
    RUN_TEST(test_reverses_with_the_shaft);
    RUN_TEST(test_heavy_curve_through_the_rated_point);
    RUN_TEST(test_emergence);
    return check_report();
}
