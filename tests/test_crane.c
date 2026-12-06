/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_crane.c
 * @brief The crane's plant (v0.9): poses and pressures against hand-computed
 *        ones, the load chart, each movement's published speed with a light
 *        hook at 1900 rpm, the pump's saturation, stalls, lowering, the end
 *        stops, and each size checked against what the model can reach
 *        (findings F-88, F-89); then the machine crane on the bench.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/crane.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/load.h>

static const double DT = 0.010;
static const double PI = 3.14159265358979323846;
static const double G = 9.81;

static const OcBenchConfig *machine(void) {
    return oc_bench_machine("crane");
}
static const CraneParams *crane(void) {
    return machine()->crane;
}
static const HydraulicPumpParams *pump(void) {
    return machine()->pump;
}
static double rad(double d) {
    return d * PI / 180.0;
}

/* A crane at a pose, with a hook and falls. */
static void at_pose(CraneState *s, double luff_deg, double boom_m, double rope_m, double reeving) {
    crane_init(s, crane(), pump());
    crane_set_pose(s, crane(), CRANE_LUFF, luff_deg);
    crane_set_pose(s, crane(), CRANE_TELE, boom_m);
    s->reeving = reeving;
    crane_set_pose(s, crane(), CRANE_HOIST, rope_m);
}

/* Runs @p seconds at a constant engine speed and spools; returns the last torque. */
static double run(CraneState *s, double hook_t, double reeving, const double spool[CRANE_AXES], double pump_cmd,
                  double rpm, double seconds) {
    const CraneInputs in = { hook_t, reeving };
    double torque = 0.0;
    const int n = (int)lround(seconds / DT);
    for (int i = 0; i < n; i++) {
        torque = crane_step(s, crane(), pump(), &in, spool, pump_cmd, rpm, DT);
    }
    return torque;
}

static void test_the_machine(void) {
    const OcBenchConfig *m = machine();
    CHECK(m != NULL && m->crane != NULL && m->pump != NULL);
    CHECK(m->n_engines == 2U && m->address_claiming);
    CHECK(m->engines[0].drives_pump && !m->engines[1].drives_pump);
    CHECK(strcmp(m->engines[0].plant->name, m->engines[1].plant->name) != 0); /* two classes of engine */
    CHECK_NEAR(m->pump->displacement_max_cc_rev, 180.0, 0.0);
    /* no other machine has a crane */
    static const char *const OTHERS[] = { "single", "twin", "mixed", "twin_conflict_a_wins", "twin_conflict_b_wins",
                                          "vessel", "power" };
    for (size_t i = 0U; i < sizeof(OTHERS) / sizeof(OTHERS[0]); i++) {
        CHECK(oc_bench_machine(OTHERS[i])->crane == NULL);
    }
}

static void test_pose_by_hand(void) {
    CraneState s;
    at_pose(&s, 60.0, 30.0, 10.0, 2.0);
    /* R = 30 cos 60° - 1 = 14; head = 3 + 30 sin 60°; hook = head - 10 / 2 */
    CHECK_NEAR(crane_radius_m(crane(), s.luff_rad, s.boom_m), 14.0, 1e-9);
    CHECK_NEAR(crane_hook_height_m(crane(), &s), 3.0 + (30.0 * sin(rad(60.0))) - 5.0, 1e-9);
    at_pose(&s, 82.0, 12.7, 4.0, 1.0);
    CHECK_NEAR(crane_radius_m(crane(), s.luff_rad, s.boom_m), (12.7 * cos(rad(82.0))) - 1.0, 1e-9);
}

static void test_cylinder_by_hand(void) {
    /* L 30 m at 60°, 10 t: M = 9.81 kN/t * (10 * 15 + 25 * 0.4 * 15) = 2943 kN·m;
     * 4.4 L/° = 0.252101 m³/rad, so 116.74 bar. */
    const double k = 4.4e-3 * 180.0 / PI;
    const double expected = (G * 1000.0 * ((10.0 * 15.0) + (25.0 * 0.4 * 15.0))) / k / 1e5;
    CHECK_NEAR(crane_cylinder_bar(crane(), rad(60.0), 30.0, 10.0), expected, 1e-9);
    CHECK_NEAR(expected, 116.74, 0.01);
    /* and the limiter's inverse gives the load back */
    CHECK_NEAR(crane_load_from_cylinder_t(crane(), rad(60.0), 30.0, expected), 10.0, 1e-9);
    CHECK_NEAR(crane_load_from_cylinder_t(crane(), rad(60.0), 30.0, 0.0), 0.0, 0.0); /* never negative */
}

static void test_chart(void) {
    CHECK_NEAR(crane_chart_t(crane(), 12.7, 6.0), 400.0 / 6.0, 1e-9);   /* by moment */
    CHECK_NEAR(crane_chart_t(crane(), 12.7, 2.0), 120.0, 1e-9);         /* the largest load */
    CHECK_NEAR(crane_chart_t(crane(), 60.0, 50.0), 3.2, 1e-9);
    CHECK_NEAR(crane_chart_t(crane(), 21.35, 3.0), 90.0, 1e-9);         /* halfway between 12.7 m and 30 m */
    CHECK_NEAR(crane_chart_t(crane(), 21.35, 10.0), 36.5, 1e-9);
    /* it falls with the radius and with the length */
    for (double r = 3.0; r < 50.0; r += 1.0) {
        CHECK(crane_chart_t(crane(), 30.0, r + 1.0) <= crane_chart_t(crane(), 30.0, r));
    }
    for (double l = 12.7; l < 60.0; l += 1.0) {
        CHECK(crane_chart_t(crane(), l + 1.0, 20.0) <= crane_chart_t(crane(), l, 20.0));
    }
}

/* Each movement alone reaches its published speed with a light hook at 1900 rpm (BAL 1.03 §8.3). */
static void test_published_speeds(void) {
    static const double TARGET[CRANE_AXES] = { 110.0, 1.2431, 0.12128, 1.45 };
    static const double TOL[CRANE_AXES] = { 1.1, 0.0125, 0.0013, 0.0145 }; /* 1 % */
    for (size_t a = 0U; a < (size_t)CRANE_AXES; a++) {
        CraneState s;
        at_pose(&s, 40.0, 30.0, 40.0, 1.0);
        double spool[CRANE_AXES] = { 0.0, 0.0, 0.0, 0.0 };
        spool[a] = 1.0;
        (void)run(&s, 1.0, 1.0, spool, 100.0, 1900.0, 3.0);
        CHECK_NEAR(s.speed[a], TARGET[a], TOL[a]);
        CHECK_NEAR(s.share, 1.0, 1e-9);
        CHECK(!s.stalled[a]);
    }
}

/* Every full-speed flow fits the pump at 1900 rpm: no published speed is beyond the model (F-88, F-89). */
static void test_sizes_within_reach(void) {
    const double pump_1900 = pump()->displacement_max_cc_rev * 1900.0 / 1000.0;
    for (size_t a = 0U; a < (size_t)CRANE_AXES; a++) {
        CHECK(crane_full_lpm(crane(), (CraneAxis)a) <= pump_1900);
    }
    CHECK_NEAR(crane_full_lpm(crane(), CRANE_HOIST), 338.8, 0.05); /* the published speed's 339 L/min */
    /* the published single-line pull, 86.3 kN, lifts at relief minus the margin */
    const double pmax = pump()->relief_pressure_bar - pump()->ls_margin_bar;
    CHECK_NEAR((86.3e3 / (crane()->hoist_l_per_m * 1e-3)) / 1e5, pmax, 0.2);
    /* the boom can be raised with a load at the chart's limit, at every length, from 30° to 75° */
    static const double LENGTHS[] = { 12.7, 30.0, 45.0, 60.0 };
    for (size_t i = 0U; i < sizeof(LENGTHS) / sizeof(LENGTHS[0]); i++) {
        for (double th = 30.0; th <= 75.0; th += 5.0) {
            const double r = crane_radius_m(crane(), rad(th), LENGTHS[i]);
            const double load = crane_chart_t(crane(), LENGTHS[i], r);
            CHECK(crane_cylinder_bar(crane(), rad(th), LENGTHS[i], load) < pmax);
        }
    }
    /* the slew accelerates a heavy hook at a long radius to full speed within 5 s */
    CraneState s;
    at_pose(&s, 45.0, 30.0, 10.0, 2.0);
    const double spool[CRANE_AXES] = { 0.0, 0.0, 0.0, 1.0 };
    (void)run(&s, 15.0, 2.0, spool, 100.0, 1900.0, 5.0);
    CHECK_NEAR(s.speed[CRANE_SLEW], 1.45, 0.0145);
}

/* Two movements at 1000 rpm ask for more than the pump gives: both slow by the same factor. */
static void test_saturation(void) {
    CraneState s;
    at_pose(&s, 40.0, 30.0, 40.0, 1.0);
    const double spool[CRANE_AXES] = { 1.0, 0.0, 0.0, 1.0 };
    (void)run(&s, 1.0, 1.0, spool, 100.0, 1000.0, 6.0);
    const double demand = crane_full_lpm(crane(), CRANE_HOIST) + crane_full_lpm(crane(), CRANE_SLEW);
    const double share = 180.0 / demand;
    CHECK_NEAR(s.demand_lpm, demand, 1e-9);
    CHECK_NEAR(s.share, share, 0.002);
    CHECK_NEAR(s.speed[CRANE_HOIST] / 110.0, share, 0.002);
    CHECK_NEAR(s.speed[CRANE_SLEW] / 1.45, share, 0.002);
}

/* The pump's torque at full hoist with the published pull: 300 bar at the flow asked for. */
static void test_pump_torque(void) {
    CraneState s;
    at_pose(&s, 70.0, 12.7, 10.0, 1.0);
    const double spool[CRANE_AXES] = { 1.0, 0.0, 0.0, 0.0 };
    const double hook_t = 86.0e3 / G / 1000.0; /* just under the published pull */
    const double torque = run(&s, hook_t, 1.0, spool, 100.0, 1900.0, 4.0); /* the pressure's lag settles */
    const double frac = crane_full_lpm(crane(), CRANE_HOIST) / (180.0 * 1.9);
    const double p_bar = (86.0e3 / (crane()->hoist_l_per_m * 1e-3) / 1e5) + pump()->ls_margin_bar;
    CHECK_NEAR(s.pump.pressure_bar, p_bar, 0.01);
    CHECK_NEAR(torque, 180e-6 * frac * p_bar * 1e5 / (2.0 * PI * pump()->hm_efficiency), 0.5);
    CHECK(torque > 900.0); /* more than the d936la6 gives before boost builds */
}

/* A load beyond relief on one fall does not rise; lowered, it needs only the brake valve's pressure. */
static void test_stall_and_lowering(void) {
    CraneState s;
    at_pose(&s, 70.0, 12.7, 10.0, 1.0);
    double spool[CRANE_AXES] = { 1.0, 0.0, 0.0, 0.0 };
    const double rope0 = s.rope_m;
    (void)run(&s, 10.0, 1.0, spool, 100.0, 1900.0, 3.0); /* 98 kN on one fall: 318 bar */
    CHECK(s.stalled[CRANE_HOIST]);
    CHECK_NEAR(s.rope_m, rope0, 1e-9);
    CHECK_NEAR(s.pump.pressure_bar, pump()->relief_pressure_bar, 0.5);
    spool[CRANE_HOIST] = -1.0;
    (void)run(&s, 10.0, 1.0, spool, 100.0, 1900.0, 1.0);
    CHECK(!s.stalled[CRANE_HOIST]);
    CHECK(s.rope_m > rope0);
    CHECK_NEAR(s.pressure_bar[CRANE_HOIST], crane()->lowering_bar, 0.0);
    /* on four falls it rises */
    at_pose(&s, 70.0, 12.7, 40.0, 4.0);
    spool[CRANE_HOIST] = 1.0;
    (void)run(&s, 10.0, 4.0, spool, 100.0, 1900.0, 1.0);
    CHECK(!s.stalled[CRANE_HOIST] && s.speed[CRANE_HOIST] > 100.0);
}

static void test_end_stops(void) {
    CraneState s;
    at_pose(&s, 80.0, 59.0, 10.0, 1.0);
    const double spool[CRANE_AXES] = { 0.0, 1.0, 1.0, 0.0 };
    (void)run(&s, 0.5, 1.0, spool, 100.0, 1900.0, 20.0);
    CHECK_NEAR(s.luff_rad, rad(82.0), 1e-9);
    CHECK_NEAR(s.boom_m, 60.0, 1e-9);
    /* the two-block limit, and the ground */
    at_pose(&s, 40.0, 12.7, 10.0, 1.0);
    double hoist[CRANE_AXES] = { 1.0, 0.0, 0.0, 0.0 };
    (void)run(&s, 0.5, 1.0, hoist, 100.0, 1900.0, 10.0);
    CHECK_NEAR(s.rope_m, crane()->hook_min_hang_m, 1e-9);
    hoist[CRANE_HOIST] = -1.0;
    (void)run(&s, 0.5, 1.0, hoist, 100.0, 1900.0, 20.0);
    CHECK_NEAR(crane_hook_height_m(crane(), &s), 0.0, 1e-9);
    CHECK_NEAR(s.hook_load_t, 0.0, 0.0); /* resting on the ground */
    CHECK_NEAR(crane_utilisation_pct(crane(), &s), 0.0, 0.0);
}

/* Utilisation: the hook's load over the chart at the pose. */
static void test_utilisation(void) {
    CraneState s;
    at_pose(&s, 40.0, 30.0, 10.0, 2.0);
    const double spool[CRANE_AXES] = { 0.0, 0.0, 0.0, 0.0 };
    (void)run(&s, 7.5, 2.0, spool, 0.0, 1000.0, 0.1);
    const double r = (30.0 * cos(rad(40.0))) - 1.0;
    CHECK_NEAR(crane_utilisation_pct(crane(), &s), 100.0 * 7.5 / (330.0 / r), 1e-9);
}

/* The slew with no flow and no target holds still; a slew at speed brakes to a stop when released. */
static void test_slew_brakes(void) {
    CraneState s;
    at_pose(&s, 45.0, 30.0, 10.0, 2.0);
    double spool[CRANE_AXES] = { 0.0, 0.0, 0.0, 1.0 };
    (void)run(&s, 5.0, 2.0, spool, 100.0, 1900.0, 6.0);
    CHECK(s.speed[CRANE_SLEW] > 1.4);
    spool[CRANE_SLEW] = 0.0;
    (void)run(&s, 5.0, 2.0, spool, 100.0, 1900.0, 6.0);
    CHECK_NEAR(s.speed[CRANE_SLEW], 0.0, 0.0);
    CHECK_NEAR(s.pressure_bar[CRANE_SLEW], 0.0, 0.0);
}

/* The machine crane on the bench: two engines, the crane behind the load port on engine A, its pump in the
 * trace's pump columns, and a pose set by the scenario's signals. */
static void test_on_the_bench(void) {
    static OcBench b;
    oc_bench_init(&b, machine());
    CHECK(b.n_loads == 1U && b.loads[0].kind == OC_LOAD_CRANE && b.loads[0].engine == 0U);
    const OcLoadCrane *c = oc_bench_crane(&b);
    CHECK(c != NULL && oc_bench_pump(&b) == &c->state.pump);
    oc_signals_set(&b.sig, OC_SIG_CRANE_POSE_LUFF_DEG, 60.0);
    oc_signals_set(&b.sig, OC_SIG_CRANE_POSE_BOOM_M, 30.0);
    oc_signals_set(&b.sig, OC_SIG_CRANE_POSE_ROPE_M, 20.0);
    oc_signals_set(&b.sig, OC_SIG_CRANE_REEVING, 2.0);
    J1939Frame tx[OC_BENCH_TX_MAX];
    (void)oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
    CHECK_NEAR(c->state.luff_rad, rad(60.0), 1e-9);
    CHECK_NEAR(c->state.boom_m, 30.0, 1e-9);
    CHECK_NEAR(c->state.rope_m, 20.0, 1e-9);
    CHECK_NEAR(c->state.reeving, 2.0, 0.0);
    CHECK(oc_bench_crane(&b) != NULL);
    static OcBench single;
    oc_bench_init(&single, oc_bench_machine("single"));
    CHECK(oc_bench_crane(&single) == NULL);
}

int main(void) {
    RUN_TEST(test_the_machine);
    RUN_TEST(test_pose_by_hand);
    RUN_TEST(test_cylinder_by_hand);
    RUN_TEST(test_chart);
    RUN_TEST(test_published_speeds);
    RUN_TEST(test_sizes_within_reach);
    RUN_TEST(test_saturation);
    RUN_TEST(test_pump_torque);
    RUN_TEST(test_stall_and_lowering);
    RUN_TEST(test_end_stops);
    RUN_TEST(test_utilisation);
    RUN_TEST(test_slew_brakes);
    RUN_TEST(test_on_the_bench);
    return check_report();
}
