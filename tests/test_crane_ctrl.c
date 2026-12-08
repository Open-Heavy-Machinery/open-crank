/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_crane_ctrl.c
 * @brief The reference controller on the machine crane (v0.9): its calibration
 *        against the plant's (flows, load moment), the dead band, speed with
 *        flow, flow sharing, the load moment limiter's cut (SR-38), lost
 *        sensors and levers, the spools outside RUN, OC_CRANE_VALVES after
 *        OC_PUMP_CMD, the ease-down at a release (v1.0, F-102, SR-42); and in
 *        closed loop with the bench, the published speeds
 *        and the controller's utilisation against the plant's.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/crane.h>
#include <opencrank/machine_ctrl.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/crane_bus.h>
#include <opencrank/runtime/loop.h>
#include <opencrank/runtime/scenario.h>

static McParams g_params;

/* A scripted engine that follows the controller, the operator's target, the levers and the sensors. */
typedef struct {
    McCtx mc;
    uint32_t now_ms;
    float engine_rpm;
    bool engine_follows;
    bool levers_send;
    float lever[OC_CRANE_AXES];
    bool sensors_send;
    OcCraneSensors sensors;
    J1939Tsc1 tsc1;
    OcPumpCmd pump;
    OcCraneValves valves;
    uint32_t valves_count;
    size_t last_n;
    bool valves_after_pump; /* in the last step, OC_CRANE_VALVES came after OC_PUMP_CMD */
} Harness;

static const CraneParams *boom60(void) {
    return oc_bench_machine("crane")->crane;
}

/* The sensors of the plant's pose, with a load on the hook. */
static OcCraneSensors sensors_of(double luff_deg, double boom_m, double hook_t) {
    const double rad = luff_deg * 3.14159265358979 / 180.0;
    OcCraneSensors s = { true, 0.0f, true, (float)luff_deg, true, (float)boom_m, true, 20.0f, true,
                         (float)crane_cylinder_bar(boom60(), rad, boom_m, hook_t) };
    return s;
}

static void h_init(Harness *h) {
    g_params = MC_DEFAULT_PARAMS;
    g_params.crane = true;
    memset(h, 0, sizeof(*h));
    mc_init(&h->mc, &g_params);
    h->engine_rpm = 750.0f;
    h->engine_follows = true;
    h->levers_send = true;
    h->sensors_send = true;
    h->sensors = sensors_of(40.0, 12.7, 0.0);
    h->tsc1.override_mode = J1939_OVERRIDE_DISABLED;
}

static void h_tick(Harness *h) {
    J1939Frame f;
    const bool in_control = (h->tsc1.override_mode == J1939_OVERRIDE_SPEED);
    if (h->engine_follows && in_control && h->tsc1.requested_speed_valid) {
        h->engine_rpm = h->tsc1.requested_speed_rpm;
    }
    const J1939Eec1 e = { 0, true, 10.0f, true, 10.0f, true, h->engine_rpm,
                          in_control ? g_params.source_address : J1939_ADDR_ENGINE_1 };
    j1939_encode_eec1(&e, J1939_ADDR_ENGINE_1, &f);
    mc_handle_frame(&h->mc, &f, h->now_ms);
    const OcOperator op = { true, 750.0f, false, 0.0f, false };
    oc_encode_operator(&op, OC_ADDR_BENCH, &f);
    mc_handle_frame(&h->mc, &f, h->now_ms);
    if (h->levers_send) {
        OcCraneLevers lv = { .valid = { true, true, true, true } };
        for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
            lv.lever_pct[i] = h->lever[i];
        }
        oc_encode_crane_levers(&lv, OC_ADDR_BENCH, &f);
        mc_handle_frame(&h->mc, &f, h->now_ms);
    }
    if (h->sensors_send) {
        oc_encode_crane_sensors(&h->sensors, OC_ADDR_BENCH, &f);
        mc_handle_frame(&h->mc, &f, h->now_ms);
    }
    J1939Frame out[MC_STEP_MAX_FRAMES];
    h->last_n = mc_step(&h->mc, h->now_ms, out, MC_STEP_MAX_FRAMES);
    bool pump_seen = false;
    h->valves_after_pump = false;
    for (size_t i = 0U; i < h->last_n; i++) {
        (void)j1939_decode_tsc1(&out[i], &h->tsc1);
        if (oc_decode_pump_cmd(&out[i], &h->pump)) {
            pump_seen = true;
        }
        if (oc_decode_crane_valves(&out[i], &h->valves)) {
            CHECK(out[i].id == 0x0CFF5127UL);
            h->valves_count++;
            h->valves_after_pump = pump_seen;
        }
    }
    h->now_ms += 10U;
}

static void h_run(Harness *h, uint32_t ms) {
    for (uint32_t t = 0U; t < ms; t += 10U) {
        h_tick(h);
    }
}

static void h_to_run(Harness *h) {
    for (int i = 0; i < 300 && h->mc.state != MC_STATE_RUN; i++) {
        h_tick(h);
    }
    CHECK(h->mc.state == MC_STATE_RUN);
}

/* The controller's flows are the plant's: each lever at 100 % asks for its movement's full flow. */
static void test_flows_match_plant(void) {
    Harness h;
    for (size_t axis = 0U; axis < OC_CRANE_AXES; axis++) {
        h_init(&h);
        h_to_run(&h);
        h.lever[axis] = (axis == 1U) ? 100.0f : -100.0f; /* raise the boom; the others in the direction the LMB allows */
        h_run(&h, 50U);
        CHECK_NEAR(h.mc.crane_demand_lpm, crane_full_lpm(boom60(), (CraneAxis)axis), 0.01);
    }
}

/* The controller's utilisation is the plant's, from the sensors alone, across the chart. */
static void test_lmb_matches_plant(void) {
    static const double POSES[][3] = { /* luff deg, boom m, hook t */
        { 40.0, 12.7, 0.0 }, { 60.0, 12.7, 50.0 }, { 30.0, 30.0, 20.0 }, { 70.0, 45.0, 30.0 },
        { 75.0, 60.0, 10.0 }, { 20.0, 20.0, 40.0 }, { 50.0, 52.0, 18.0 }, { 10.0, 12.7, 30.0 },
        { 80.0, 12.7, 100.0 }, { 81.0, 12.7, 130.0 }, /* near the slewing axis the largest load binds */
    };
    Harness h;
    for (size_t k = 0U; k < sizeof(POSES) / sizeof(POSES[0]); k++) {
        h_init(&h);
        h.sensors = sensors_of(POSES[k][0], POSES[k][1], POSES[k][2]);
        h_to_run(&h);
        CraneState s;
        memset(&s, 0, sizeof(s));
        s.luff_rad = POSES[k][0] * 3.14159265358979 / 180.0;
        s.boom_m = POSES[k][1];
        s.hook_load_t = POSES[k][2];
        const double plant = crane_utilisation_pct(boom60(), &s);
        printf("  luff %4.1f deg, boom %4.1f m, %4.1f t: plant %6.2f %%, controller %6.2f %%\n", POSES[k][0],
               POSES[k][1], POSES[k][2], plant, (double)h.mc.lmb_pct);
        CHECK(h.mc.lmb_valid);
        CHECK(fabs((double)h.mc.lmb_pct - plant) < 1.0); /* the sensors' resolution: 0.1 bar, 0.025 deg */
        CHECK(h.valves.utilisation_valid && fabsf(h.valves.utilisation_pct - fminf(h.mc.lmb_pct, 125.0f)) <= 0.25f); /* saturates */
        const OcCraneLmbState want = (plant >= 100.5) ? OC_CRANE_LMB_STOP
                                     : (plant >= 90.5 && plant < 99.5) ? OC_CRANE_LMB_WARNING
                                     : (plant < 89.5) ? OC_CRANE_LMB_NORMAL
                                                      : h.mc.lmb;
        CHECK(h.mc.lmb == want);
    }
}

/* A lever inside the dead band asks for nothing; just outside it, for its share. */
static void test_dead_band(void) {
    Harness h;
    h_init(&h);
    h_to_run(&h);
    h.lever[3] = 0.9f;
    h_run(&h, 100U);
    CHECK(h.mc.crane_demand_lpm == 0.0f && h.mc.spool_pct[3] == 0.0f);
    CHECK(h.mc.target_rpm == 750.0f); /* nothing asked for: the operator's speed */
    h.lever[3] = 1.1f;
    h_run(&h, 1000U);
    CHECK(h.mc.crane_demand_lpm > 0.0f && h.mc.spool_pct[3] > 1.0f);
}

/* Speed with flow: the speed at which the pump gives the flow asked for, at least work_rpm, at most 1900 rpm. */
static void test_speed_with_flow(void) {
    Harness h;
    h_init(&h);
    h_to_run(&h);
    h.lever[2] = -50.0f; /* 43.7 L/min: below work_rpm's 180 L/min */
    h_run(&h, 100U);
    CHECK_NEAR(h.mc.target_rpm, g_params.work_rpm, 0.01);
    h.lever[0] = -100.0f; /* + 338.8 L/min: 382.5 L/min, 2125 rpm asked, 1900 given */
    h_run(&h, 100U);
    CHECK_NEAR(h.mc.target_rpm, 1900.0, 0.01);
    h.lever[0] = -60.0f; /* 203.3 + 43.7 = 247.0 L/min: 1372 rpm, 1441 with the 5 % margin */
    h_run(&h, 100U);
    /* from the levers themselves, not the eased ones (v1.0): the request falls from the release, as in v0.9 */
    CHECK_NEAR(h.mc.target_rpm, 1.05 * ((0.6 * 338.8) + (0.5 * 87.3216)) * 1000.0 / 180.0, 0.5);
    CHECK(h.mc.target_rpm > 1400.0f && h.mc.target_rpm < 1480.0f);
    CHECK(h.mc.crane_demand_lpm > 260.0f); /* while the hoist's flow is still easing down from 100 % */
    h_run(&h, 1000U);
    h.lever[0] = 0.0f;
    h.lever[2] = 0.0f;
    h.lever[3] = 100.0f; /* 188.5 L/min: 1047 rpm, 1100 with the margin */
    h_run(&h, 100U);
    CHECK_NEAR(h.mc.target_rpm, 1.05 * 188.5 * 1000.0 / 180.0, 0.5);
}

/* Flow sharing: asked for more than the pump gives, every spool gets its lever times the same share. */
/* SR-41 */
static void test_flow_sharing(void) {
    Harness h;
    h_init(&h);
    h_to_run(&h);
    h.lever[0] = -100.0f;
    h.lever[1] = 80.0f;
    h.lever[2] = -40.0f;
    h.lever[3] = 60.0f;
    h_run(&h, 5000U);
    const float share = h.mc.crane_flow_lpm / h.mc.crane_demand_lpm;
    CHECK(share > 0.3f && share < 0.5f);
    CHECK_NEAR(h.mc.crane_flow_lpm, 180.0 * 1900.0 / 1000.0, 1.0); /* the pump's whole flow at 1900 rpm */
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        CHECK_NEAR(h.mc.spool_pct[i], h.lever[i] * share, 0.01);
        CHECK_NEAR(h.valves.spool_pct[i], h.mc.spool_pct[i], 0.05);
    }
    CHECK_NEAR(h.pump.displacement_pct, 100.0, 0.5);
    /* the flow rises at the ramp: from nothing, 50 %/s of 342 L/min */
    h_init(&h);
    h_to_run(&h);
    h.lever[0] = -100.0f;
    h_run(&h, 500U);
    CHECK(h.mc.crane_flow_lpm > 70.0f && h.mc.crane_flow_lpm < 90.0f);
    /* and falls with the lever, eased at 100 %/s (v1.0, F-102): from 100 to 10 % in 0.9 s */
    h_run(&h, 3000U);
    h.lever[0] = -10.0f;
    h_run(&h, 20U);
    CHECK(h.mc.crane_flow_lpm > 300.0f);
    h_run(&h, 900U);
    CHECK_NEAR(h.mc.crane_flow_lpm, 33.88, 0.01);
    CHECK_NEAR(h.mc.crane_lever_pct[0], -10.0, 0.001); /* down to the lever, not past it */
}

/* At 100 % the movements that increase the load moment are cut, the others are not; the warning from 90 %. */
/* SR-38, SR-39 */
static void test_lmb_cut(void) {
    Harness h;
    h_init(&h);
    h.sensors = sensors_of(30.0, 30.0, 25.0); /* over the chart at 30 m and 25 m */
    h_to_run(&h);
    CHECK(h.mc.lmb == OC_CRANE_LMB_STOP && h.mc.lmb_pct >= 100.0f);
    const float cut[4] = { 50.0f, -50.0f, 50.0f, 0.0f };    /* hoist up, luff down, telescope out */
    const float allowed[4] = { -50.0f, 50.0f, -50.0f, 50.0f }; /* hoist down, luff up, telescope in, slew */
    memcpy(h.lever, cut, sizeof(cut));
    h_run(&h, 1000U);
    CHECK(h.mc.crane_demand_lpm == 0.0f);
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        CHECK(h.mc.spool_pct[i] == 0.0f && h.valves.spool_pct[i] == 0.0f);
    }
    CHECK(h.valves.lmb == OC_CRANE_LMB_STOP);
    memcpy(h.lever, allowed, sizeof(allowed));
    h_run(&h, 1000U);
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        CHECK(h.mc.spool_pct[i] * allowed[i] > 0.0f);
    }
    /* below the chart nothing is cut */
    h_init(&h);
    h.sensors = sensors_of(60.0, 30.0, 10.0);
    h_to_run(&h);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL);
    memcpy(h.lever, cut, sizeof(cut));
    h_run(&h, 1000U);
    CHECK(h.mc.spool_pct[0] > 0.0f && h.mc.spool_pct[1] < 0.0f && h.mc.spool_pct[2] > 0.0f);
    /* the warning, between 90 and 100 % */
    h_init(&h);
    h.sensors = sensors_of(60.0, 30.0, 0.0);
    CraneState s;
    memset(&s, 0, sizeof(s));
    s.luff_rad = 60.0 * 3.14159265358979 / 180.0;
    s.boom_m = 30.0;
    s.hook_load_t = 1.0;
    const double one_t = crane_utilisation_pct(boom60(), &s); /* % per tonne at this pose */
    h.sensors = sensors_of(60.0, 30.0, 95.0 / one_t);
    h_to_run(&h);
    CHECK(h.mc.lmb == OC_CRANE_LMB_WARNING && h.valves.lmb == OC_CRANE_LMB_WARNING);
}

/* SR-43 (F-144): a movement the stop cut stays cut while its lever is held that way, even once the
 * utilisation falls back under 100 %; the state still says what the utilisation is (SR-39). Its lever back
 * in the dead band releases it; a lever the other way is never held; stale levers neither hold nor release. */
static void test_lmb_cut_held(void) {
    Harness h;
    CraneState s;
    memset(&s, 0, sizeof(s));
    s.luff_rad = 60.0 * 3.14159265358979 / 180.0;
    s.boom_m = 30.0;
    s.hook_load_t = 1.0;
    const double one_t = crane_utilisation_pct(boom60(), &s); /* % per tonne at this pose */
    const OcCraneSensors over = sensors_of(60.0, 30.0, 110.0 / one_t);
    const OcCraneSensors warn = sensors_of(60.0, 30.0, 95.0 / one_t);
    const OcCraneSensors fine = sensors_of(60.0, 30.0, 50.0 / one_t);
    const float cut[4] = { 50.0f, -50.0f, 50.0f, 30.0f }; /* hoist up, luff down, telescope out; and slew */
    h_init(&h);
    h.sensors = over;
    h_to_run(&h);
    memcpy(h.lever, cut, sizeof(cut));
    h_run(&h, 500U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_STOP);
    CHECK(h.mc.spool_pct[0] == 0.0f && h.mc.spool_pct[1] == 0.0f && h.mc.spool_pct[2] == 0.0f);
    CHECK(h.mc.spool_pct[3] > 0.0f);
    h.sensors = warn; /* the utilisation falls back under 100 % with the levers still held */
    h_run(&h, 1000U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_WARNING && h.valves.lmb == OC_CRANE_LMB_WARNING);
    CHECK(h.mc.spool_pct[0] == 0.0f && h.mc.spool_pct[1] == 0.0f && h.mc.spool_pct[2] == 0.0f);
    CHECK(h.valves.spool_pct[0] == 0.0f && h.valves.spool_pct[1] == 0.0f && h.valves.spool_pct[2] == 0.0f);
    CHECK(h.mc.spool_pct[3] > 0.0f); /* slewing was never cut */
    h.sensors = fine; /* far under the chart: still held */
    h_run(&h, 500U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL && h.mc.spool_pct[1] == 0.0f);
    /* stale levers neither hold nor release */
    h.levers_send = false;
    h_run(&h, 500U);
    h.levers_send = true;
    h_run(&h, 100U);
    CHECK(h.mc.spool_pct[0] == 0.0f && h.mc.spool_pct[1] == 0.0f && h.mc.spool_pct[2] == 0.0f);
    /* the luff lever inside the dead band releases the luff alone */
    h.lever[1] = -0.5f;
    h_run(&h, 50U);
    h.lever[1] = -50.0f;
    h_run(&h, 500U);
    CHECK(h.mc.spool_pct[1] < 0.0f);
    CHECK(h.mc.spool_pct[0] == 0.0f && h.mc.spool_pct[2] == 0.0f);
    /* the other way releases too, and is allowed at once: hoist down, telescope in */
    h.lever[0] = -50.0f;
    h.lever[2] = -50.0f;
    h_run(&h, 500U);
    CHECK(h.mc.spool_pct[0] < 0.0f && h.mc.spool_pct[2] < 0.0f);
    h.lever[0] = 50.0f;
    h.lever[2] = 50.0f;
    h_run(&h, 1000U); /* a reversed lever is eased through 0 first (SR-42) */
    CHECK(h.mc.spool_pct[0] > 0.0f && h.mc.spool_pct[2] > 0.0f);
    /* without a stop, nothing is ever held */
    h_init(&h);
    h.sensors = warn;
    h_to_run(&h);
    memcpy(h.lever, cut, sizeof(cut));
    h_run(&h, 500U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_WARNING && h.mc.spool_pct[1] < 0.0f);
}

/* Lost or invalid sensors stop the LMB, as a limiter that cannot see the load must; lost levers stop the
 * movements. */
static void test_lost_inputs(void) {
    Harness h;
    h_init(&h);
    h_to_run(&h);
    h.lever[0] = 50.0f;
    h_run(&h, 1000U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL && h.mc.spool_pct[0] > 0.0f);
    h.sensors_send = false;
    h_run(&h, 200U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL); /* 200 ms: still fresh */
    h_run(&h, 20U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_STOP && !h.mc.lmb_valid && h.mc.spool_pct[0] == 0.0f);
    CHECK(h.valves.lmb == OC_CRANE_LMB_STOP && !h.valves.utilisation_valid);
    h.lever[0] = -50.0f; /* lowering stays possible */
    h_run(&h, 100U);
    CHECK(h.mc.spool_pct[0] < 0.0f);
    /* a sensor "not available" is as lost */
    h.sensors_send = true;
    h.sensors.cylinder_valid = false;
    h.lever[0] = 50.0f;
    h_run(&h, 100U);
    /* the lowering eases down (allowed at 100 %), hoisting up is cut: never a hoisting spool */
    CHECK(h.mc.lmb == OC_CRANE_LMB_STOP && h.mc.spool_pct[0] < 0.0f && h.mc.spool_pct[0] > -45.0f);
    h_run(&h, 500U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_STOP && h.mc.spool_pct[0] == 0.0f);
    h.sensors.cylinder_valid = true;
    h_run(&h, 1000U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL && h.mc.spool_pct[0] == 0.0f); /* the stop's cut is held (SR-43) */
    h.lever[0] = 0.0f; /* until the lever returns to neutral */
    h_run(&h, 50U);
    h.lever[0] = 50.0f;
    h_run(&h, 1000U);
    CHECK(h.mc.lmb == OC_CRANE_LMB_NORMAL && h.mc.spool_pct[0] > 0.0f);
    /* lost levers */
    h.levers_send = false;
    h_run(&h, 200U);
    CHECK(h.mc.spool_pct[0] > 0.0f);
    h_run(&h, 20U);
    CHECK(h.mc.crane_demand_lpm == 0.0f && h.mc.spool_pct[0] == 0.0f && h.valves.spool_pct[0] == 0.0f);
}

/* Easing down at a release (v1.0, F-102): a released lever's spool falls at 100 %/s, each spool keeping its
 * share, and is at 0 within 1 s; a lever reversed eases to 0 first; the speed request falls from the release. */
/* SR-42 */
static void test_release_eases(void) {
    Harness h;
    h_init(&h);
    h_to_run(&h);
    h.lever[0] = -100.0f; /* lowering, never cut */
    h.lever[3] = 50.0f;
    h_run(&h, 5000U);
    const float share = h.mc.spool_pct[0] / h.lever[0];
    CHECK(share > 0.5f && share <= 1.0f);
    h.lever[0] = 0.0f;
    h.lever[3] = 0.0f;
    h_run(&h, 500U); /* 50 steps of 1 %: half way */
    CHECK_NEAR(h.mc.crane_lever_pct[0], -50.0, 0.01);
    CHECK_NEAR(h.mc.crane_lever_pct[3], 0.0, 0.01); /* 50 % is eased out in 0.5 s */
    CHECK(h.mc.spool_pct[0] < -40.0f && h.valves.spool_pct[0] < -40.0f); /* not at once */
    CHECK(h.pump.displacement_pct > 10.0f);
    CHECK(h.mc.target_rpm == g_params.work_rpm); /* the request falls from the release, to the work speed while the pump still turns a movement */
    h_run(&h, 490U);
    CHECK(h.mc.spool_pct[0] < 0.0f); /* not before 1 s */
    h_run(&h, 20U);
    CHECK(h.mc.spool_pct[0] == 0.0f && h.valves.spool_pct[0] == 0.0f && h.mc.crane_flow_lpm == 0.0f); /* within 1 s */
    CHECK(h.pump.displacement_pct == 0.0f);
    /* reversed: down to 0 first at the same rate, never past it, then the new direction at once */
    h_init(&h);
    h_to_run(&h);
    h.lever[3] = 50.5f; /* 50.5 steps of 1 %: the last one ends at 0, not at -0.5 */
    h_run(&h, 3000U);
    h.lever[3] = -50.0f;
    h_run(&h, 250U);
    CHECK_NEAR(h.mc.crane_lever_pct[3], 25.5, 0.01);
    CHECK(h.mc.spool_pct[3] > 0.0f);
    h_run(&h, 260U);
    CHECK_NEAR(h.mc.crane_lever_pct[3], 0.0, 0.01); /* stopped at 0 */
    h_run(&h, 10U);
    CHECK_NEAR(h.mc.crane_lever_pct[3], -50.0, 0.01);
    /* a rise is not eased in the levers: the flow's ramp limits it */
    h_init(&h);
    h_to_run(&h);
    h.lever[2] = -50.0f;
    h_run(&h, 10U);
    CHECK_NEAR(h.mc.crane_lever_pct[2], -50.0, 0.01);
}

/* The spools are 0 outside RUN, and OC_CRANE_VALVES is the fifth frame, after OC_PUMP_CMD. */
static void test_frames_and_states(void) {
    Harness h;
    h_init(&h);
    h.lever[0] = -80.0f;
    h_tick(&h);
    CHECK(h.mc.state != MC_STATE_RUN);
    CHECK(h.valves_count == 1U && h.valves_after_pump);
    CHECK(h.valves.spool_pct[0] == 0.0f && h.pump.displacement_pct == 0.0f);
    for (int i = 0; i < 300 && h.mc.state != MC_STATE_RUN; i++) { /* the engine runs, the lever is held */
        CHECK(h.mc.spool_pct[0] == 0.0f && h.valves.spool_pct[0] == 0.0f);
        h_tick(&h);
    }
    h_to_run(&h);
    h_run(&h, 1000U);
    CHECK(h.valves.spool_pct[0] < -1.0f && h.valves_after_pump);
    CHECK(h.last_n >= 3U && h.last_n <= MC_STEP_MAX_FRAMES);
    /* the engine lost: FAULT, the spools at 0 */
    h.engine_follows = false;
    h.engine_rpm = 0.0f;
    for (int i = 0; i < 300 && h.mc.state != MC_STATE_FAULT; i++) {
        h_tick(&h);
    }
    CHECK(h.mc.state == MC_STATE_FAULT); /* at once, not eased (F-102) */
    CHECK(h.mc.spool_pct[0] == 0.0f && h.valves.spool_pct[0] == 0.0f && h.mc.crane_flow_lpm == 0.0f);
    /* nothing eases down out of FAULT: released meanwhile, the lever moves nothing once back in RUN */
    h.lever[0] = 0.0f;
    h.engine_follows = true;
    h.engine_rpm = 750.0f;
    mc_clear_fault(&h.mc);
    h_to_run(&h);
    CHECK(h.mc.crane_lever_pct[0] == 0.0f && h.mc.spool_pct[0] == 0.0f && h.valves.spool_pct[0] == 0.0f);
    /* without the flag, no crane frame and the crane's frames are not taken */
    McCtx c;
    mc_init(&c, &MC_DEFAULT_PARAMS);
    J1939Frame f;
    const OcCraneLevers lv = { .valid = { true, true, true, true }, .lever_pct = { 50.0f, 0.0f, 0.0f, 0.0f } };
    oc_encode_crane_levers(&lv, OC_ADDR_BENCH, &f);
    mc_handle_frame(&c, &f, 0U);
    CHECK(!c.levers_seen);
    J1939Frame out[MC_STEP_MAX_FRAMES];
    const size_t n = mc_step(&c, 0U, out, MC_STEP_MAX_FRAMES);
    for (size_t i = 0U; i < n; i++) {
        CHECK(j1939_id_pgn(out[i].id) != OC_PGN_CRANE_VALVES);
    }
}

/* Closed loop with the bench: the levers move the crane at their published speeds, shared when the pump
 * cannot give them all, and the controller's utilisation follows the plant's. */
static OcLoop g_loop;

static void set(const char *name, double v) {
    OcSignalId id;
    CHECK(oc_signal_from_name(name, &id));
    oc_signals_set(&g_loop.bench.sig, id, v);
}

static void steps(int n) {
    for (int k = 0; k < n; k++) {
        oc_loop_step(&g_loop);
    }
}

/* SR-40, SR-41 */
static void test_closed_loop(void) {
    const OcBenchConfig *c = oc_bench_machine("crane");
    const McParams *p = oc_loop_mc_params(c);
    CHECK(p->crane && p->address_claiming);
    oc_loop_init(&g_loop, c, p, NULL);
    const OcLoadCrane *lc = oc_bench_crane(&g_loop.bench);
    set("key_on", 1.0);
    set("engine2.key_on", 1.0);
    set("target_rpm", 800.0);
    set("crane.hook_t", 20.0);
    set("crane.reeving", 4.0);
    steps(50);
    set("start", 1.0);
    set("engine2.start", 1.0);
    steps(250);
    set("start", 0.0);
    set("engine2.start", 0.0);
    steps(300);
    CHECK(g_loop.mc.state == MC_STATE_RUN);
    /* the load lifted off the ground first */
    set("crane.hoist", 100.0);
    steps(500);
    set("crane.hoist", 0.0);
    steps(300);
    CHECK(lc->state.hook_load_t > 19.0);
    /* one movement within the pump: its published speed */
    set("crane.luff", 50.0);
    steps(800);
    const double luff = lc->state.speed[CRANE_LUFF];
    printf("  luff at 50 %%: %.4f deg/s (published %.4f), engine %.0f rpm\n", luff, 0.5 * boom60()->luff_full_deg_s,
           g_loop.bench.engine[0].four.plant.rpm);
    CHECK(fabs(luff - 0.5 * boom60()->luff_full_deg_s) < 0.02 * boom60()->luff_full_deg_s);
    set("crane.luff", 0.0);
    steps(300);
    /* all four: more than the pump gives, the same share each */
    set("crane.hoist", -80.0); /* lowering: raising would reach the two-block limit */
    set("crane.luff", 60.0);
    set("crane.tele", 50.0);
    set("crane.slew", 40.0);
    steps(1000);
    const double sh = -lc->state.speed[CRANE_HOIST] / (0.8 * boom60()->hoist_full_mpm) /* rope speed, single line */;
    const double sl = lc->state.speed[CRANE_LUFF] / (0.6 * boom60()->luff_full_deg_s);
    const double st = lc->state.speed[CRANE_TELE] / (0.5 * boom60()->tele_full_m_s);
    printf("  four levers: hoist %.3f, luff %.3f, telescope %.3f of their speeds; engine %.0f rpm, utilisation "
           "plant %.2f %%, controller %.2f %%\n",
           sh, sl, st, g_loop.bench.engine[0].four.plant.rpm, crane_utilisation_pct(boom60(), &lc->state),
           (double)g_loop.mc.lmb_pct);
    CHECK(sh > 0.2 && sh < 0.9);
    CHECK(fabs(sl - sh) < 0.03 && fabs(st - sh) < 0.03);
    CHECK(g_loop.bench.engine[0].four.plant.rpm > 1700.0); /* no stall */
    CHECK(fabs(crane_utilisation_pct(boom60(), &lc->state) - (double)g_loop.mc.lmb_pct) < 2.0);
    CHECK(g_loop.queue_overflows == 0U);
}

/* scenarios/crane/movements_light: each movement alone with a light hook reaches its published speed
 * (ROADMAP v0.9; F-88, F-89: every size checked against what the model reaches). */
static OcScenario g_scn;

static void test_published_speeds(void) {
    char err[600];
    CHECK(oc_scenario_load(OC_SCENARIO_DIR "/crane/movements_light.csv", &g_scn, err, sizeof(err)));
    const OcBenchConfig *c = oc_bench_machine("crane");
    oc_loop_init(&g_loop, c, oc_loop_mc_params(c), &g_scn);
    const OcLoadCrane *lc = oc_bench_crane(&g_loop.bench);
    /* each window: 3 s after its lever, until it is released */
    static const struct { CraneAxis axis; uint32_t from_ms, to_ms; } W[] = {
        { CRANE_HOIST, 9000U, 10990U }, { CRANE_LUFF, 15000U, 16490U },
        { CRANE_TELE, 21000U, 22990U }, { CRANE_SLEW, 30000U, 32990U },
    };
    const double published[CRANE_AXES] = { c->crane->hoist_full_mpm, c->crane->luff_full_deg_s,
                                           c->crane->tele_full_m_s, c->crane->slew_full_rpm };
    double lo[CRANE_AXES] = { 1e9, 1e9, 1e9, 1e9 };
    while (!oc_bench_scenario_done(&g_loop.bench)) {
        oc_loop_step(&g_loop);
        for (size_t k = 0U; k < CRANE_AXES; k++) {
            const uint32_t t = g_loop.bench.t_ms;
            if (t >= W[k].from_ms && t <= W[k].to_ms && lc->state.speed[W[k].axis] < lo[k]) {
                lo[k] = lc->state.speed[W[k].axis];
            }
        }
    }
    for (size_t k = 0U; k < CRANE_AXES; k++) {
        printf("  axis %u: at least %.4f, published %.4f\n", (unsigned)k, lo[k], published[k]);
        CHECK(lo[k] >= 0.98 * published[k] && lo[k] <= 1.01 * published[k]);
    }
    CHECK(g_loop.mc.state == MC_STATE_RUN);
}

int main(void) {
    RUN_TEST(test_flows_match_plant);
    RUN_TEST(test_lmb_matches_plant);
    RUN_TEST(test_dead_band);
    RUN_TEST(test_speed_with_flow);
    RUN_TEST(test_flow_sharing);
    RUN_TEST(test_lmb_cut);
    RUN_TEST(test_lmb_cut_held);
    RUN_TEST(test_lost_inputs);
    RUN_TEST(test_frames_and_states);
    RUN_TEST(test_release_eases);
    RUN_TEST(test_closed_loop);
    RUN_TEST(test_published_speeds);
    return check_report();
}
