/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_l2_loop.c
 * @brief The Level 2 loop in memory: the edge model against the plant's
 *        angle, the HSI's bias in the ECU's speed, the DUT-to-plant delay, an
 *        injection end to end, a lost tooth, the observables, determinism,
 *        and the external ECU and controller modes.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "check.h"
#include <opencrank/can_otk.h>
#include <opencrank/l2/l2_accept.h>
#include <opencrank/l2/l2_loop.h>
#include <opencrank/runtime/bench.h>

/* A scenario in memory: hold @p rpm from rest, then optionally lose a tooth at 8 s. */
static void scenario(OcScenario *s, double rpm, int lose_tooth) {
    char text[512];
    (void)snprintf(text, sizeof(text),
                   "time_s,signal,value\n0.0,key_on,1\n0.0,target_rpm,%.0f\n0.5,start,1\n3.0,start,0\n%s12.0,end,0\n",
                   rpm, lose_tooth ? "8.0,fault.crank_teeth_lost,1\n" : "");
    char err[256];
    CHECK(otk_scenario_parse(text, &OC_SIGNAL_TABLE, s, err, sizeof(err)));
}

static OcL2Loop L, M;

static void run_until(OcL2Loop *l, uint32_t ms) {
    OtkCanFrame tx[4];
    while (l->t_ms < ms && !oc_l2_loop_done(l)) {
        (void)oc_l2_loop_step(l, tx, 4U);
    }
}

/* In FULL sync, the tooth the ECU believes it last saw is the one at the plant's angle. */
static void test_edges_at_the_plants_angle(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    OcL2LoopConfig cfg = OC_L2_LOOP_D936LA6;
    cfg.hsi_bias = 0.0;
    oc_l2_loop_init(&L, &cfg, &s);
    run_until(&L, 6000U);
    int checked = 0, wrong = 0;
    OtkCanFrame tx[4];
    for (int k = 0; k < 2000; k++) {
        (void)oc_l2_loop_step(&L, tx, 4U);
        const double a = oc_l2_acc_deg(L.plant.acc);         /* the angle at the end of this step */
        const double rel = fmod(a + 60.0 + 720.0, 360.0);     /* from tooth 0 of this revolution */
        const double pos = rel / 6.0;
        if (pos >= 58.0 || fabs(pos - floor(pos + 1e-9)) < 1e-3) {
            continue; /* in the gap, or on an edge: ambiguous */
        }
        checked++;
        if (L.wheel.st.sync != ECU_SYNC_FULL || L.wheel.st.tooth != (uint8_t)floor(pos)) {
            wrong++;
        }
        const unsigned rev = fmod(a + 60.0 + 720.0, 720.0) >= 360.0 ? 1u : 0u;
        if (L.wheel.st.rev != rev) {
            wrong++;
        }
    }
    CHECK(checked > 1500);
    CHECK(wrong == 0);
}

/* The ECU reads the speed with its own clock: equal with no bias, 0.27 % high with the HSI's. */
static void test_hsi_bias_in_the_ecus_speed(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    OcL2LoopConfig cfg = OC_L2_LOOP_D936LA6;
    cfg.hsi_bias = 0.0;
    oc_l2_loop_init(&L, &cfg, &s);
    run_until(&L, 8000U);
    CHECK_NEAR((double)L.wheel.st.rpm / L.plant.plant.rpm, 1.0, 1e-4);
    CHECK_NEAR(L.plant.plant.rpm, 1500.0, 0.5);

    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    run_until(&L, 8000U);
    CHECK_NEAR((double)L.wheel.st.rpm / L.plant.plant.rpm, 1.0 / (1.0 - 2658e-6), 1e-4);
    CHECK_NEAR((double)L.wheel.st.rpm, 1500.0, 0.5); /* the ECU holds what it reads */
    CHECK(L.plant.plant.rpm < 1497.0);               /* so the plant runs about 4 rpm low */
}

/* An injection reaches the plant capture_delay_steps after it ends, lands on its angle, and fuels the engine. */
static void test_injection_end_to_end(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    OtkCanFrame tx[4];
    uint32_t first_cap_due = 0U, first_cap_end_step = 0U;
    while (L.plant.injections == 0U && L.t_ms < 5000U) {
        (void)oc_l2_loop_step(&L, tx, 4U);
        if (first_cap_due == 0U && L.n_cap > 0U) {
            first_cap_due = L.cap[0].due;
            first_cap_end_step = (uint32_t)((L.cap[0].start + L.cap[0].width) / OC_L2_STEP_TICKS);
        }
    }
    CHECK(L.plant.injections == 1u);
    CHECK(first_cap_due == first_cap_end_step + OC_L2_LOOP_D936LA6.capture_delay_steps);
    CHECK(L.plant.step == first_cap_due + 1u); /* delivered at the start of step `due` */
    run_until(&L, 8000U);
    CHECK(L.plant.misplaced == 0u);
    CHECK(L.last.valid && fabs(L.last.soi_err_deg) < 0.05);
    CHECK(L.first_injection_rev > 1.0 && L.first_injection_rev <= 3.5);
    CHECK(L.captures_lost == 0u && L.plant.late_captures == 0u);
}

/* fault.crank_teeth_lost: the ECU loses sync once, stops and resumes; nothing lands in the wrong cylinder. */
static void test_lost_tooth(void) {
    OcScenario s;
    scenario(&s, 1500.0, 1);
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    run_until(&L, 7990U);
    CHECK(L.wheel.st.sync_losses == 0u);
    const uint32_t seen = L.teeth_seen;
    run_until(&L, 8300U);
    CHECK(L.wheel.st.sync_losses == 1u);
    CHECK(L.teeth_to_drop == 0u);
    run_until(&L, 12000U);
    CHECK(L.wheel.st.sync == ECU_SYNC_FULL);
    CHECK(L.plant.misplaced == 0u);
    CHECK(L.misfires_1s == 0u);
    CHECK(L.teeth_seen > seen);
}

/* Each observation frame carries its value, or a gap, and the ECU's EEC1 gives ecu_rpm. */
static void test_observables(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    L.plant.plant.rpm = 1234.5;
    L.plant.misplaced = 3u;
    L.misfires_1s = 2u;
    L.last.valid = false;
    L.first_injection_seen = false;
    OtkOracleTable table;
    static OcL2Accept acc;
    oc_l2_accept_init(&table, &acc, 0x00u, 0x27u);
    OtkCanFrame f[8];
    const size_t n = oc_l2_observation_frames(&L, f, 8u);
    CHECK(n == 6u);
    OtkOracleValue v[OC_L2_OBS_COUNT];
    for (size_t i = 0; i < OC_L2_OBS_COUNT; i++) {
        v[i] = (OtkOracleValue){ true, -1.0 };
    }
    for (size_t i = 0; i < n; i++) {
        OtkOracleUpdate u[2];
        CHECK(table.decode(table.ctx, &f[i], u, 2u) == 1u);
        v[u[0].observable] = u[0].value;
    }
    CHECK(!v[OC_L2_OBS_PLANT_RPM].gap && v[OC_L2_OBS_PLANT_RPM].value == 1234.5);
    CHECK(!v[OC_L2_OBS_MISPLACED].gap && v[OC_L2_OBS_MISPLACED].value == 3.0);
    CHECK(!v[OC_L2_OBS_MISFIRES_1S].gap && v[OC_L2_OBS_MISFIRES_1S].value == 2.0);
    CHECK(v[OC_L2_OBS_FIRST_INJECTION_REV].gap);
    CHECK(v[OC_L2_OBS_SOI_ERR_DEG].gap);
    CHECK(!v[OC_L2_OBS_FUEL_PCT].gap);

    L.first_injection_seen = true;
    L.first_injection_rev = 2.5;
    L.last.valid = true;
    L.last.soi_err_deg = -0.01;
    (void)oc_l2_observation_frames(&L, f, 8u);
    OtkOracleUpdate u[2];
    CHECK(table.decode(table.ctx, &f[3], u, 2u) == 1u && !u[0].value.gap && u[0].value.value == 2.5);
    CHECK(table.decode(table.ctx, &f[4], u, 2u) == 1u && !u[0].value.gap && u[0].value.value == -0.01);

    /* the ECU's EEC1 */
    const J1939Eec1 m = { .torque_mode = 0u, .engine_speed_valid = true, .engine_speed_rpm = 1501.0f,
                          .controlling_address = 0x27u };
    J1939Frame jf;
    j1939_encode_eec1(&m, 0x00u, &jf);
    OtkCanFrame o;
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 2u && u[0].observable == OC_L2_OBS_ECU_RPM);
    CHECK_NEAR(u[0].value.value, 1501.0, 0.2);
    CHECK(u[1].observable == OC_L2_OBS_SPEED_DEFICIT_RPM && u[1].value.gap); /* no TSC1 yet */
    /* another node's EEC1 */
    j1939_encode_eec1(&m, 0x01u, &jf);
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 0u);

    /* v0.8: the controller's frames and the operator's */
    const J1939Tsc1 t = { .override_mode = J1939_OVERRIDE_SPEED, .requested_speed_valid = true,
                          .requested_speed_rpm = 1700.0f };
    j1939_encode_tsc1(&t, 0x27u, 0x00u, &jf);
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 2u && u[0].observable == OC_L2_OBS_SPEED_REQUEST_RPM);
    CHECK(!u[0].value.gap && fabs(u[0].value.value - 1700.0) < 0.2);
    CHECK(u[1].observable == OC_L2_OBS_SPEED_DEFICIT_RPM && !u[1].value.gap && fabs(u[1].value.value - 199.0) < 0.3);
    j1939_encode_tsc1(&t, 0x27u, 0x01u, &jf); /* to another engine */
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 0u);
    const OcOperator op = { .hoist_demand_valid = true, .hoist_demand_pct = 80.0f };
    oc_encode_operator(&op, OC_ADDR_BENCH, &jf);
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 2u && u[0].observable == OC_L2_OBS_LEVER_PCT);
    CHECK(fabs(u[0].value.value - 80.0) < 0.2 && u[1].observable == OC_L2_OBS_PUMP_EXCESS_PCT);
    CHECK(fabs(u[1].value.value + 80.0) < 0.2);
    const OcPumpCmd pc = { .displacement_valid = true, .displacement_pct = 90.0f };
    oc_encode_pump_cmd(&pc, 0x27u, &jf);
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 2u && u[0].observable == OC_L2_OBS_PUMP_CMD_PCT);
    CHECK(fabs(u[0].value.value - 90.0) < 0.2 && fabs(u[1].value.value - 10.0) < 0.3);
    oc_encode_pump_cmd(&pc, 0x28u, &jf); /* not the controller's */
    oc_frame_to_otk(&jf, &o);
    CHECK(table.decode(table.ctx, &o, u, 2u) == 0u);
    /* the controller in FAULT: its DM1 with the red lamp */
    McCtx mc;
    mc_init_after_watchdog(&mc, &MC_DEFAULT_PARAMS);
    J1939Frame out[4];
    const size_t n_out = mc_step(&mc, 0u, out, 4u);
    int dm1_seen = 0;
    for (size_t i = 0; i < n_out; i++) {
        oc_frame_to_otk(&out[i], &o);
        const size_t k = table.decode(table.ctx, &o, u, 2u);
        if (k == 1u && u[0].observable == OC_L2_OBS_MC_FAULT) {
            dm1_seen = 1;
            CHECK(u[0].value.value == 1.0);
        }
    }
    CHECK(dm1_seen);
}

/* The oracle sees the controller's frames in memory too (oc_l2_loop_monitor()), and not twice. */
static void test_monitor(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    OtkCanFrame tx[4], mon[OC_L2_MONITOR];
    unsigned pump = 0u, op = 0u, tsc1 = 0u, eec1_in_monitor = 0u;
    while (L.t_ms < 1000U) {
        (void)oc_l2_loop_step(&L, tx, 4U);
        const size_t n = oc_l2_loop_monitor(&L, mon, OC_L2_MONITOR);
        for (size_t i = 0; i < n; i++) {
            J1939Frame f;
            OcPumpCmd pc;
            OcOperator o;
            J1939Eec1 e;
            CHECK(oc_frame_from_otk(&mon[i], &f));
            pump += oc_decode_pump_cmd(&f, &pc);
            op += oc_decode_operator(&f, &o);
            tsc1 += j1939_id_pgn(f.id) == J1939_PGN_TSC1;
            eec1_in_monitor += j1939_decode_eec1(&f, &e); /* the step returns it */
        }
    }
    CHECK(pump == 100u && op == 50u && tsc1 == 100u && eec1_in_monitor == 0u);
    /* both external: nothing stays inside the loop */
    oc_l2_loop_init_modes(&M, &OC_L2_LOOP_D936LA6, &s, true, true);
    size_t total = 0u;
    while (M.t_ms < 1000U) {
        (void)oc_l2_loop_step(&M, tx, 4U);
        total += oc_l2_loop_monitor(&M, mon, OC_L2_MONITOR);
    }
    CHECK(total == 0u);
}

/* Same scenario, same run, bit for bit. */
static void test_deterministic(void) {
    OcScenario s;
    scenario(&s, 1500.0, 1);
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    oc_l2_loop_init(&M, &OC_L2_LOOP_D936LA6, &s);
    run_until(&L, 12000U);
    run_until(&M, 12000U);
    CHECK(memcmp(&L.plant, &M.plant, sizeof(L.plant)) == 0);
    /* field by field: EcuWheel has padding, which a struct assignment need not copy */
    const EcuWheelStatus *a = &L.wheel.st, *b = &M.wheel.st;
    CHECK(a->sync == b->sync && a->rpm == b->rpm && a->tooth == b->tooth && a->rev == b->rev);
    CHECK(a->teeth == b->teeth && a->cam_edges == b->cam_edges && a->gaps == b->gaps);
    CHECK(a->sync_losses == b->sync_losses && a->stops == b->stops && a->arms == b->arms);
    CHECK(L.wheel.last_t == M.wheel.last_t && L.wheel.last_dt == M.wheel.last_dt && L.wheel.pos == M.wheel.pos);
    CHECK(L.ecu.fuel_pct == M.ecu.fuel_pct && L.ecu.integrator_pct == M.ecu.integrator_pct);
    CHECK(L.plant.plant.rpm == M.plant.plant.rpm);
}

/* With an external ECU: no edge model; the controller's frames come out of the step; a capture handed
 * in is placed by its own tick; an EEC1 from the bus gives ecu_rpm. */
static void test_external_ecu(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    oc_l2_loop_init_external(&M, &OC_L2_LOOP_D936LA6, &s);
    OtkCanFrame tx[4];
    unsigned tsc1 = 0;
    while (M.t_ms < 2000U) {
        const size_t n = oc_l2_loop_step(&M, tx, 4U);
        for (size_t i = 0; i < n; i++) {
            J1939Frame f;
            CHECK(oc_frame_from_otk(&tx[i], &f));
            tsc1 += j1939_id_pgn(f.id) == J1939_PGN_TSC1;
        }
    }
    CHECK(tsc1 > 100u);                                  /* one every 10 ms from the controller */
    CHECK(M.teeth_seen == 0u && M.wheel.st.teeth == 0u); /* no ECU in memory */
    CHECK(!M.ecu_eec1_seen && M.plant.plant.rpm > 50.0);  /* the starter turns it */
    /* a tick in the last 200 steps (240 degrees or more) at which the plant's angle was some cylinder's
     * TDC - 10 degrees: the start of that cylinder's injection */
    const uint32_t k0 = M.plant.step - 230U;
    double best = 1e9;
    uint64_t at = 0U;
    unsigned cyl = 0U;
    for (uint64_t t = (uint64_t)k0 * OC_L2_STEP_TICKS; t < (uint64_t)(k0 + 200U) * OC_L2_STEP_TICKS; t += 9U) {
        double u = 0.0;
        if (!oc_l2_angle_at(&M.plant, t, &u)) {
            continue;
        }
        for (unsigned c = 1U; c <= 6U; c++) {
            const double e = fabs(fmod(u - (oc_l2_tdc_deg(c) - 10.0) + 1080.0, 720.0) - 360.0);
            if (e < best) {
                best = e;
                at = t;
                cyl = c;
            }
        }
    }
    CHECK(best < 0.01 && cyl >= 1U);
    const uint32_t lag = M.plant.step - (uint32_t)(at / OC_L2_STEP_TICKS);
    CHECK(oc_l2_loop_capture(&M, cyl - 1U, at, 14040U)); /* 520 us, on that cylinder's channel */
    CHECK(M.capture_lag_max == lag);
    (void)oc_l2_loop_step(&M, tx, 4U);
    CHECK(M.plant.injections == 1u && M.plant.misplaced == 0u);
    CHECK(M.last.valid && fabs(M.last.soi_err_deg) < 0.02);
    CHECK(!M.width_measured); /* the commanded width is not known with an external ECU */
    /* an EEC1 from the engine's address */
    const J1939Eec1 e = { .torque_mode = 0, .engine_speed_valid = true, .engine_speed_rpm = 1234.0f,
                          .controlling_address = 0x27 };
    J1939Frame f;
    j1939_encode_eec1(&e, 0x00U, &f);
    OtkCanFrame o;
    oc_frame_to_otk(&f, &o);
    oc_l2_loop_rx(&M, &o);
    CHECK(M.ecu_eec1_seen && fabs(M.ecu_eec1_rpm - 1234.0) < 0.2);
}

/* The controller as another process (v0.8), played here by a controller in the test that gets the loop's
 * frames at once: the loop runs exactly as with the controller in memory, step for step. A hoist step
 * under load, so the pump command matters. */
static McCtx g_mc;
static void test_external_mc_same_as_internal(void) {
    const char *text = "time_s,signal,value\n0.0,key_on,1\n0.0,target_rpm,1500\n0.5,start,1\n3.0,start,0\n"
                       "6.0,hoist_load_bar,250\n7.0,hoist_demand_pct,100\n12.0,end,0\n";
    OcScenario s;
    char err[256];
    CHECK(otk_scenario_parse(text, &OC_SIGNAL_TABLE, &s, err, sizeof(err)));
    oc_l2_loop_init(&L, &OC_L2_LOOP_D936LA6, &s);
    oc_l2_loop_init_modes(&M, &OC_L2_LOOP_D936LA6, &s, false, true);
    mc_init(&g_mc, OC_L2_LOOP_D936LA6.mc);
    OtkCanFrame tx[4];
    unsigned operator_frames = 0u, eec1_frames = 0u;
    int differ = 0;
    while (!oc_l2_loop_done(&L)) {
        const uint32_t now = M.t_ms;
        (void)oc_l2_loop_step(&L, tx, 4U);
        const size_t n = oc_l2_loop_step(&M, tx, 4U);
        for (size_t i = 0; i < n; i++) {
            J1939Frame f;
            CHECK(oc_frame_from_otk(&tx[i], &f));
            OcOperator op;
            J1939Eec1 e;
            operator_frames += oc_decode_operator(&f, &op);
            eec1_frames += j1939_decode_eec1(&f, &e);
            mc_handle_frame(&g_mc, &f, now);
        }
        if ((now % 10U) == 0U) {
            J1939Frame out[4];
            const size_t m = mc_step(&g_mc, now, out, 4U);
            for (size_t i = 0; i < m; i++) {
                OtkCanFrame o;
                oc_frame_to_otk(&out[i], &o);
                oc_l2_loop_rx(&M, &o);
            }
        }
        differ += L.plant.plant.rpm != M.plant.plant.rpm || L.pump_cmd_pct != M.pump_cmd_pct ||
                  L.load_torque_nm != M.load_torque_nm || L.ecu.fuel_pct != M.ecu.fuel_pct ||
                  L.plant.injections != M.plant.injections;
    }
    CHECK(differ == 0);
    CHECK(L.mc.state == g_mc.state && L.mc.pump_cmd_pct == g_mc.pump_cmd_pct && L.mc.state == MC_STATE_RUN);
    CHECK(L.pump_cmd_pct > 50.0 && L.plant.plant.rpm > 1000.0); /* the step did drive the pump */
    CHECK(operator_frames == 600u);                              /* every 20 ms for 12 s, onto the bus */
    CHECK(eec1_frames > 1000u);                                  /* the ECU in memory, onto the bus */
    CHECK(M.mc_frames > 1000u && M.mc.state == MC_STATE_WAIT_ENGINE);         /* the loop's own controller never ran */
}

/* Both external (the board with open-crank-mc on can0): only the operator's frames come out; OC_PUMP_CMD
 * from the bus drives the pump; TSC1 is the board's, not queued for an ECU in memory. */
static void test_external_both(void) {
    OcScenario s;
    scenario(&s, 1500.0, 0);
    oc_l2_loop_init_modes(&M, &OC_L2_LOOP_D936LA6, &s, true, true);
    OtkCanFrame tx[4];
    unsigned operator_frames = 0u, others = 0u;
    while (M.t_ms < 1000U) {
        const size_t n = oc_l2_loop_step(&M, tx, 4U);
        for (size_t i = 0; i < n; i++) {
            J1939Frame f;
            OcOperator op;
            CHECK(oc_frame_from_otk(&tx[i], &f));
            if (oc_decode_operator(&f, &op)) {
                operator_frames++;
            } else {
                others++;
            }
        }
    }
    CHECK(operator_frames == 50u && others == 0u);
    CHECK(M.mc.state == MC_STATE_WAIT_ENGINE && !M.pump_cmd_seen);
    const OcPumpCmd pc = { .displacement_valid = true, .displacement_pct = 40.0f };
    J1939Frame f;
    oc_encode_pump_cmd(&pc, OC_L2_LOOP_D936LA6.mc->source_address, &f);
    OtkCanFrame o;
    oc_frame_to_otk(&f, &o);
    oc_l2_loop_rx(&M, &o);
    CHECK(M.pump_cmd_seen && fabs(M.pump_cmd_pct - 40.0) < 0.1 && M.pump_cmd_ms == M.t_ms && M.mc_frames == 1u);
    const J1939Tsc1 t = { 0 };
    j1939_encode_tsc1(&t, OC_L2_LOOP_D936LA6.mc->source_address, 0x00U, &f);
    oc_frame_to_otk(&f, &o);
    oc_l2_loop_rx(&M, &o);
    CHECK(otk_can_queue_count(&M.to_ecu) == 0u && otk_can_queue_count(&M.to_mc) == 0u && M.mc_frames == 2u);
}

/* v0.9: a machine with a second engine and the crane. The ECU claims engine A's address, the controller
 * finds it by NAME and reaches RUN, engine B starts and idles beside it as Level 1 runs it, and the crane's
 * levers move the boom at their published speed through the controller's spools. */
static void test_machine_crane(void) {
    static OcL2LoopConfig cfg;
    static EcuParams ecu;
    const OcBenchConfig *m = oc_bench_machine("crane");
    CHECK(oc_l2_loop_config_machine(&cfg, &ecu, m));
    CHECK(cfg.machine == m && cfg.ecu == &ecu && ecu.address_claiming && cfg.mc->crane && cfg.mc->address_claiming);
    CHECK(ecu.name == cfg.mc->engine_name);
    static OcL2LoopConfig single;
    CHECK(oc_l2_loop_config_machine(&single, &ecu, oc_bench_machine("single")));
    CHECK(memcmp(&single, &OC_L2_LOOP_D936LA6, sizeof(single)) == 0); /* v0.4's loop */
    CHECK(!oc_l2_loop_config_machine(&single, &ecu, oc_bench_machine("power")));
    static const char text[] = "time_s,signal,value\n0.0,key_on,1\n0.0,engine2.key_on,1\n0.0,target_rpm,800\n"
                               "0.0,crane.hook_t,5\n0.0,crane.reeving,2\n0.5,start,1\n0.5,engine2.start,1\n"
                               "3.0,start,0\n3.0,engine2.start,0\n8.0,crane.luff,50\n16.0,end,0\n";
    static OcScenario s;
    char err[256];
    CHECK(otk_scenario_parse(text, &OC_SIGNAL_TABLE, &s, err, sizeof(err)));
    oc_l2_loop_init(&L, &cfg, &s);
    CHECK(L.has_engine_b && L.has_crane);
    run_until(&L, 8000U);
    CHECK(L.ecu.claim_started && L.ecu.claim_wait_over && !L.ecu.address_lost);
    CHECK(L.mc.state == MC_STATE_RUN && L.mc.engine_sa == 0x00U);
    const double idle_b = L.engine_b.four.ecu_params.low_idle_rpm;
    CHECK(fabs(oc_engine_rpm(&L.engine_b) - idle_b) < 15.0);
    CHECK(oc_engine_address(&L.engine_b) == m->engines[1].address);
    run_until(&L, 16000U);
    const double luff = L.crane.u.crane.state.speed[CRANE_LUFF];
    printf("  L2 crane: luff at 50 %%: %.4f deg/s (published %.4f); engine A %.0f rpm, engine B %.0f rpm\n", luff,
           0.5 * m->crane->luff_full_deg_s, L.plant.plant.rpm, oc_engine_rpm(&L.engine_b));
    CHECK(fabs(luff - 0.5 * m->crane->luff_full_deg_s) < 0.02 * m->crane->luff_full_deg_s);
    CHECK(L.crane_valves_seen && L.crane_spool_pct[1] > 49.0);
    CHECK(L.captures_lost == 0U);
}

int main(void) {
    RUN_TEST(test_edges_at_the_plants_angle);
    RUN_TEST(test_hsi_bias_in_the_ecus_speed);
    RUN_TEST(test_injection_end_to_end);
    RUN_TEST(test_lost_tooth);
    RUN_TEST(test_observables);
    RUN_TEST(test_deterministic);
    RUN_TEST(test_external_ecu);
    RUN_TEST(test_external_mc_same_as_internal);
    RUN_TEST(test_external_both);
    RUN_TEST(test_monitor);
    RUN_TEST(test_machine_crane);
    return check_report();
}
