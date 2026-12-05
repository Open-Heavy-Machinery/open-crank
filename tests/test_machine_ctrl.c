/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_machine_ctrl.c
 * @brief Machine-controller core against a scripted engine: state machine,
 *        timeouts, slew limit, override confirmation, outputs.
 */

#include <string.h>
#include <stdint.h>

#include "check.h"
#include <opencrank/j1939_diag.h>
#include <opencrank/j1939_diag_tx.h>
#include <opencrank/machine_ctrl.h>

static const McParams *const P = &MC_DEFAULT_PARAMS;

/* A scripted engine and operator around the controller. */
typedef struct {
    McCtx mc;
    uint32_t now_ms;
    float engine_rpm;
    bool engine_sends;         /* EEC1 on the bus */
    bool engine_speed_na;      /* EEC1 sent, speed "not available" */
    bool engine_honours;       /* reports the controller in SPN 1483 when asked */
    bool engine_follows;       /* its speed is the last TSC1's request (an ideal governor; v0.8's anti-stall sees no deficit) */
    bool operator_sends;
    float target_rpm;
    float hoist_pct;
    bool reset_pressed;
    J1939Tsc1 tsc1;            /* last TSC1 sent by the controller */
    OcPumpCmd pump;            /* last pump command */
    uint32_t tsc1_count;
    J1939Dm1 dm1;              /* last DM1 sent by the controller */
    uint32_t dm1_count;
    uint32_t dm1_ms;           /* when it was sent */
} Harness;

static void h_init(Harness *h, uint32_t start_ms) {
    mc_init(&h->mc, P);
    h->now_ms = start_ms;
    h->engine_rpm = 0.0f;
    h->engine_sends = true;
    h->engine_speed_na = false;
    h->engine_honours = true;
    h->engine_follows = false;
    h->operator_sends = true;
    h->target_rpm = 1500.0f;
    h->hoist_pct = 0.0f;
    h->reset_pressed = false;
    h->tsc1_count = 0U;
    h->tsc1.override_mode = J1939_OVERRIDE_DISABLED;
    memset(&h->dm1, 0, sizeof(h->dm1));
    h->dm1_count = 0U;
    h->dm1_ms = 0U;
}

static void h_tick(Harness *h) {
    J1939Frame f;
    if (h->engine_sends) {
        const bool in_control = h->engine_honours && h->tsc1.override_mode == J1939_OVERRIDE_SPEED;
        if (h->engine_follows && in_control) {
            h->engine_rpm = h->tsc1.requested_speed_rpm;
        }
        const J1939Eec1 e = { 0, true, 10.0f, true, 10.0f, !h->engine_speed_na, h->engine_rpm,
                              in_control ? P->source_address : J1939_ADDR_ENGINE_1 };
        j1939_encode_eec1(&e, J1939_ADDR_ENGINE_1, &f);
        mc_handle_frame(&h->mc, &f, h->now_ms);
    }
    if (h->operator_sends) {
        const OcOperator op = { true, h->target_rpm, true, h->hoist_pct, h->reset_pressed };
        oc_encode_operator(&op, OC_ADDR_BENCH, &f);
        mc_handle_frame(&h->mc, &f, h->now_ms);
    }

    J1939Frame out[4];
    const size_t n = mc_step(&h->mc, h->now_ms, out, 4);
    for (size_t i = 0; i < n; i++) {
        if (j1939_decode_tsc1(&out[i], &h->tsc1)) {
            h->tsc1_count++;
            CHECK(out[i].id == 0x0C000027UL);
        }
        (void)oc_decode_pump_cmd(&out[i], &h->pump);
        if (j1939_id_pgn(out[i].id) == J1939_PGN_DM1) {
            CHECK(out[i].id == 0x18FECA27UL); /* priority 6, from 0x27 */
            CHECK(out[i].dlc == 8U);
            CHECK(j1939_decode_dm1(out[i].data, 8U, &h->dm1));
            h->dm1_count++;
            h->dm1_ms = h->now_ms;
        }
    }
    h->now_ms += 10U;
}

static void h_run(Harness *h, uint32_t ms) {
    for (uint32_t t = 0; t < ms; t += 10U) {
        h_tick(h);
    }
}

/* Engine at idle; ticks until the controller has just entered RUN. */
static void h_to_run(Harness *h) {
    h->engine_rpm = 750.0f;
    for (int i = 0; i < 200 && h->mc.state != MC_STATE_RUN; i++) {
        h_tick(h);
    }
    CHECK(h->mc.state == MC_STATE_RUN);
}

/* SR-1 */
static void test_waits_for_engine(void) {
    Harness h;
    h_init(&h, 0U);
    h_run(&h, 2000U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
    CHECK(h.tsc1_count == 200U); /* sends every period */
    CHECK(h.tsc1.override_mode == J1939_OVERRIDE_DISABLED);
    CHECK(!h.tsc1.requested_speed_valid);
    CHECK(h.pump.displacement_valid && h.pump.displacement_pct == 0.0f);
}

/* SR-1 */
static void test_run_after_confirmation(void) {
    Harness h;
    h_init(&h, 0U);
    h.engine_rpm = 750.0f;
    h_run(&h, P->run_confirm_ms - 100U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
    h_run(&h, 200U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK(h.tsc1.override_mode == J1939_OVERRIDE_SPEED);

    /* A flicker below running speed restarts the confirmation. */
    Harness g;
    h_init(&g, 0U);
    g.engine_rpm = 750.0f;
    h_run(&g, 300U);
    g.engine_rpm = 500.0f;
    h_run(&g, 20U);
    g.engine_rpm = 750.0f;
    h_run(&g, 300U);
    CHECK(g.mc.state == MC_STATE_WAIT_ENGINE);
}

static void test_request_is_slew_limited(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    const float start = h.mc.requested_rpm;
    CHECK_NEAR(start, 750.0, 10.0);
    h_run(&h, 1000U);
    CHECK_NEAR(h.mc.requested_rpm, start + P->slew_rpm_per_s * 1.0f, 10.0);
    CHECK_NEAR(h.tsc1.requested_speed_rpm, h.mc.requested_rpm, 0.125);
    h_run(&h, 1000U);
    CHECK_NEAR(h.mc.requested_rpm, 1500.0, 0.01);
}

/* SR-2 */
static void test_request_clamped(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.target_rpm = 5000.0f;
    h_run(&h, 5000U);
    CHECK_NEAR(h.mc.requested_rpm, P->request_max_rpm, 0.01);
    h.target_rpm = 100.0f;
    h_run(&h, 5000U);
    CHECK_NEAR(h.mc.requested_rpm, P->request_min_rpm, 0.01);
}

/* SR-3 */
static void test_hoist_only_in_run(void) {
    Harness h;
    h_init(&h, 0U);
    h.hoist_pct = 60.0f;
    h_run(&h, 200U);
    CHECK(h.pump.displacement_pct == 0.0f);
    h_to_run(&h);
    h.engine_follows = true;
    h_run(&h, 1300U); /* 60 % at the 50 %/s ramp (v0.8) */
    CHECK_NEAR(h.pump.displacement_pct, 60.0, 0.4);
    h.engine_sends = false;
    h_run(&h, 500U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.pump.displacement_pct == 0.0f);
}

/* SR-4 */
static void test_engine_status_timeout(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.engine_sends = false;
    h_run(&h, P->eec1_timeout_ms - 50U);
    CHECK(h.mc.state == MC_STATE_RUN);
    h_run(&h, 100U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.mc.fault == MC_FAULT_ENGINE_STATUS_LOST);
    CHECK(h.tsc1.override_mode == J1939_OVERRIDE_DISABLED);

    /* Speed "not available" is no status either. */
    Harness g;
    h_init(&g, 0U);
    h_to_run(&g);
    g.engine_speed_na = true;
    h_run(&g, P->eec1_timeout_ms + 50U);
    CHECK(g.mc.fault == MC_FAULT_ENGINE_STATUS_LOST);
}

/* SR-6 */
static void test_overspeed_and_stall(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.engine_rpm = P->overspeed_rpm + 50.0f;
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.mc.fault == MC_FAULT_OVERSPEED);

    Harness s;
    h_init(&s, 0U);
    h_to_run(&s);
    s.engine_rpm = P->stall_rpm - 50.0f;
    h_run(&s, 20U);
    CHECK(s.mc.fault == MC_FAULT_STALL);
}

/* SR-5 */
static void test_override_must_be_honoured(void) {
    Harness h;
    h_init(&h, 0U);
    h.engine_honours = false;
    h.engine_rpm = 750.0f;
    h_run(&h, P->run_confirm_ms + 20U);
    CHECK(h.mc.state == MC_STATE_RUN);
    h_run(&h, P->override_confirm_ms - 50U);
    CHECK(h.mc.state == MC_STATE_RUN);
    h_run(&h, 100U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.mc.fault == MC_FAULT_OVERRIDE_REJECTED);
}

/* SR-11 */
/* After a watchdog restart the controller starts in FAULT, in the safe
 * state, and only a new press of the fault reset lets it take control again. */
static void test_starts_in_fault_after_watchdog(void) {
    Harness h;
    h_init(&h, 0U);
    mc_init_after_watchdog(&h.mc, P);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.mc.fault == MC_FAULT_WATCHDOG_RESET);

    h.engine_rpm = 1500.0f; /* the engine is still running */
    h.hoist_pct = 60.0f;
    h.reset_pressed = true; /* held through the restart: not a new press */
    h_run(&h, 2000U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    CHECK(h.tsc1.override_mode == J1939_OVERRIDE_DISABLED);
    CHECK(h.pump.displacement_valid && h.pump.displacement_pct == 0.0f);

    h.reset_pressed = false;
    h_run(&h, 100U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    h.reset_pressed = true; /* a new press */
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
    h_run(&h, P->run_confirm_ms + 50U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK(strcmp(mc_fault_name(MC_FAULT_WATCHDOG_RESET), "watchdog reset") == 0);
}

/* The engine's DM1 with these lamps (and one code each), in one frame, or as
 * a BAM when both are on, delivered at the harness's current time. */
static void h_dm1(Harness *h, bool red, bool amber) {
    J1939Dm1 m = { 0 };
    m.red_stop = red ? J1939_LAMP_ON : J1939_LAMP_OFF;
    m.amber_warning = amber ? J1939_LAMP_ON : J1939_LAMP_OFF;
    if (red) {
        m.dtc[m.n_dtc++] = (J1939Dtc){ 100U, 1U, 1U };
    }
    if (amber) {
        m.dtc[m.n_dtc++] = (J1939Dtc){ 110U, 16U, 1U };
    }
    uint8_t d[J1939_DM1_MAX_LEN];
    const size_t len = j1939_encode_dm1(&m, d, sizeof(d));
    J1939Frame fr[J1939_TP_MAX_PACKETS + 1U];
    if (len == 8U) {
        fr[0].id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, J1939_ADDR_ENGINE_1);
        fr[0].dlc = 8U;
        memcpy(fr[0].data, d, 8);
        mc_handle_frame(&h->mc, &fr[0], h->now_ms);
        return;
    }
    const size_t n = j1939_bam_encode(J1939_PGN_DM1, d, len, J1939_ADDR_ENGINE_1, fr, J1939_TP_MAX_PACKETS + 1U);
    for (size_t i = 0U; i < n; i++) {
        mc_handle_frame(&h->mc, &fr[i], h->now_ms);
        if (i + 1U < n) {
            h_run(h, J1939_TP_BAM_GAP_MS);
        }
    }
}

/* SR-12 */
static void test_red_stop_lamp(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.hoist_pct = 50.0f;
    h_run(&h, 100U);
    h_dm1(&h, true, false);
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_FAULT && h.mc.fault == MC_FAULT_ENGINE_RED_STOP);
    CHECK(h.tsc1.override_mode == J1939_OVERRIDE_DISABLED && h.pump.displacement_pct == 0.0f);

    /* A fault reset while the lamp is still on: no RUN. */
    h.reset_pressed = true;
    h_run(&h, 20U);
    h.reset_pressed = false;
    h_run(&h, 2000U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
    h_dm1(&h, false, false);
    h_run(&h, P->run_confirm_ms + 50U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK(strcmp(mc_fault_name(MC_FAULT_ENGINE_RED_STOP), "engine red stop lamp") == 0);
}

/* SR-12: two codes, so a BAM; the red lamp in it still faults. */
static void test_red_stop_lamp_over_bam(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h_dm1(&h, true, true);
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_FAULT && h.mc.fault == MC_FAULT_ENGINE_RED_STOP);
    CHECK(h.mc.engine_amber);
}

/* SR-13: limp-home, reached and left smoothly, and never a fault. */
static void test_limp_home(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.engine_follows = true;
    h.hoist_pct = 85.0f;
    h_run(&h, 3000U); /* at 1500 rpm, pump 85 % */
    CHECK_NEAR(h.mc.requested_rpm, 1500.0, 0.01);
    CHECK_NEAR(h.pump.displacement_pct, 85.0, 0.4);

    h_dm1(&h, false, true);
    float last_rpm = h.mc.requested_rpm;
    float last_pump = h.pump.displacement_pct;
    for (int i = 0; i < 100; i++) { /* 1 s, step by step */
        h_run(&h, 10U);
        /* smooth: at most 500 rpm/s and 100 %/s (+ one bit of OC_PUMP_CMD) per 10 ms */
        CHECK(last_rpm - h.mc.requested_rpm <= 5.0f + 0.01f);
        CHECK(last_pump - h.pump.displacement_pct <= 1.0f + 0.4f);
        last_rpm = h.mc.requested_rpm;
        last_pump = h.pump.displacement_pct;
    }
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK_NEAR(h.mc.requested_rpm, P->limp_rpm, 0.01);
    CHECK_NEAR(h.pump.displacement_pct, P->limp_pump_pct, 0.4);

    /* Releasing the lever is not slowed by the limit (SR-8). */
    h.hoist_pct = 0.0f;
    h_run(&h, 20U);
    CHECK(h.pump.displacement_pct == 0.0f);
    h.hoist_pct = 85.0f;
    h_run(&h, 20U);
    CHECK(h.pump.displacement_pct > 0.0f && h.pump.displacement_pct < 2.0f); /* the 50 %/s ramp (v0.8) */
    h_run(&h, 1100U);
    CHECK_NEAR(h.pump.displacement_pct, P->limp_pump_pct, 0.4);

    /* The lamp goes off: back to the operator's values, ramped, on its own. */
    h_dm1(&h, false, false);
    h_run(&h, 100U);
    CHECK(h.pump.displacement_pct < 62.0f); /* +10 % per 100 ms, not a step */
    h_run(&h, 1500U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK_NEAR(h.mc.requested_rpm, 1500.0, 0.01);
    CHECK_NEAR(h.pump.displacement_pct, 85.0, 0.4);
}

/* SR-14 */
static void test_own_dm1(void) {
    Harness h;
    h_init(&h, 0U);
    h_tick(&h);
    CHECK(h.dm1_count == 1U && h.dm1_ms == 0U); /* the first one with the first step */
    CHECK(h.dm1.red_stop == J1939_LAMP_OFF && h.dm1.amber_warning == J1939_LAMP_OFF);
    CHECK(h.dm1.mil == J1939_LAMP_OFF && h.dm1.protect == J1939_LAMP_OFF && h.dm1.n_dtc == 0U);
    h_run(&h, 990U);
    CHECK(h.dm1_count == 1U);
    h_tick(&h);
    CHECK(h.dm1_count == 2U && h.dm1_ms == 1000U); /* then every 1000 ms */

    /* In FAULT: red stop lamp and one DTC, SPN 520192 + the fault number, FMI 31. */
    h_to_run(&h);
    h.engine_rpm = 2400.0f;
    h_tick(&h);
    CHECK(h.mc.state == MC_STATE_FAULT && h.mc.fault == MC_FAULT_OVERSPEED);
    const uint32_t before = h.dm1_count;
    h_run(&h, 1000U);
    CHECK(h.dm1_count == before + 1U); /* periodic only: no extra DM1 on the change */
    CHECK(h.dm1.red_stop == J1939_LAMP_ON && h.dm1.amber_warning == J1939_LAMP_OFF);
    CHECK(h.dm1.n_dtc == 1U && h.dm1.dtc[0].spn == 520194U && h.dm1.dtc[0].fmi == 31U && h.dm1.dtc[0].oc == 1U);

    /* After the fault reset: no lamp, no DTC. */
    h.engine_rpm = 750.0f;
    h.reset_pressed = true;
    h_tick(&h);
    h.reset_pressed = false;
    h_run(&h, 1000U);
    CHECK(h.mc.state != MC_STATE_FAULT);
    CHECK(h.dm1.red_stop == J1939_LAMP_OFF && h.dm1.n_dtc == 0U);

    /* A watchdog restart reports its own fault (5: SPN 520197). */
    Harness w;
    h_init(&w, 0U);
    mc_init_after_watchdog(&w.mc, P);
    h_tick(&w);
    CHECK(w.dm1.red_stop == J1939_LAMP_ON && w.dm1.n_dtc == 1U && w.dm1.dtc[0].spn == 520197U);

    /* Three frames at most; with room for two the DM1 waits, nothing else is lost. */
    McCtx c;
    J1939Frame out[4];
    mc_init(&c, P);
    CHECK(mc_step(&c, 0U, out, 4U) == 3U);
    mc_init(&c, P);
    CHECK(mc_step(&c, 0U, out, 2U) == 2U);
    CHECK(mc_step(&c, 10U, out, 3U) == 3U && j1939_id_pgn(out[2].id) == J1939_PGN_DM1);
}

/* SR-7 */
static void test_reset_on_press_only(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    h.engine_sends = false;
    h_run(&h, 500U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    h.engine_sends = true;
    h_run(&h, 500U);
    CHECK(h.mc.state == MC_STATE_FAULT); /* no automatic recovery */

    h.reset_pressed = true;
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
    CHECK(h.mc.fault == MC_FAULT_NONE);
    h_run(&h, 1000U); /* button still held */
    CHECK(h.mc.state == MC_STATE_RUN);

    /* Holding the button does not clear a new fault: it needs a new press. */
    h.engine_sends = false;
    h_run(&h, 500U);
    CHECK(h.mc.state == MC_STATE_FAULT);
    h.engine_sends = true;
    h_run(&h, 500U);
    CHECK(h.mc.state == MC_STATE_FAULT);

    mc_clear_fault(&h.mc);
    h_run(&h, 20U);
    CHECK(h.mc.state == MC_STATE_WAIT_ENGINE);
}

static void test_operator_timeout(void) {
    Harness h;
    h_init(&h, 0U);
    h.hoist_pct = 80.0f;
    h_to_run(&h);
    h_run(&h, 3000U);
    CHECK_NEAR(h.mc.requested_rpm, 1500.0, 0.01);
    h.operator_sends = false;
    h_run(&h, 3000U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK_NEAR(h.mc.requested_rpm, P->request_min_rpm, 0.01);
    CHECK(h.pump.displacement_pct == 0.0f);
}

static void test_time_wraps(void) {
    Harness h;
    h_init(&h, UINT32_MAX - 700U);
    h_to_run(&h); /* crosses the wrap */
    h_run(&h, 1000U);
    CHECK(h.mc.state == MC_STATE_RUN);
    CHECK_NEAR(h.mc.requested_rpm, 1250.0, 15.0);
    h.engine_sends = false;
    h_run(&h, 300U);
    CHECK(h.mc.fault == MC_FAULT_ENGINE_STATUS_LOST);
}

/* ---- v0.8: anti-stall, power cap, ramp, work speed ------------------------------------------ */

/* Brings the controller to RUN at 1500 rpm with the lever at @p lever, the engine following, the
 * pump at the lever after its ramp. */
static void h_working(Harness *h, float lever) {
    h_init(h, 0U);
    h_to_run(h);
    h->engine_follows = true;
    h->hoist_pct = lever;
    h_run(h, 4000U);
    CHECK_NEAR(h->mc.requested_rpm, 1500.0, 0.01);
    CHECK_NEAR(h->pump.displacement_pct, lever, 0.4);
}

/* SR-36 */
/* A deficit above as_on_rpm lowers the pump to the floor at as_down; within the hysteresis it
 * stays; below as_off_rpm it recovers at as_up, back to the lever. */
static void test_anti_stall(void) {
    Harness h;
    h_working(&h, 100.0f);
    CHECK(!h.mc.as_engaged);
    h.engine_follows = false;
    h.engine_rpm = 1500.0f - P->as_on_rpm + 1.0f; /* just inside the hysteresis: not engaged */
    h_run(&h, 200U);
    CHECK(!h.mc.as_engaged);
    CHECK_NEAR(h.pump.displacement_pct, 100.0, 0.4);
    h.engine_rpm = 1500.0f - P->as_on_rpm - 10.0f;
    h_run(&h, 20U); /* the first step sees the deficit, the next one sends a lower command */
    CHECK(h.mc.as_engaged);
    CHECK(h.pump.displacement_pct < 100.0f);
    h_run(&h, 80U); /* 100 ms in: down by as_down * 0.1 */
    CHECK_NEAR(h.pump.displacement_pct, 100.0 - P->as_down_pct_per_s * 0.1, 3.5);
    h_run(&h, 400U);
    CHECK_NEAR(h.pump.displacement_pct, P->as_floor_pct, 0.4);
    h.engine_rpm = 1500.0f - (P->as_on_rpm + P->as_off_rpm) / 2.0f; /* within the hysteresis */
    h_run(&h, 1000U);
    CHECK(h.mc.as_engaged);
    CHECK_NEAR(h.pump.displacement_pct, P->as_floor_pct, 0.4);
    h.engine_rpm = 1500.0f - P->as_off_rpm + 10.0f; /* released */
    h_run(&h, 1000U);
    CHECK(!h.mc.as_engaged);
    CHECK_NEAR(h.pump.displacement_pct, P->as_floor_pct + P->as_up_pct_per_s * 1.0, 0.8);
    h_run(&h, 4000U);
    CHECK_NEAR(h.pump.displacement_pct, 100.0, 0.4);
    CHECK(h.mc.state == MC_STATE_RUN);
}

/* Anti-stall unloads a pump: with the pump at 0 a deficit (a speed raise) does not engage it. */
static void test_anti_stall_needs_a_pump(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h); /* the engine at 750 while the request climbs to 1500: a deficit of up to 750 rpm */
    h_run(&h, 2000U);
    CHECK(h.mc.requested_rpm - h.engine_rpm > P->as_on_rpm);
    CHECK(!h.mc.as_engaged);
    CHECK_NEAR(h.mc.as_limit_pct, 100.0, 0.01);
}

/* The power cap (WO 2013/007120): with the reference pump and engine it never binds from 600 rpm up;
 * with a pump that can absorb more than the engine gives, it does (F-93: a test where it acts). */
static void test_power_cap(void) {
    Harness h;
    for (float rpm = 600.0f; rpm <= 2300.0f; rpm += 50.0f) {
        h_working(&h, 0.0f);
        h.engine_follows = false;
        h.engine_rpm = rpm;
        h_run(&h, 20U);
        CHECK(h.mc.power_cap_pct >= 100.0f);
    }
    static McParams big;
    big = MC_DEFAULT_PARAMS;
    big.pump_full_torque_nm = 1900.0f; /* at 1500 rpm the engine gives 1408 Nm: 74.1 % */
    h_init(&h, 0U);
    h.mc.p = &big;
    h_to_run(&h);
    h.engine_follows = true;
    h.hoist_pct = 100.0f;
    h_run(&h, 4000U);
    CHECK_NEAR(h.mc.power_cap_pct, 100.0 * 1408.0 / 1900.0, 0.1);
    CHECK_NEAR(h.pump.displacement_pct, 100.0 * 1408.0 / 1900.0, 0.4);
    CHECK(!h.mc.as_engaged);
    big.pump_full_torque_nm = 1900.0f;
    h.engine_follows = false;
    h.engine_rpm = 2200.0f; /* beyond the last point: flat, 1090 Nm */
    h_run(&h, 20U);
    CHECK_NEAR(h.mc.power_cap_pct, 100.0 * 1090.0 / 1900.0, 0.1);
    h.engine_rpm = 500.0f; /* below the first: 950 Nm */
    h_run(&h, 20U);
    CHECK_NEAR(h.mc.power_cap_pct, 100.0 * 950.0 / 1900.0, 0.1);
    h.engine_rpm = 1000.0f; /* on a point */
    h_run(&h, 20U);
    CHECK_NEAR(h.mc.power_cap_pct, 100.0 * 1280.0 / 1900.0, 0.1);
}

/* SR-36 */
/* The pump command rises at pump_rate_pct_per_s and falls at once. */
static void test_pump_ramp(void) {
    Harness h;
    h_working(&h, 0.0f);
    h.hoist_pct = 100.0f;
    float last = 0.0f;
    for (int i = 0; i < 100; i++) { /* 1 s */
        h_run(&h, 10U);
        CHECK(h.pump.displacement_pct - last <= P->pump_rate_pct_per_s * 0.01f + 0.4f);
        last = h.pump.displacement_pct;
    }
    CHECK_NEAR(h.pump.displacement_pct, P->pump_rate_pct_per_s * 1.0, 1.0);
    h_run(&h, 2000U);
    CHECK_NEAR(h.pump.displacement_pct, 100.0, 0.4);
    h.hoist_pct = 10.0f;
    h_run(&h, 20U);
    CHECK_NEAR(h.pump.displacement_pct, 10.0, 0.4);
}

/* SR-37 */
/* The pump command never exceeds the lever, whatever the speed does. */
static void test_pump_never_above_lever(void) {
    Harness h;
    h_init(&h, 0U);
    h_to_run(&h);
    uint32_t seed = 12345U;
    int above = 0;
    for (int i = 0; i < 3000; i++) { /* 30 s */
        seed = seed * 1103515245U + 12345U;
        if ((i % 50) == 0) {
            h.hoist_pct = (float)((seed >> 16) % 101U);
        }
        h.engine_rpm = h.mc.requested_rpm - (float)((seed >> 8) % 300U);
        h_tick(&h);
        above += h.pump.displacement_pct > h.hoist_pct + 0.4f;
    }
    CHECK(above == 0);
    CHECK(h.mc.state == MC_STATE_RUN);
}

/* SR-36 */
/* Work speed: while the lever asks for flow, at least work_rpm; back to the operator's when released. */
static void test_work_speed(void) {
    Harness h;
    h_init(&h, 0U);
    h.target_rpm = 750.0f;
    h_to_run(&h);
    h.engine_follows = true;
    h_run(&h, 1000U);
    CHECK_NEAR(h.mc.requested_rpm, 750.0, 0.01);
    h.hoist_pct = 50.0f;
    h_run(&h, 1000U);
    CHECK_NEAR(h.mc.target_rpm, P->work_rpm, 0.01);
    CHECK_NEAR(h.mc.requested_rpm, P->work_rpm, 0.01);
    h.hoist_pct = 0.0f;
    h_run(&h, 1000U);
    CHECK_NEAR(h.mc.requested_rpm, 750.0, 0.01);
    h.target_rpm = 1800.0f; /* above work_rpm: the operator's */
    h.hoist_pct = 50.0f;
    h_run(&h, 3000U);
    CHECK_NEAR(h.mc.requested_rpm, 1800.0, 0.01);
}

int main(void) {
    RUN_TEST(test_waits_for_engine);
    RUN_TEST(test_run_after_confirmation);
    RUN_TEST(test_request_is_slew_limited);
    RUN_TEST(test_request_clamped);
    RUN_TEST(test_hoist_only_in_run);
    RUN_TEST(test_engine_status_timeout);
    RUN_TEST(test_overspeed_and_stall);
    RUN_TEST(test_override_must_be_honoured);
    RUN_TEST(test_reset_on_press_only);
    RUN_TEST(test_red_stop_lamp);
    RUN_TEST(test_red_stop_lamp_over_bam);
    RUN_TEST(test_limp_home);
    RUN_TEST(test_starts_in_fault_after_watchdog);
    RUN_TEST(test_operator_timeout);
    RUN_TEST(test_time_wraps);
    RUN_TEST(test_own_dm1);
    RUN_TEST(test_anti_stall);
    RUN_TEST(test_anti_stall_needs_a_pump);
    RUN_TEST(test_power_cap);
    RUN_TEST(test_pump_ramp);
    RUN_TEST(test_pump_never_above_lever);
    RUN_TEST(test_work_speed);
    return check_report();
}
