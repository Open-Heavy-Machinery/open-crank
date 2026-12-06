/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_crane_msgs.c
 * @brief The crane's messages (v0.9): each half of the codec against the
 *        other, the layout bit by bit, "not available", saturation; and the
 *        bench: only the machine crane sends OC_CRANE_LEVERS and
 *        OC_CRANE_SENSORS, at their periods, and it takes OC_CRANE_VALVES as
 *        the spools, zero once stale.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/crane_bus.h>

static void test_levers_round_trip(void) {
    const OcCraneLevers m = { .valid = { true, true, true, true }, .lever_pct = { 100.0f, -100.0f, 0.0f, -37.25f } };
    J1939Frame f;
    oc_encode_crane_levers(&m, OC_ADDR_BENCH, &f);
    CHECK(f.id == 0x18FF50FCUL && f.dlc == 8U);
    OcCraneLevers d;
    CHECK(oc_decode_crane_levers(&f, &d));
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        CHECK(d.valid[i]);
        CHECK_NEAR(d.lever_pct[i], m.lever_pct[i], 0.005);
    }
    /* raw: (100 + 320) / 0.01 = 42000 = 0xA410, least significant byte first */
    CHECK(f.data[0] == 0x10U && f.data[1] == 0xA4U);
    /* not available */
    f.data[2] = 0xFFU;
    f.data[3] = 0xFFU;
    CHECK(oc_decode_crane_levers(&f, &d) && !d.valid[1] && d.valid[0]);
    /* another PGN is not a lever frame */
    J1939Frame op;
    const OcOperator o = { true, 1000.0f, true, 50.0f, false };
    oc_encode_operator(&o, OC_ADDR_BENCH, &op);
    CHECK(!oc_decode_crane_levers(&op, &d));
}

static void test_valves_round_trip(void) {
    const OcCraneValves m = { .valid = { true, true, true, true }, .spool_pct = { 100.0f, -100.0f, 0.05f, -33.35f },
                              .utilisation_valid = true, .utilisation_pct = 97.5f, .lmb = OC_CRANE_LMB_WARNING };
    J1939Frame f;
    oc_encode_crane_valves(&m, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(f.id == 0x0CFF5127UL);
    OcCraneValves d;
    CHECK(oc_decode_crane_valves(&f, &d));
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        CHECK(d.valid[i]);
        CHECK_NEAR(d.spool_pct[i], m.spool_pct[i], 0.025);
    }
    CHECK(d.utilisation_valid && fabsf(d.utilisation_pct - 97.5f) < 0.01f && d.lmb == OC_CRANE_LMB_WARNING);
    /* the layout: hoist 100 % is raw 4000 = 0xFA0 in bits 0-11; luff -100 % is raw 0 in bits 12-23 */
    CHECK(f.data[0] == 0xA0U && (f.data[1] & 0x0FU) == 0x0FU && (f.data[1] & 0xF0U) == 0x00U && f.data[2] == 0x00U);
    CHECK(f.data[6] == 195U);              /* 97.5 / 0.5 */
    CHECK((f.data[7] & 0x03U) == 1U);      /* warning */
    CHECK((f.data[7] & 0xFCU) == 0xFCU);   /* unused bits are ones */
    /* saturation: beyond 100.75 % saturates, never wraps into "not available" */
    const OcCraneValves big = { .valid = { true, true, true, true }, .spool_pct = { 500.0f, -500.0f, 0.0f, 0.0f },
                                .utilisation_valid = true, .utilisation_pct = 999.0f, .lmb = OC_CRANE_LMB_STOP };
    oc_encode_crane_valves(&big, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(oc_decode_crane_valves(&f, &d) && d.valid[0] && d.valid[1]);
    CHECK_NEAR(d.spool_pct[0], 100.75, 0.001);
    CHECK_NEAR(d.spool_pct[1], -100.0, 0.001);
    CHECK_NEAR(d.utilisation_pct, 125.0, 0.001);
    /* a spool left out is not available */
    const OcCraneValves none = { .valid = { false, true, false, true }, .lmb = OC_CRANE_LMB_NA };
    oc_encode_crane_valves(&none, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(oc_decode_crane_valves(&f, &d) && !d.valid[0] && d.valid[1] && !d.valid[2] && !d.utilisation_valid);
    CHECK(d.lmb == OC_CRANE_LMB_NA);
}

static void test_sensors_round_trip(void) {
    const OcCraneSensors m = { true, 359.99f, true, 81.975f, true, 60.0f, true, 249.9f, true, 280.3f };
    J1939Frame f;
    oc_encode_crane_sensors(&m, OC_ADDR_BENCH, &f);
    CHECK(f.id == 0x18FF52FCUL);
    OcCraneSensors d;
    CHECK(oc_decode_crane_sensors(&f, &d));
    CHECK(d.slew_valid && d.luff_valid && d.boom_valid && d.rope_valid && d.cylinder_valid);
    CHECK_NEAR(d.slew_deg, 359.99, 0.005);
    CHECK_NEAR(d.luff_deg, 81.975, 0.0125);
    CHECK_NEAR(d.boom_m, 60.0, 0.01);
    CHECK_NEAR(d.rope_m, 249.9, 0.05);
    CHECK_NEAR(d.cylinder_bar, 280.3, 0.05);
    /* the luff angle's offset: 1.2° is raw (1.2 + 5) / 0.025 = 248 */
    const OcCraneSensors low = { true, 0.0f, true, 1.2f, true, 12.7f, true, 2.0f, true, 0.0f };
    oc_encode_crane_sensors(&low, OC_ADDR_BENCH, &f);
    CHECK(f.data[2] == 248U && (f.data[3] & 0x0FU) == 0U);
    CHECK(oc_decode_crane_sensors(&f, &d) && fabsf(d.luff_deg - 1.2f) < 0.001f);
    /* a field left out is not available */
    const OcCraneSensors part = { false, 0.0f, true, 45.0f, false, 0.0f, true, 10.0f, false, 0.0f };
    oc_encode_crane_sensors(&part, OC_ADDR_BENCH, &f);
    CHECK(oc_decode_crane_sensors(&f, &d) && !d.slew_valid && d.luff_valid && !d.boom_valid && d.rope_valid &&
          !d.cylinder_valid);
}

/* What one bench step sent, by PGN. */
static size_t count_pgn(const J1939Frame *tx, size_t n, uint32_t pgn) {
    size_t k = 0U;
    for (size_t i = 0U; i < n; i++) {
        if (j1939_id_pgn(tx[i].id) == pgn) {
            k++;
        }
    }
    return k;
}

static void test_bench_sends_only_on_crane(void) {
    static OcBench b;
    J1939Frame tx[OC_BENCH_TX_MAX];
    size_t levers = 0U;
    size_t sensors = 0U;
    oc_bench_init(&b, oc_bench_machine("crane"));
    oc_signals_set(&b.sig, OC_SIG_CRANE_SLEW, -40.0);
    oc_signals_set(&b.sig, OC_SIG_CRANE_POSE_LUFF_DEG, 50.0);
    OcCraneLevers lv;
    OcCraneSensors se;
    memset(&lv, 0, sizeof(lv));
    memset(&se, 0, sizeof(se));
    for (int i = 0; i < 100; i++) { /* one second */
        const size_t n = oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
        levers += count_pgn(tx, n, OC_PGN_CRANE_LEVERS);
        sensors += count_pgn(tx, n, OC_PGN_CRANE_SENSORS);
        for (size_t k = 0U; k < n; k++) {
            (void)oc_decode_crane_levers(&tx[k], &lv);
            (void)oc_decode_crane_sensors(&tx[k], &se);
        }
    }
    CHECK(levers == 50U && sensors == 50U); /* every 20 ms */
    CHECK(lv.valid[3] && fabsf(lv.lever_pct[3] + 40.0f) < 0.01f);
    CHECK(se.luff_valid && fabsf(se.luff_deg - 50.0f) < 0.02f);
    CHECK(se.boom_valid && fabsf(se.boom_m - 12.7f) < 0.02f);
    static const char *const OTHERS[] = { "single", "twin", "mixed", "power", "vessel" };
    for (size_t m = 0U; m < sizeof(OTHERS) / sizeof(OTHERS[0]); m++) {
        oc_bench_init(&b, oc_bench_machine(OTHERS[m]));
        size_t crane = 0U;
        for (int i = 0; i < 100; i++) {
            const size_t n = oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
            crane += count_pgn(tx, n, OC_PGN_CRANE_LEVERS) + count_pgn(tx, n, OC_PGN_CRANE_SENSORS);
        }
        CHECK(crane == 0U);
    }
}

static void test_bench_takes_valves(void) {
    static OcBench b;
    J1939Frame tx[OC_BENCH_TX_MAX];
    oc_bench_init(&b, oc_bench_machine("crane"));
    const OcCraneValves v = { .valid = { true, false, true, true }, .spool_pct = { 50.0f, 0.0f, -20.0f, 75.5f },
                              .utilisation_valid = true, .utilisation_pct = 10.0f, .lmb = OC_CRANE_LMB_NORMAL };
    J1939Frame f;
    oc_encode_crane_valves(&v, OC_ADDR_MACHINE_CTRL, &f);
    oc_bench_rx(&b, &f);
    (void)oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
    const OcLoadCrane *c = oc_bench_crane(&b);
    CHECK_NEAR(c->spool[0], 0.50, 1e-6);
    CHECK_NEAR(c->spool[1], 0.0, 0.0); /* not available counts as zero */
    CHECK_NEAR(c->spool[2], -0.20, 1e-6);
    CHECK_NEAR(c->spool[3], 0.755, 1e-6);
    /* stale after pump_cmd_timeout_ms (200 ms): zero */
    for (int i = 0; i < 20; i++) {
        (void)oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
    }
    CHECK_NEAR(c->spool[0], 0.50, 1e-6);
    (void)oc_bench_step(&b, tx, OC_BENCH_TX_MAX);
    CHECK_NEAR(c->spool[0], 0.0, 0.0);
    CHECK_NEAR(c->spool[3], 0.0, 0.0);
}

int main(void) {
    RUN_TEST(test_levers_round_trip);
    RUN_TEST(test_valves_round_trip);
    RUN_TEST(test_sensors_round_trip);
    RUN_TEST(test_bench_sends_only_on_crane);
    RUN_TEST(test_bench_takes_valves);
    return check_report();
}
