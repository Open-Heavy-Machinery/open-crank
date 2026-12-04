/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_four_engines.c
 * @brief Machines of up to four engines (v0.7): engines C and D answer to
 *        engine3.* and engine4.*, claim their own addresses, have their own
 *        links (a fault on one leaves the others alone) and their own DM1,
 *        and the trace gains their columns after engine B's.
 */

#include <stdio.h>
#include <string.h>

#include "check.h"
#include <opencrank/j1939_81.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/trace.h>

#define CAP 32U

typedef struct {
    J1939Frame f[CAP];
    size_t n;
} Tx;

static OcBench g_b; /* large: keep it off the stack */
static OcBenchEngine g_engines[OC_BENCH_MAX_ENGINES];
static OcBenchConfig g_cfg;

/* twin's machine with four copies of its engine A, at 0x00 to 0x03, each with
 * its own function instance, so that each NAME is its own. */
static const OcBenchConfig *four(size_t n) {
    const OcBenchConfig *twin = oc_bench_machine("twin");
    CHECK(twin != NULL);
    g_cfg = *twin;
    for (size_t i = 0U; i < n; i++) {
        g_engines[i] = twin->engines[0];
        g_engines[i].address = (uint8_t)i;
        g_engines[i].name.function_instance = (uint8_t)i;
        g_engines[i].drives_pump = i == 0U;
    }
    g_cfg.engines = g_engines;
    g_cfg.n_engines = n;
    return &g_cfg;
}

static void set(OcBench *b, const char *name, double value) {
    OcSignalId id;
    CHECK(oc_signal_from_name(name, &id));
    oc_signals_set(&b->sig, id, value);
}

static void step(OcBench *b, Tx *tx) {
    tx->n = oc_bench_step(b, tx->f, CAP);
}

static size_t count(const Tx *tx, uint32_t pgn, uint8_t src) {
    size_t n = 0U;
    for (size_t i = 0U; i < tx->n; i++) {
        if (j1939_id_pgn(tx->f[i].id) == pgn && j1939_id_source(tx->f[i].id) == src) {
            n++;
        }
    }
    return n;
}

static void key_on_all(OcBench *b) {
    set(b, "key_on", 1.0);
    set(b, "engine2.key_on", 1.0);
    set(b, "engine3.key_on", 1.0);
    set(b, "engine4.key_on", 1.0);
}

/* Each engine claims its own address and sends EEC1 after the 250 ms wait. */
static void test_four_claim(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, four(4U));
    CHECK(b->n_engines == 4U);
    key_on_all(b);
    step(b, &tx);
    for (uint8_t sa = 0U; sa < 4U; sa++) {
        CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, sa) == 1U);
    }
    while (b->t_ms < 10U + OC_BENCH_CLAIM_WAIT_MS) {
        step(b, &tx);
    }
    for (uint8_t sa = 0U; sa < 4U; sa++) {
        CHECK(count(&tx, J1939_PGN_EEC1, sa) == 1U);
        CHECK(oc_bench_engine_address(b, sa) == sa);
    }
}

/* Engine C's signals reach engine C only: its key, its link, its DM1. */
static void test_signals_per_engine(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, four(4U));
    key_on_all(b);
    set(b, "engine3.key_on", 0.0);
    for (int i = 0; i < 40; i++) {
        step(b, &tx);
    }
    CHECK(count(&tx, J1939_PGN_EEC1, 0x02U) == 0U); /* key off: silent */
    CHECK(count(&tx, J1939_PGN_EEC1, 0x03U) == 1U);

    oc_bench_init(b, four(4U));
    key_on_all(b);
    set(b, "fault.link.engine4.drop", 1.0);
    size_t from_c = 0U;
    size_t from_d = 0U;
    for (int i = 0; i < 60; i++) {
        step(b, &tx);
        from_c += count(&tx, J1939_PGN_EEC1, 0x02U);
        from_d += count(&tx, J1939_PGN_EEC1, 0x03U) + count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x03U);
    }
    CHECK(from_c > 0U);
    CHECK(from_d == 0U); /* engine D's link drops everything, engine C's nothing */

    oc_bench_init(b, four(4U));
    key_on_all(b);
    set(b, "engine4.fault.engine_dtc_red", 1.0);
    size_t dm1_d = 0U;
    size_t dm1_c = 0U;
    for (int i = 0; i < 150; i++) {
        step(b, &tx);
        dm1_d += count(&tx, J1939_PGN_DM1, 0x03U);
        dm1_c += count(&tx, J1939_PGN_DM1, 0x02U);
    }
    CHECK(dm1_d > 0U);
    CHECK(b->engine[3].four.dm1_red && !b->engine[2].four.dm1_red);
    CHECK(dm1_c == 0U || !b->engine[2].four.dm1_red); /* engine C may send an empty DM1, never a red one */
}

/* The trace: engine B's columns and mc_engine_sa, then engine C's and D's. */
static void test_trace_columns(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, four(4U));
    key_on_all(b);
    FILE *fp = tmpfile();
    CHECK(fp != NULL);
    OtkTrace t;
    CHECK(oc_trace_open_machine(&t, fp, &g_cfg));
    for (int i = 0; i < 40; i++) {
        step(b, &tx);
        oc_trace_row(&t, b, NULL);
    }
    rewind(fp);
    char header[2048];
    CHECK(fgets(header, sizeof(header), fp) != NULL);
    CHECK(strstr(header, "engine2.oil_kpa,mc_engine_sa,engine3.rpm,") != NULL);
    CHECK(strstr(header, "engine3.oil_kpa,engine4.rpm,engine4.fuel_pct,engine4.ecu_state,engine4.sa,"
                         "engine4.coolant_c,engine4.oil_kpa\n") != NULL);
    char row[2048];
    size_t header_commas = 0U;
    for (const char *c = header; *c != '\0'; c++) {
        header_commas += (*c == ',') ? 1U : 0U;
    }
    while (fgets(row, sizeof(row), fp) != NULL) {
        size_t commas = 0U;
        for (const char *c = row; *c != '\0'; c++) {
            commas += (*c == ',') ? 1U : 0U;
        }
        CHECK(commas == header_commas);
    }
    fclose(fp);

    /* Three engines: engine C's columns, no engine D's. */
    oc_bench_init(b, four(3U));
    fp = tmpfile();
    CHECK(fp != NULL);
    CHECK(oc_trace_open_machine(&t, fp, &g_cfg));
    oc_trace_row(&t, b, NULL);
    rewind(fp);
    CHECK(fgets(header, sizeof(header), fp) != NULL);
    CHECK(strstr(header, "engine3.oil_kpa\n") != NULL && strstr(header, "engine4.") == NULL);
    fclose(fp);
}

int main(void) {
    RUN_TEST(test_four_claim);
    RUN_TEST(test_signals_per_engine);
    RUN_TEST(test_trace_columns);
    return check_report();
}
