/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_two_engines.c
 * @brief Two engines on one machine (v0.5): the simulated engines' J1939-81
 *        claims (the 250 ms wait, a conflict, a Request, a claim from
 *        elsewhere, key-off), a machine without claiming, and engine B's
 *        independence: it keeps idling while engine A fails
 *        (scenarios/twin/engine_a_faults.csv, scenarios/mixed/engine_a_faults.csv).
 *        And the controller's side on the bench: its NAMEs against the
 *        profiles, the bench's claim of 0x27 (test.mc_address_claim), engine
 *        B taking 0x00 (twin_conflict_b_wins) and the controller losing 0x27.
 */

#include <stdio.h>
#include <string.h>

#include "check.h"
#include <opencrank/j1939_81.h>
#include <opencrank/runtime/loop.h>

#define CAP 32U

typedef struct {
    J1939Frame f[CAP];
    size_t n;
} Tx;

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

static const OcBenchConfig *machine(const char *name) {
    const OcBenchConfig *c = oc_bench_machine(name);
    CHECK(c != NULL);
    return c;
}

static OcBench g_b; /* large: keep it off the stack */

static void key_on_both(OcBench *b) {
    b->sig.key_on = true;
    b->sig.engine[1].key_on = true;
}

/* At key-on each engine claims its address, and sends nothing else for 250 ms. */
static void test_claim_and_wait(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("twin"));
    key_on_both(b);
    step(b, &tx); /* t = 10 ms */
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x01U) == 1U);
    uint64_t name = 0U;
    uint8_t src = 0U;
    for (size_t i = 0U; i < tx.n; i++) {
        if (j1939_decode_address_claimed(&tx.f[i], &name, &src) && src == 0x01U) {
            J1939Name n;
            j1939_name_unpack(name, &n);
            CHECK(n.function == J1939_FUNC_ENGINE && n.function_instance == 1U);
            CHECK(n.industry_group == J1939_IG_CONSTRUCTION);
        }
    }
    uint32_t first_eec1_ms = 0U;
    while (b->t_ms < 1000U && first_eec1_ms == 0U) {
        step(b, &tx);
        CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 0U); /* claimed once */
        if (count(&tx, J1939_PGN_EEC1, 0x00U) > 0U) {
            first_eec1_ms = b->t_ms;
            CHECK(count(&tx, J1939_PGN_EEC1, 0x01U) == 1U);
        }
    }
    CHECK(first_eec1_ms == 10U + OC_BENCH_CLAIM_WAIT_MS);
    CHECK(oc_bench_engine_address(b, 0U) == 0x00U && oc_bench_engine_address(b, 1U) == 0x01U);
}

/* Both prefer 0x00: engine A's lower NAME wins. Engine B sends Cannot Claim
 * once and is silent until key-off; engine A claims again. */
static void test_conflict_a_wins(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("twin_conflict_a_wins"));
    key_on_both(b);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 2U);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U); /* A again */
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, J1939_ADDR_NULL) == 1U); /* B: Cannot Claim */
    CHECK(b->engine[1].four.claim == OC_CLAIM_LOST && b->engine[0].four.claim == OC_CLAIM_WAITING);
    size_t from_b = 0U;
    for (int i = 0; i < 300; i++) {
        step(b, &tx);
        for (size_t k = 0U; k < tx.n; k++) {
            from_b += (tx.f[k].id & 0xFFU) == J1939_ADDR_NULL ? 1U : 0U;
        }
    }
    CHECK(from_b == 0U);
    CHECK(count(&tx, J1939_PGN_EEC1, 0x00U) == 1U); /* only engine A's EEC1 at 0x00 */
    CHECK(oc_bench_engine_address(b, 1U) == J1939_ADDR_NULL);
    /* key-off and on again: B claims again, and loses again */
    b->sig.engine[1].key_on = false;
    step(b, &tx);
    CHECK(b->engine[1].four.claim == OC_CLAIM_NONE);
    b->sig.engine[1].key_on = true;
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U); /* B claims */
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U); /* A, which holds 0x00, defends it */
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, J1939_ADDR_NULL) == 1U); /* B hears it and gives up */
    CHECK(b->engine[0].four.claim == OC_CLAIM_CLAIMED && b->engine[1].four.claim == OC_CLAIM_LOST);
}

/* A Request for Address Claimed is answered by the engines it is for. */
static void test_request_answered(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("twin"));
    key_on_both(b);
    for (int i = 0; i < 40; i++) {
        step(b, &tx);
    }
    J1939Frame req;
    j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, 0x27U, J1939_ADDR_GLOBAL, &req);
    oc_bench_rx(b, &req);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x01U) == 1U);
    j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, 0x27U, 0x01U, &req);
    oc_bench_rx(b, &req);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 0U);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x01U) == 1U);
    j1939_encode_request(J1939_PGN_EEC1, 0x27U, J1939_ADDR_GLOBAL, &req); /* another PGN: not a claim request */
    oc_bench_rx(b, &req);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 0U);
}

/* Another node with a lower NAME claims engine A's address: A loses it, and
 * no longer takes TSC1. With a higher NAME, A defends it. */
static void test_claim_from_elsewhere(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("twin"));
    key_on_both(b);
    for (int i = 0; i < 40; i++) {
        step(b, &tx);
    }
    J1939Frame ac;
    j1939_encode_address_claimed(b->engine[0].four.name + 1U, 0x00U, &ac); /* higher: A defends */
    oc_bench_rx(b, &ac);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 1U);
    CHECK(b->engine[0].four.claim == OC_CLAIM_CLAIMED);
    j1939_encode_address_claimed(b->engine[0].four.name - 1U, 0x00U, &ac); /* lower: A loses */
    oc_bench_rx(b, &ac);
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, J1939_ADDR_NULL) == 1U);
    CHECK(b->engine[0].four.claim == OC_CLAIM_LOST);
    const J1939Tsc1 t = { J1939_OVERRIDE_SPEED, 0U, 0U, true, 1200.0f, false, 0.0f, 1U, false };
    J1939Frame f;
    j1939_encode_tsc1(&t, 0x27U, 0x00U, &f);
    const uint32_t before = b->rx_frames;
    oc_bench_rx(b, &f);
    CHECK(b->rx_frames == before); /* no address: no TSC1 */
}

/* single claims nothing: its engine transmits from key-on, as before v0.5. */
static void test_single_does_not_claim(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("single"));
    b->sig.key_on = true;
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, 0x00U) == 0U);
    CHECK(count(&tx, J1939_PGN_EEC1, 0x00U) == 1U);
    CHECK(b->n_engines == 1U && oc_bench_engine_address(b, 0U) == 0x00U);
}

/* Engine B's independence: while engine A fails (and the controller goes to
 * FAULT), engine B keeps idling within its band. A bench property, not the
 * device under test's, so it is checked here on the run itself. */
static OcLoop g_loop;
static OcScenario g_scn;

static void independence(const char *machine_name, const char *path) {
    char err[600];
    if (!oc_scenario_load(path, &g_scn, err, sizeof(err))) {
        fprintf(stderr, "%s\n", err);
        CHECK(false);
        return;
    }
    oc_loop_init(&g_loop, machine(machine_name), oc_loop_mc_params(machine(machine_name)), &g_scn);
    const double idle = g_loop.bench.engine[1].four.ecu_params.low_idle_rpm;
    double lo = 1e9, hi = 0.0;
    bool a_fault = false;
    while (!oc_bench_scenario_done(&g_loop.bench)) {
        oc_loop_step(&g_loop);
        if (g_loop.bench.t_ms >= 5000U) {
            const double rpm = g_loop.bench.engine[1].four.plant.rpm;
            lo = rpm < lo ? rpm : lo;
            hi = rpm > hi ? rpm : hi;
        }
        a_fault = a_fault || g_loop.mc.state == MC_STATE_FAULT;
    }
    printf("  %s: engine B %.1f to %.1f rpm from 5 s (idle %.0f); controller FAULT %s\n", machine_name, lo, hi, idle,
           a_fault ? "yes" : "no");
    CHECK(a_fault);                       /* engine A's loss is the controller's fault */
    CHECK(lo >= idle - 10.0 && hi <= idle + 10.0); /* engine B is not */
    CHECK(g_loop.bench.engine[1].four.ecu.state == ECU_STATE_RUNNING);
}

static void test_engine_b_keeps_idling(void) {
    independence("twin", OC_SCENARIOS "/twin/engine_a_faults.csv");
    independence("mixed", OC_SCENARIOS "/mixed/engine_a_faults.csv");
}

/* The controller's engine NAME is engine A's in every machine that claims;
 * the bench's test claim beats the controller's NAME. */
static void test_controller_names_match_profiles(void) {
    static const char *const CLAIMING[] = { "twin", "mixed", "twin_conflict_a_wins", "twin_conflict_b_wins", "crane" };
    for (size_t i = 0U; i < sizeof(CLAIMING) / sizeof(CLAIMING[0]); i++) {
        const OcBenchConfig *c = machine(CLAIMING[i]);
        CHECK(c->address_claiming);
        CHECK(j1939_name_pack(&c->engines[0].name) == MC_ENGINE_NAME_DEFAULT);
        const McParams *p = oc_loop_mc_params(c);
        CHECK(p->address_claiming && p->engine_name == MC_ENGINE_NAME_DEFAULT && p->name == MC_NAME_DEFAULT);
    }
    CHECK(oc_loop_mc_params(machine("single")) == &MC_DEFAULT_PARAMS);
    CHECK(!MC_DEFAULT_PARAMS.address_claiming);
    CHECK(j1939_name_wins(OC_BENCH_TEST_CLAIM_NAME, MC_NAME_DEFAULT));
    const OcBenchConfig *b = machine("twin_conflict_b_wins");
    CHECK(j1939_name_wins(j1939_name_pack(&b->engines[1].name), j1939_name_pack(&b->engines[0].name)));
}

/* test.mc_address_claim: one Address Claimed for 0x27, on the rising edge only. */
static void test_bench_claims_mc_address(void) {
    OcBench *b = &g_b;
    Tx tx;
    oc_bench_init(b, machine("twin"));
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, OC_BENCH_TEST_CLAIM_ADDRESS) == 0U);
    b->sig.test_mc_address_claim = true;
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, OC_BENCH_TEST_CLAIM_ADDRESS) == 1U);
    for (size_t i = 0U; i < tx.n; i++) {
        uint64_t name = 0U;
        uint8_t src = 0U;
        if (j1939_decode_address_claimed(&tx.f[i], &name, &src)) {
            CHECK(name == OC_BENCH_TEST_CLAIM_NAME && src == OC_BENCH_TEST_CLAIM_ADDRESS);
        }
    }
    step(b, &tx);
    CHECK(count(&tx, J1939_PGN_ADDRESS_CLAIMED, OC_BENCH_TEST_CLAIM_ADDRESS) == 0U);
}

static bool load(const char *path) {
    char err[600];
    if (!oc_scenario_load(path, &g_scn, err, sizeof(err))) {
        fprintf(stderr, "%s\n", err);
        CHECK(false);
        return false;
    }
    return true;
}

/* twin_conflict_b_wins: engine B takes 0x00 at 10 s. The controller loses
 * its engine and never commands engine B. */
static void test_engine_b_takes_address(void) {
    if (!load(OC_SCENARIOS "/twin_conflict_b_wins/engine_b_takes_address.csv")) {
        return;
    }
    const OcBenchConfig *c = machine("twin_conflict_b_wins");
    oc_loop_init(&g_loop, c, oc_loop_mc_params(c), &g_scn);
    bool ran_on_a = false;
    bool b_commanded = false;
    while (!oc_bench_scenario_done(&g_loop.bench)) {
        oc_loop_step(&g_loop);
        const uint32_t t = g_loop.bench.t_ms;
        if (t < 10000U) {
            ran_on_a = ran_on_a || (g_loop.mc.state == MC_STATE_RUN && g_loop.mc.engine_sa == 0x00U);
        }
        b_commanded = b_commanded || g_loop.bench.engine[1].four.ecu.controlling_address == MC_DEFAULT_PARAMS.source_address;
    }
    CHECK(ran_on_a);
    CHECK(!b_commanded);
    CHECK(oc_bench_engine_address(&g_loop.bench, 0U) == J1939_ADDR_NULL); /* engine A lost 0x00 */
    CHECK(oc_bench_engine_address(&g_loop.bench, 1U) == 0x00U);
    CHECK(g_loop.mc.engine_sa == J1939_ADDR_NULL);
    CHECK(g_loop.mc.state == MC_STATE_FAULT && g_loop.mc.fault == MC_FAULT_ENGINE_ADDRESS_LOST);
}

/* twin/mc_address_lost: the controller loses 0x27 at 10 s, goes silent, and
 * engine A falls back to its own idle governor. */
static void test_mc_address_lost(void) {
    if (!load(OC_SCENARIOS "/twin/mc_address_lost.csv")) {
        return;
    }
    const OcBenchConfig *c = machine("twin");
    oc_loop_init(&g_loop, c, oc_loop_mc_params(c), &g_scn);
    bool requested_before = false;
    while (!oc_bench_scenario_done(&g_loop.bench)) {
        oc_loop_step(&g_loop);
        if (g_loop.bench.t_ms == 9990U) {
            requested_before = g_loop.bench.engine[0].four.ecu.source == ECU_SPEED_SOURCE_REQUEST;
        }
    }
    CHECK(requested_before);
    CHECK(g_loop.mc.own_address_lost);
    CHECK(g_loop.mc.fault == MC_FAULT_OWN_ADDRESS_LOST);
    CHECK(g_loop.bench.engine[0].four.ecu.source == ECU_SPEED_SOURCE_LOW_IDLE);
    CHECK(g_loop.bench.pump_cmd_applied_pct == 0.0);
}

int main(void) {
    RUN_TEST(test_claim_and_wait);
    RUN_TEST(test_conflict_a_wins);
    RUN_TEST(test_request_answered);
    RUN_TEST(test_claim_from_elsewhere);
    RUN_TEST(test_single_does_not_claim);
    RUN_TEST(test_engine_b_keeps_idling);
    RUN_TEST(test_controller_names_match_profiles);
    RUN_TEST(test_bench_claims_mc_address);
    RUN_TEST(test_engine_b_takes_address);
    RUN_TEST(test_mc_address_lost);
    return check_report();
}
