/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_mc_claim.c
 * @brief The reference controller's J1939-81 (McParams.address_claiming,
 *        v0.5): its claim and the 250 ms wait, following its engine by NAME,
 *        unbinding, answering a Request, and losing its own address.
 */

#include <string.h>
#include <stdint.h>

#include "check.h"
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/machine_ctrl.h>

#define ID_REQUEST_FROM_MC 0x18EAFF27UL
#define ID_CLAIM_FROM_MC 0x18EEFF27UL
#define ID_CANNOT_CLAIM 0x18EEFFFEUL
#define OTHER_NAME_LOW 0x30001E00FFE00000ULL  /* the controller's NAME, identity 0: lower */
#define OTHER_NAME_HIGH 0x30001E00FFE00009ULL /* identity 9: higher */
#define ENGINE_B_NAME 0x30000008FFE00002ULL

static McParams g_params;

/* What one mc_step() sent. */
typedef struct {
    size_t n;
    J1939Frame f[4];
    bool tsc1;
    uint8_t tsc1_dest;
    J1939Tsc1 t;
    bool pump;
    OcPumpCmd p;
    bool dm1;
    J1939Dm1 d;
    bool request;
    bool claim;
    bool cannot_claim;
    uint64_t claim_name;
} Sent;

static Sent step(McCtx *c, uint32_t now_ms) {
    Sent s;
    memset(&s, 0, sizeof(s));
    s.n = mc_step(c, now_ms, s.f, 4U);
    for (size_t i = 0U; i < s.n; i++) {
        const J1939Frame *f = &s.f[i];
        uint64_t name = 0U;
        uint8_t src = 0U;
        uint32_t pgn = 0U;
        if (j1939_decode_tsc1(f, &s.t)) {
            s.tsc1 = true;
            s.tsc1_dest = j1939_id_dest(f->id);
        } else if (oc_decode_pump_cmd(f, &s.p)) {
            s.pump = true;
        } else if (j1939_id_pgn(f->id) == J1939_PGN_DM1) {
            s.dm1 = j1939_decode_dm1(f->data, 8U, &s.d);
        } else if (j1939_decode_request(f, &pgn)) {
            CHECK(f->id == ID_REQUEST_FROM_MC);
            CHECK(pgn == J1939_PGN_ADDRESS_CLAIMED);
            s.request = true;
        } else if (j1939_decode_address_claimed(f, &name, &src)) {
            s.claim_name = name;
            if (src == J1939_ADDR_NULL) {
                CHECK(f->id == ID_CANNOT_CLAIM);
                s.cannot_claim = true;
            } else {
                CHECK(f->id == ID_CLAIM_FROM_MC);
                s.claim = true;
            }
        } else {
            CHECK(false); /* nothing else */
        }
    }
    return s;
}

static void claimed(McCtx *c, uint64_t name, uint8_t src, uint32_t now_ms) {
    J1939Frame f;
    j1939_encode_address_claimed(name, src, &f);
    mc_handle_frame(c, &f, now_ms);
}

static void request_from(McCtx *c, uint8_t dest, uint32_t now_ms) {
    J1939Frame f;
    j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, 0x10U, dest, &f);
    mc_handle_frame(c, &f, now_ms);
}

static void eec1_from(McCtx *c, uint8_t src, float rpm, uint32_t now_ms) {
    const bool in_control = c->requested_rpm > 0.0f && c->state == MC_STATE_RUN;
    const J1939Eec1 e = { 0, true, 10.0f, true, 10.0f, true, rpm,
                          in_control ? g_params.source_address : src };
    J1939Frame f;
    j1939_encode_eec1(&e, src, &f);
    mc_handle_frame(c, &f, now_ms);
}

static void operator_at(McCtx *c, uint32_t now_ms, bool reset) {
    const OcOperator op = { true, 1500.0f, true, 50.0f, reset };
    J1939Frame f;
    oc_encode_operator(&op, OC_ADDR_BENCH, &f);
    mc_handle_frame(c, &f, now_ms);
}

/* Claims, binds to the engine at @p sa, and runs on it: returns the time reached. */
static uint32_t to_run(McCtx *c, uint8_t sa) {
    mc_init(c, &g_params);
    uint32_t t = 0U;
    (void)step(c, t);
    claimed(c, MC_ENGINE_NAME_DEFAULT, sa, t);
    for (t = 10U; t <= 1500U; t += 10U) {
        eec1_from(c, sa, 800.0f, t);
        operator_at(c, t, false);
        (void)step(c, t);
    }
    CHECK(c->state == MC_STATE_RUN);
    return t;
}

static void test_names(void) {
    /* MC_NAME_DEFAULT is the fields docs/bus-interface.md gives. */
    const J1939Name mc = { 3U, 2047U, 0U, 0U, J1939_FUNC_MANAGEMENT_COMPUTER, 0U, 0U, J1939_IG_CONSTRUCTION, false };
    CHECK(j1939_name_pack(&mc) == MC_NAME_DEFAULT);
    CHECK(MC_DEFAULT_PARAMS.name == MC_NAME_DEFAULT);
    CHECK(MC_DEFAULT_PARAMS.engine_name == MC_ENGINE_NAME_DEFAULT);
    CHECK(!MC_DEFAULT_PARAMS.address_claiming); /* single and Level 2 keep their traces */
    CHECK(j1939_name_wins(OTHER_NAME_LOW, MC_NAME_DEFAULT));
    CHECK(j1939_name_wins(MC_NAME_DEFAULT, OTHER_NAME_HIGH));
}

static void test_claim_and_wait(void) {
    McCtx c;
    mc_init(&c, &g_params);
    CHECK(c.engine_sa == J1939_ADDR_NULL);
    Sent s = step(&c, 0U);
    CHECK(s.n == 2U);
    CHECK(s.f[0].id == ID_REQUEST_FROM_MC); /* the Request first: nothing but answers follows the claim */
    CHECK(s.claim && s.claim_name == MC_NAME_DEFAULT);
    claimed(&c, MC_ENGINE_NAME_DEFAULT, J1939_ADDR_ENGINE_1, 0U);
    for (uint32_t t = 10U; t < MC_CLAIM_WAIT_MS; t += 10U) {
        s = step(&c, t);
        CHECK(s.n == 0U); /* 250 ms of silence */
    }
    s = step(&c, MC_CLAIM_WAIT_MS);
    CHECK(s.tsc1 && s.tsc1_dest == J1939_ADDR_ENGINE_1);
    CHECK(s.pump && s.dm1);
    CHECK(s.t.message_counter == 0U); /* the counter starts with the first TSC1 sent */
}

static void test_wait_counts_from_first_claim(void) {
    McCtx c;
    mc_init(&c, &g_params);
    (void)step(&c, 0U);
    claimed(&c, MC_ENGINE_NAME_DEFAULT, J1939_ADDR_ENGINE_1, 0U);
    claimed(&c, OTHER_NAME_HIGH, g_params.source_address, 100U); /* contended, and won */
    Sent s = step(&c, 100U);
    CHECK(s.n == 1U && s.claim);
    s = step(&c, MC_CLAIM_WAIT_MS);
    CHECK(s.tsc1); /* not 250 ms from the second claim */
}

static void test_unbound_sends_no_tsc1(void) {
    McCtx c;
    mc_init(&c, &g_params);
    for (uint32_t t = 0U; t <= 2000U; t += 10U) {
        eec1_from(&c, J1939_ADDR_ENGINE_1, 800.0f, t); /* no claim with its engine's NAME */
        operator_at(&c, t, false);
        const Sent s = step(&c, t);
        CHECK(!s.tsc1);
        if (t >= MC_CLAIM_WAIT_MS) {
            CHECK(s.pump && s.p.displacement_pct == 0.0f);
        }
    }
    CHECK(c.state == MC_STATE_WAIT_ENGINE); /* EEC1 from no engine is no engine */
}

static void test_follows_engine_by_name(void) {
    McCtx c;
    mc_init(&c, &g_params);
    (void)step(&c, 0U);
    claimed(&c, ENGINE_B_NAME, 0x01U, 0U);                /* another engine: not its own */
    claimed(&c, MC_ENGINE_NAME_DEFAULT, 0x05U, 0U);       /* its engine, at 0x05 */
    CHECK(c.engine_sa == 0x05U);
    Sent s = step(&c, MC_CLAIM_WAIT_MS);
    CHECK(s.tsc1 && s.tsc1_dest == 0x05U);
    eec1_from(&c, J1939_ADDR_ENGINE_1, 800.0f, 260U);     /* 0x00 is not its engine */
    CHECK(!c.eec1_seen);
    eec1_from(&c, 0x05U, 800.0f, 260U);
    CHECK(c.eec1_seen);
}

static void test_engine_cannot_claim_unbinds(void) {
    McCtx c;
    uint32_t t = to_run(&c, J1939_ADDR_ENGINE_1);
    claimed(&c, MC_ENGINE_NAME_DEFAULT, J1939_ADDR_NULL, t); /* Cannot Claim */
    CHECK(c.engine_sa == J1939_ADDR_NULL);
    const Sent s = step(&c, t);
    CHECK(c.state == MC_STATE_FAULT && c.fault == MC_FAULT_ENGINE_ADDRESS_LOST);
    CHECK(!s.tsc1);
    CHECK(s.pump && s.p.displacement_pct == 0.0f);
    t += 1000U;
    const Sent later = step(&c, t);
    CHECK(later.dm1 && later.d.dtc[0].spn == MC_DM1_SPN_BASE + (uint32_t)MC_FAULT_ENGINE_ADDRESS_LOST);
}

static void test_other_name_takes_engine_address(void) {
    McCtx c;
    const uint32_t t = to_run(&c, J1939_ADDR_ENGINE_1);
    claimed(&c, ENGINE_B_NAME, J1939_ADDR_ENGINE_1, t);
    CHECK(c.engine_sa == J1939_ADDR_NULL);
    const Sent s = step(&c, t);
    CHECK(c.fault == MC_FAULT_ENGINE_ADDRESS_LOST && !s.tsc1);
    /* a claim of another address leaves it bound */
    McCtx d;
    const uint32_t u = to_run(&d, J1939_ADDR_ENGINE_1);
    claimed(&d, ENGINE_B_NAME, 0x01U, u);
    CHECK(d.engine_sa == J1939_ADDR_ENGINE_1);
}

static void test_answers_request(void) {
    McCtx c;
    mc_init(&c, &g_params);
    (void)step(&c, 0U);
    request_from(&c, J1939_ADDR_GLOBAL, 10U);
    Sent s = step(&c, 10U);
    CHECK(s.n == 1U && s.claim); /* an answer, inside the wait */
    request_from(&c, g_params.source_address, 20U);
    s = step(&c, 20U);
    CHECK(s.n == 1U && s.claim);
    request_from(&c, 0x01U, 30U);
    s = step(&c, 30U);
    CHECK(s.n == 0U); /* asked of someone else */
}

static void test_defends_against_higher_name(void) {
    McCtx c;
    const uint32_t t = to_run(&c, J1939_ADDR_ENGINE_1);
    claimed(&c, OTHER_NAME_HIGH, g_params.source_address, t);
    const Sent s = step(&c, t);
    CHECK(s.claim && s.tsc1);
    CHECK(!c.own_address_lost && c.state == MC_STATE_RUN);
}

static void test_loses_own_address(void) {
    McCtx c;
    uint32_t t = to_run(&c, J1939_ADDR_ENGINE_1);
    claimed(&c, OTHER_NAME_LOW, g_params.source_address, t);
    Sent s = step(&c, t);
    CHECK(s.n == 1U && s.cannot_claim && s.claim_name == MC_NAME_DEFAULT);
    CHECK(c.state == MC_STATE_FAULT && c.fault == MC_FAULT_OWN_ADDRESS_LOST);
    for (uint32_t i = 0U; i < 300U; i++) {
        t += 10U;
        operator_at(&c, t, (i % 20U) == 10U); /* fault reset pressed: no effect */
        eec1_from(&c, J1939_ADDR_ENGINE_1, 800.0f, t);
        s = step(&c, t);
        CHECK(s.n == 0U); /* silent: no TSC1, pump or DM1 */
    }
    CHECK(c.fault == MC_FAULT_OWN_ADDRESS_LOST);
    request_from(&c, J1939_ADDR_GLOBAL, t);
    s = step(&c, t + 10U);
    CHECK(s.n == 1U && s.cannot_claim); /* asked, it says it has no address */
}

static void test_names_listed(void) {
    CHECK(strcmp(mc_fault_name(MC_FAULT_ENGINE_ADDRESS_LOST), "engine address lost") == 0);
    CHECK(strcmp(mc_fault_name(MC_FAULT_OWN_ADDRESS_LOST), "own address lost") == 0);
    CHECK(MC_DM1_SPN_BASE + (uint32_t)MC_FAULT_ENGINE_ADDRESS_LOST == 520199U);
}

int main(void) {
    g_params = MC_DEFAULT_PARAMS;
    g_params.address_claiming = true;
    RUN_TEST(test_names);
    RUN_TEST(test_claim_and_wait);
    RUN_TEST(test_wait_counts_from_first_claim);
    RUN_TEST(test_unbound_sends_no_tsc1);
    RUN_TEST(test_follows_engine_by_name);
    RUN_TEST(test_engine_cannot_claim_unbinds);
    RUN_TEST(test_other_name_takes_engine_address);
    RUN_TEST(test_answers_request);
    RUN_TEST(test_defends_against_higher_name);
    RUN_TEST(test_loses_own_address);
    RUN_TEST(test_names_listed);
    return check_report();
}
