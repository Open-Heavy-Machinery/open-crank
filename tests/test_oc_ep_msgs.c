/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_oc_ep_msgs.c
 * @brief The power management interface (v0.7 step 3): OC_EP_BREAKER,
 *        OC_EP_STATUS and OC_EP_GEN round trips, signed powers, slip and
 *        angle, "not available", and the order's counter and checksum.
 */

#include <string.h>

#include "check.h"
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_msgs.h>

#define SB_ADDR 0x50U

static void test_breaker_round_trip(void) {
    const OcEpBreaker in = { .breaker = { OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_OFF, OC_EP_ORDER_ON },
                             .shed = OC_EP_ORDER_ON,
                             .set = { OC_EP_ORDER_OFF, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_ON },
                             .counter = 11U };
    J1939Frame f;
    oc_encode_ep_breaker(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(j1939_id_pgn(f.id) == OC_PGN_EP_BREAKER);
    CHECK(j1939_id_source(f.id) == OC_ADDR_MACHINE_CTRL);
    CHECK(j1939_id_priority(f.id) == J1939_PRIORITY_CONTROL);
    CHECK(f.id == 0x0CFF4027UL);
    CHECK(f.dlc == 8U);
    /* Byte 0: 01 (gen1 close), 11 (gen2 none), 00 (gen3 open), 01 (gen4 close), least significant first. */
    CHECK(f.data[0] == 0x4DU);
    CHECK(f.data[1] == 0xFDU);
    /* Byte 2: 00 (set 1 stop), 01 (set 2 start), 11 (set 3 none), 01 (set 4 start). */
    CHECK(f.data[2] == 0x74U);
    for (size_t i = 3U; i < 7U; i++) {
        CHECK(f.data[i] == 0xFFU);
    }
    OcEpBreaker out;
    CHECK(oc_decode_ep_breaker(&f, &out));
    for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        CHECK(out.breaker[i] == in.breaker[i]);
        CHECK(out.set[i] == in.set[i]);
    }
    CHECK(out.shed == OC_EP_ORDER_ON);
    CHECK(out.counter == 11U);
    CHECK(oc_ep_breaker_checksum_ok(&f));
}

/* Every byte the checksum covers changes it: the orders, the counter and the identifier. */
static void test_breaker_checksum(void) {
    const OcEpBreaker in = { .breaker = { OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                             .shed = OC_EP_ORDER_NONE,
                             .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                             .counter = 3U };
    J1939Frame f;
    oc_encode_ep_breaker(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(oc_ep_breaker_checksum_ok(&f));
    J1939Frame g = f;
    g.data[0] = (uint8_t)(g.data[0] ^ 0x03U); /* close becomes "no order" */
    CHECK(!oc_ep_breaker_checksum_ok(&g));
    g = f;
    g.data[2] = (uint8_t)(g.data[2] ^ 0x03U); /* set 1: "no order" becomes start */
    CHECK(!oc_ep_breaker_checksum_ok(&g));
    g = f;
    g.data[7] = (uint8_t)((g.data[7] & 0xF0U) | 4U); /* another counter, same checksum */
    CHECK(!oc_ep_breaker_checksum_ok(&g));
    g = f;
    g.id = (g.id & ~0xFFUL) | 0x28UL; /* another sender */
    CHECK(!oc_ep_breaker_checksum_ok(&g));
}

/* An undefined two-bit order (10) is no order. */
static void test_breaker_undefined_order(void) {
    J1939Frame f;
    const OcEpBreaker in = { .breaker = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                             .shed = OC_EP_ORDER_NONE,
                             .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE } };
    oc_encode_ep_breaker(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(f.data[2] == 0xFFU); /* no set orders: the byte as before step 4 */
    f.data[0] = 0xFEU; /* gen1: 10 */
    f.data[1] = 0xFEU; /* shed: 10 */
    f.data[2] = 0xFEU; /* set 1: 10 */
    OcEpBreaker out;
    CHECK(oc_decode_ep_breaker(&f, &out));
    CHECK(out.breaker[0] == OC_EP_ORDER_NONE);
    CHECK(out.set[0] == OC_EP_ORDER_NONE);
    CHECK(out.shed == OC_EP_ORDER_NONE);
}

static void test_status_round_trip(void) {
    const OcEpStatus in = {
        .bus_hz_valid = true,
        .bus_hz = 59.73f,
        .breaker = { OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_CLOSING, OC_EP_BREAKER_OPEN, OC_EP_BREAKER_NA },
        .blackout = false,
        .shed = true,
        .overload = true,
        .load_valid = true,
        .load_kw = 2017.5f,
        .event = { OC_EP_EVENT_NONE, OC_EP_EVENT_REFUSED, OC_EP_EVENT_OVERLOAD, OC_EP_EVENT_NA },
    };
    J1939Frame f;
    oc_encode_ep_status(&in, SB_ADDR, &f);
    CHECK(f.id == 0x0CFF4150UL);
    CHECK(f.data[2] == 0xC9U); /* 01 closed, 10 closing, 00 open, 11 n/a */
    CHECK(f.data[3] == 0xD4U); /* reserved 11, overload 01, shed 01, blackout 00 */
    CHECK(f.data[6] == 0x10U);
    CHECK(f.data[7] == 0xF4U);
    OcEpStatus out;
    CHECK(oc_decode_ep_status(&f, &out));
    CHECK(out.bus_hz_valid);
    CHECK_NEAR(out.bus_hz, 59.73, 0.005);
    for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        CHECK(out.breaker[i] == in.breaker[i]);
        CHECK(out.event[i] == in.event[i]);
    }
    CHECK(!out.blackout);
    CHECK(out.shed);
    CHECK(out.overload);
    CHECK(out.load_valid);
    CHECK_NEAR(out.load_kw, 2017.5, 0.25);
}

/* A blackout: 0 Hz is a valid frequency, not "not available". */
static void test_status_blackout(void) {
    OcEpStatus in;
    memset(&in, 0, sizeof(in));
    in.bus_hz_valid = true;
    in.blackout = true;
    in.load_valid = true;
    J1939Frame f;
    oc_encode_ep_status(&in, SB_ADDR, &f);
    CHECK(f.data[0] == 0x00U && f.data[1] == 0x00U);
    OcEpStatus out;
    CHECK(oc_decode_ep_status(&f, &out));
    CHECK(out.bus_hz_valid);
    CHECK(out.bus_hz == 0.0f);
    CHECK(out.blackout);
    CHECK_NEAR(out.load_kw, 0.0, 0.25);
}

static void test_gen_round_trip(void) {
    const OcEpGen in = { .generator = 3U, .kw_valid = true, .kw = -74.0f, .slip_valid = true, .slip_hz = -0.047f,
                         .angle_valid = true, .angle_deg = 7.25f, .close_permitted = true };
    J1939Frame f;
    oc_encode_ep_gen(&in, SB_ADDR, &f);
    CHECK(f.id == 0x0CFF4250UL);
    CHECK(f.data[0] == 3U);
    OcEpGen out;
    CHECK(oc_decode_ep_gen(&f, &out));
    CHECK(out.generator == 3U);
    CHECK(out.kw_valid && out.slip_valid && out.angle_valid);
    CHECK_NEAR(out.kw, -74.0, 0.25);
    CHECK_NEAR(out.slip_hz, -0.047, 0.0005);
    CHECK_NEAR(out.angle_deg, 7.25, 0.005);
    CHECK(out.close_permitted);
}

/* On a dead bus slip and angle are "not available", not zero; a slip beyond the range saturates. */
static void test_gen_dead_bus_and_range(void) {
    const OcEpGen dead = { .generator = 1U, .kw_valid = true, .kw = 0.0f };
    J1939Frame f;
    oc_encode_ep_gen(&dead, SB_ADDR, &f);
    CHECK(f.data[3] == 0xFFU && f.data[4] == 0xFFU && f.data[5] == 0xFFU && f.data[6] == 0xFFU);
    OcEpGen out;
    CHECK(oc_decode_ep_gen(&f, &out));
    CHECK(!out.slip_valid);
    CHECK(!out.angle_valid);
    CHECK(!out.close_permitted);
    const OcEpGen far = { .generator = 1U, .kw_valid = true, .slip_valid = true, .slip_hz = -60.0f,
                          .angle_valid = true, .angle_deg = 180.0f };
    oc_encode_ep_gen(&far, SB_ADDR, &f);
    CHECK(oc_decode_ep_gen(&f, &out));
    CHECK(out.slip_valid);
    CHECK_NEAR(out.slip_hz, -32.0, 0.0005);
    CHECK_NEAR(out.angle_deg, 180.0, 0.005);
}

/* Each decoder takes only its own PGN, and leaves its output alone otherwise. */
static void test_decoders_take_only_their_pgn(void) {
    const OcEpGen in = { .generator = 2U };
    J1939Frame f;
    oc_encode_ep_gen(&in, SB_ADDR, &f);
    OcEpBreaker b;
    memset(&b, 0xA5, sizeof(b));
    OcEpStatus s;
    CHECK(!oc_decode_ep_breaker(&f, &b));
    CHECK(!oc_decode_ep_status(&f, &s));
    CHECK(b.counter == 0xA5U);
}

int main(void) {
    RUN_TEST(test_breaker_round_trip);
    RUN_TEST(test_breaker_checksum);
    RUN_TEST(test_breaker_undefined_order);
    RUN_TEST(test_status_round_trip);
    RUN_TEST(test_status_blackout);
    RUN_TEST(test_gen_round_trip);
    RUN_TEST(test_gen_dead_bus_and_range);
    RUN_TEST(test_decoders_take_only_their_pgn);
    return check_report();
}
