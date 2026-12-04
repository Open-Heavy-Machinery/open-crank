/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_oc_me_msgs.c
 * @brief The two-stroke control interface (v0.6): OC_ME_TELEGRAPH,
 *        OC_ME_STATUS and OC_ME_BRIDGE round trips, signed speeds, "not
 *        available", and the telegraph's counter and checksum.
 */

#include <string.h>

#include "check.h"
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>

static void test_telegraph_round_trip(void) {
    const OcMeTelegraph in = { .order_valid = true, .speed_order_rpm = -63.5f, .reset = true, .counter = 9U };
    J1939Frame f;
    oc_encode_me_telegraph(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(j1939_id_pgn(f.id) == OC_PGN_ME_TELEGRAPH);
    CHECK(j1939_id_source(f.id) == OC_ADDR_MACHINE_CTRL);
    CHECK(j1939_id_priority(f.id) == J1939_PRIORITY_CONTROL);
    CHECK(f.dlc == 8U);
    OcMeTelegraph out;
    CHECK(oc_decode_me_telegraph(&f, &out));
    CHECK(out.order_valid);
    CHECK_NEAR(out.speed_order_rpm, -63.5, 0.005);
    CHECK(out.reset);
    CHECK(out.counter == 9U);
    CHECK(oc_me_telegraph_checksum_ok(&f));
}

/* Ahead, astern and stop all survive the offset; the range ends are where the contract says. */
static void test_signed_speed_range(void) {
    const float speeds[] = { 0.0f, 127.0f, -100.0f, 0.01f, -320.0f, 322.55f };
    for (size_t i = 0; i < sizeof(speeds) / sizeof(speeds[0]); i++) {
        const OcMeTelegraph in = { .order_valid = true, .speed_order_rpm = speeds[i] };
        J1939Frame f;
        oc_encode_me_telegraph(&in, OC_ADDR_MACHINE_CTRL, &f);
        OcMeTelegraph out;
        CHECK(oc_decode_me_telegraph(&f, &out));
        CHECK_NEAR(out.speed_order_rpm, speeds[i], 0.005);
    }
    /* Raw 0 is -320 rpm; 32000 (0x7D00) is 0 rpm. */
    const OcMeTelegraph stop = { .order_valid = true, .speed_order_rpm = 0.0f };
    J1939Frame f;
    oc_encode_me_telegraph(&stop, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(f.data[0] == 0x00U);
    CHECK(f.data[1] == 0x7DU);
}

/* A missing order is "not available", not a stop. */
static void test_order_not_available(void) {
    const OcMeTelegraph in = { .order_valid = false };
    J1939Frame f;
    oc_encode_me_telegraph(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(f.data[0] == 0xFFU && f.data[1] == 0xFFU);
    OcMeTelegraph out;
    CHECK(oc_decode_me_telegraph(&f, &out));
    CHECK(!out.order_valid);
}

/* SR-19 */
static void test_corrupted_telegraph_detected(void) {
    const OcMeTelegraph in = { .order_valid = true, .speed_order_rpm = 80.0f, .counter = 3U };
    J1939Frame f;
    oc_encode_me_telegraph(&in, OC_ADDR_MACHINE_CTRL, &f);
    CHECK(oc_me_telegraph_checksum_ok(&f));
    for (size_t byte = 0; byte < 7U; byte++) {
        J1939Frame bad = f;
        bad.data[byte] = (uint8_t)(bad.data[byte] ^ 0x01U);
        CHECK(!oc_me_telegraph_checksum_ok(&bad));
    }
    J1939Frame bad_counter = f;
    bad_counter.data[7] = (uint8_t)((f.data[7] & 0xF0U) | ((f.data[7] + 1U) & 0x0FU));
    CHECK(!oc_me_telegraph_checksum_ok(&bad_counter));
    J1939Frame other_sender = f;
    other_sender.id = (f.id & ~0xFFU) | 0x28U;
    CHECK(!oc_me_telegraph_checksum_ok(&other_sender));
}

static void test_status_round_trip(void) {
    const OcMeStatus in = {
        .speed_valid = true, .speed_rpm = -45.25f, .fuel_valid = true, .fuel_index_pct = 37.2f,
        .receiver_valid = true, .receiver_bar = 27.4f, .state = OC_ME_STATE_SHUTDOWN, .local_control = true,
        .blowers = true, .shutdown = true, .slowdown = true, .remote_lost = true, .start_blocked = true,
        .shutdown_cause = OC_ME_SHUTDOWN_LUBE_OIL, .slowdown_cause = OC_ME_SLOWDOWN_COOLANT,
    };
    J1939Frame f;
    oc_encode_me_status(&in, J1939_ADDR_ENGINE_1, &f);
    CHECK(j1939_id_pgn(f.id) == OC_PGN_ME_STATUS);
    CHECK(j1939_id_source(f.id) == J1939_ADDR_ENGINE_1);
    OcMeStatus out;
    CHECK(oc_decode_me_status(&f, &out));
    CHECK_NEAR(out.speed_rpm, -45.25, 0.005);
    CHECK_NEAR(out.fuel_index_pct, 37.2, 0.2);
    CHECK_NEAR(out.receiver_bar, 27.4, 0.1);
    CHECK(out.state == OC_ME_STATE_SHUTDOWN);
    CHECK(out.local_control && out.blowers && out.shutdown && out.slowdown && out.remote_lost && out.start_blocked);
    CHECK(out.shutdown_cause == OC_ME_SHUTDOWN_LUBE_OIL);
    CHECK(out.slowdown_cause == OC_ME_SLOWDOWN_COOLANT);
    CHECK(f.data[7] == 0xFFU);

    /* Every flag off, each read back off. */
    const OcMeStatus quiet = { .speed_valid = true, .speed_rpm = 80.0f, .state = OC_ME_STATE_RUNNING };
    oc_encode_me_status(&quiet, J1939_ADDR_ENGINE_1, &f);
    CHECK(oc_decode_me_status(&f, &out));
    CHECK(!out.local_control && !out.blowers && !out.shutdown && !out.slowdown && !out.remote_lost &&
          !out.start_blocked);
    CHECK(!out.fuel_valid && !out.receiver_valid);
    CHECK(out.state == OC_ME_STATE_RUNNING);
}

static void test_bridge_round_trip(void) {
    const OcMeBridge in = { .lever_valid = true, .lever_rpm = 101.0f, .reset_pressed = true };
    J1939Frame f;
    oc_encode_me_bridge(&in, OC_ADDR_BENCH, &f);
    CHECK(j1939_id_pgn(f.id) == OC_PGN_ME_BRIDGE);
    CHECK(j1939_id_priority(f.id) == J1939_PRIORITY_INFO);
    OcMeBridge out;
    CHECK(oc_decode_me_bridge(&f, &out));
    CHECK(out.lever_valid);
    CHECK_NEAR(out.lever_rpm, 101.0, 0.005);
    CHECK(out.reset_pressed);
}

/* Each decoder refuses the others' frames, and leaves its output alone. */
static void test_decoders_check_the_pgn(void) {
    J1939Frame f;
    const OcMeBridge b = { .lever_valid = true, .lever_rpm = 10.0f };
    oc_encode_me_bridge(&b, OC_ADDR_BENCH, &f);
    OcMeTelegraph t;
    memset(&t, 0xA5, sizeof(t));
    const OcMeTelegraph before = t;
    CHECK(!oc_decode_me_telegraph(&f, &t));
    CHECK(memcmp(&t, &before, sizeof(t)) == 0);
    OcMeStatus s;
    CHECK(!oc_decode_me_status(&f, &s));
    const OcMeTelegraph tg = { .order_valid = true };
    oc_encode_me_telegraph(&tg, OC_ADDR_MACHINE_CTRL, &f);
    OcMeBridge br;
    CHECK(!oc_decode_me_bridge(&f, &br));
}

int main(void) {
    RUN_TEST(test_telegraph_round_trip);
    RUN_TEST(test_signed_speed_range);
    RUN_TEST(test_order_not_available);
    RUN_TEST(test_corrupted_telegraph_detected);
    RUN_TEST(test_status_round_trip);
    RUN_TEST(test_bridge_round_trip);
    RUN_TEST(test_decoders_check_the_pgn);
    return check_report();
}
