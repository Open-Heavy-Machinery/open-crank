/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_accept.c
 * @brief open-crank's observables for the acceptance oracle (sim/accept):
 *        decoding of TSC1, OC_PUMP_CMD and the DUT's DM1, defaults, and frames from other
 *        nodes; the power table (v0.7 step 4): the switchboard's frames and the PMS's; the crane
 *        table's lmb_err_pct against the last two OC_CRANE_SENSORS (v1.1.1); free operation (v1.2):
 *        the levers from a cab's address, and a run graded up to where it was stopped.
 *        The oracle itself is tested in open-tick.
 */

#include <math.h>
#include <string.h>

#include "check.h"
#include <opencrank/accept.h>
#include <opencrank/can_otk.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/crane.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/crane_bus.h>
#include <opencrank/runtime/scenario.h>
#include <opencrank/runtime/signals.h>
#include <opentick/oracle.h>

/* ------------------------------------------------------------ open-crank's table */

static OcAccept accept;
static OtkOracleTable accept_table;

static size_t decode_j1939(const J1939Frame *jf, OtkOracleUpdate *up) {
    OtkCanFrame f;
    oc_frame_to_otk(jf, &f);
    return oc_accept_decode(&accept, &f, up, OTK_ORACLE_MAX_OBSERVABLES);
}

static J1939Frame tsc1_frame(J1939OverrideMode mode, bool speed_valid, float rpm, uint8_t src, uint8_t dest) {
    const J1939Tsc1 m = {
        .override_mode = mode,
        .mode_priority = 3U, /* lowest, as in byte 0 = 0xF1 / 0xF0 */
        .requested_speed_valid = speed_valid,
        .requested_speed_rpm = rpm,
    };
    J1939Frame f;
    j1939_encode_tsc1(&m, src, dest, &f);
    return f;
}

static void test_accept_table(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    CHECK(accept_table.count == 11U);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_ORDER_RPM].name, "me_order_rpm") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_INTACT].name, "me_intact") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_RESET].name, "me_reset") == 0);
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_ORDER_RPM].stale == 500U * OTK_NS_PER_MS);
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_ORDER_RPM].fallback.gap);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_INTACT].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_ME_INTACT].fallback.value == 1.0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_DEST].name, "tsc1_dest") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_SPEED_CONTROL].name, "tsc1_speed_control") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_SPEED_RPM].name, "tsc1_speed_rpm") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_PUMP_CMD_PCT].name, "pump_cmd_pct") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_OVERRIDE].name, "tsc1_override") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_INTACT].name, "tsc1_intact") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_RED_STOP].name, "dm1_red_stop") == 0);
    CHECK(strcmp(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_SPN].name, "dm1_spn") == 0);
    for (size_t i = 0; i < OC_ACCEPT_DM1_RED_STOP; i++) {
        CHECK(OC_ACCEPT_OBSERVABLES[i].stale == 200U * OTK_NS_PER_MS);
    }
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_RED_STOP].stale == 3000U * OTK_NS_PER_MS);
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_SPN].stale == 3000U * OTK_NS_PER_MS);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_RED_STOP].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_RED_STOP].fallback.value == 0.0);
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_DM1_SPN].fallback.gap);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_SPEED_CONTROL].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_SPEED_CONTROL].fallback.value == 0.0);
    CHECK(OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_SPEED_RPM].fallback.gap);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_PUMP_CMD_PCT].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_PUMP_CMD_PCT].fallback.value == 0.0);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_OVERRIDE].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_OVERRIDE].fallback.value == 0.0);
    CHECK(!OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_INTACT].fallback.gap &&
          OC_ACCEPT_OBSERVABLES[OC_ACCEPT_TSC1_INTACT].fallback.value == 1.0); /* silence is not a broken frame */
}

/* SR-10: intact = checksum right and counter = previous + 1. */
static void test_accept_tsc1_intact(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    J1939Tsc1 m = { J1939_OVERRIDE_SPEED, 0, 3, true, 1500.0f, false, 0.0f, 14U, false };
    J1939Frame f;
    for (int i = 0; i < 4; i++) { /* 14, 15, 0, 1: the wrap is a step of one */
        j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, J1939_ADDR_ENGINE_1, &f);
        CHECK(decode_j1939(&f, up) == 5U);
        CHECK(up[3].observable == OC_ACCEPT_TSC1_INTACT && up[3].value.value == 1.0);
        m.message_counter = (uint8_t)((m.message_counter + 1U) & 0x0FU);
    }
    j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, J1939_ADDR_ENGINE_1, &f);
    f.data[1] ^= 0x01U; /* wrong checksum */
    CHECK(decode_j1939(&f, up) == 5U && up[3].value.value == 0.0);
    m.message_counter = (uint8_t)((m.message_counter + 1U) & 0x0FU);
    j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, J1939_ADDR_ENGINE_1, &f);
    CHECK(decode_j1939(&f, up) == 5U && up[3].value.value == 1.0);
    j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, J1939_ADDR_ENGINE_1, &f);
    CHECK(decode_j1939(&f, up) == 5U && up[3].value.value == 0.0); /* counter repeated */
}

static void test_accept_tsc1_speed_control(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];

    /* Byte 0 = 0xF1: speed control, with a speed. */
    J1939Frame f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x27U, 0x00U);
    CHECK(f.data[0] == 0xF1U);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[0].observable == OC_ACCEPT_TSC1_SPEED_CONTROL && !up[0].value.gap && up[0].value.value == 1.0);
    CHECK(up[1].observable == OC_ACCEPT_TSC1_SPEED_RPM && !up[1].value.gap && up[1].value.value == 1500.0);
    CHECK(up[2].observable == OC_ACCEPT_TSC1_OVERRIDE && !up[2].value.gap && up[2].value.value == 1.0);

    /* Speed control without a valid speed is not speed control, but it is still an override. */
    f = tsc1_frame(J1939_OVERRIDE_SPEED, false, 0.0f, 0x27U, 0x00U);
    CHECK(f.data[0] == 0xF1U && f.data[1] == 0xFFU && f.data[2] == 0xFFU);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[0].value.value == 0.0 && up[1].value.gap);
    CHECK(up[2].observable == OC_ACCEPT_TSC1_OVERRIDE && !up[2].value.gap && up[2].value.value == 1.0);
}

static void test_accept_tsc1_released(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];

    /* Byte 0 = 0xF0: override disabled. The speed bytes do not matter. */
    J1939Frame f = tsc1_frame(J1939_OVERRIDE_DISABLED, true, 1500.0f, 0x27U, 0x00U);
    CHECK(f.data[0] == 0xF0U);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[0].observable == OC_ACCEPT_TSC1_SPEED_CONTROL && !up[0].value.gap && up[0].value.value == 0.0);
    CHECK(up[1].observable == OC_ACCEPT_TSC1_SPEED_RPM && up[1].value.gap);
    CHECK(up[2].observable == OC_ACCEPT_TSC1_OVERRIDE && !up[2].value.gap && up[2].value.value == 0.0);

    /* Torque control is not speed control either, but it is an override. */
    f = tsc1_frame(J1939_OVERRIDE_TORQUE, true, 1500.0f, 0x27U, 0x00U);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[0].value.value == 0.0 && up[1].value.gap);
    CHECK(up[2].observable == OC_ACCEPT_TSC1_OVERRIDE && up[2].value.value == 1.0);

    /* So is a speed/torque limit. */
    f = tsc1_frame(J1939_OVERRIDE_SPEED_TORQUE_LIMIT, true, 1500.0f, 0x27U, 0x00U);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[2].observable == OC_ACCEPT_TSC1_OVERRIDE && up[2].value.value == 1.0);
}

static void test_accept_ignores_other_nodes(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];

    /* From another source address. */
    J1939Frame f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x28U, 0x00U);
    CHECK(decode_j1939(&f, up) == 0U);
    /* To another destination, or to everyone: only its destination counts (tsc1_dest, v0.5). */
    f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x27U, 0x01U);
    CHECK(decode_j1939(&f, up) == 1U && up[0].observable == OC_ACCEPT_TSC1_DEST && up[0].value.value == 1.0);
    f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x27U, J1939_ADDR_GLOBAL);
    CHECK(decode_j1939(&f, up) == 1U && up[0].observable == OC_ACCEPT_TSC1_DEST && up[0].value.value == 255.0);
    /* A pump command from someone else. */
    const OcPumpCmd pump = { .displacement_valid = true, .displacement_pct = 50.0f };
    oc_encode_pump_cmd(&pump, 0x28U, &f);
    CHECK(decode_j1939(&f, up) == 0U);
    /* Another address for the device under test. */
    oc_accept_init(&accept, 0x28U, &accept_table);
    CHECK(decode_j1939(&f, up) == 1U);
    /* An 11-bit frame. */
    OtkCanFrame std;
    memset(&std, 0, sizeof(std));
    std.id = 0x27U;
    std.len = 8U;
    CHECK(oc_accept_decode(&accept, &std, up, OTK_ORACLE_MAX_OBSERVABLES) == 0U);
}

/* --engine (v0.5): the TSC1 observables count only TSC1 to that engine; tsc1_dest every one. */
static void test_accept_engine(void) {
    oc_accept_init_engine(&accept, OC_ACCEPT_DUT_DEFAULT, 0x01U, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    J1939Frame f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x27U, 0x01U);
    CHECK(decode_j1939(&f, up) == 5U);
    CHECK(up[4].observable == OC_ACCEPT_TSC1_DEST && up[4].value.value == 1.0 && !up[4].value.gap);
    f = tsc1_frame(J1939_OVERRIDE_SPEED, true, 1500.0f, 0x27U, 0x00U);
    CHECK(decode_j1939(&f, up) == 1U && up[0].observable == OC_ACCEPT_TSC1_DEST && up[0].value.value == 0.0);
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    CHECK(accept.engine == 0x00U);
}

static void test_accept_pump_cmd(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    J1939Frame f;

    OcPumpCmd pump = { .displacement_valid = true, .displacement_pct = 85.0f };
    oc_encode_pump_cmd(&pump, 0x27U, &f);
    CHECK(decode_j1939(&f, up) == 1U);
    CHECK(up[0].observable == OC_ACCEPT_PUMP_CMD_PCT && !up[0].value.gap);
    CHECK(up[0].value.value >= 84.6 && up[0].value.value <= 85.4);

    /* "Not available" counts as 0, as the simulated pump takes it. */
    pump.displacement_valid = false;
    oc_encode_pump_cmd(&pump, 0x27U, &f);
    CHECK(f.data[0] == 0xFFU);
    CHECK(decode_j1939(&f, up) == 1U);
    CHECK(up[0].observable == OC_ACCEPT_PUMP_CMD_PCT && !up[0].value.gap && up[0].value.value == 0.0);
}

/* SR-14 */
static void test_accept_dm1(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    J1939Dm1 m = { 0 };
    J1939Frame f;
    f.id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, 0x27U);
    f.dlc = 8U;

    /* No fault: lamp off, no DTC (a gap). */
    CHECK(j1939_encode_dm1(&m, f.data, 8U) == 8U);
    CHECK(decode_j1939(&f, up) == 2U);
    CHECK(up[0].observable == OC_ACCEPT_DM1_RED_STOP && !up[0].value.gap && up[0].value.value == 0.0);
    CHECK(up[1].observable == OC_ACCEPT_DM1_SPN && up[1].value.gap);

    /* In FAULT: red stop lamp and the first DTC's SPN. */
    m.red_stop = J1939_LAMP_ON;
    m.n_dtc = 1U;
    m.dtc[0] = (J1939Dtc){ 520194U, 31U, 1U };
    CHECK(j1939_encode_dm1(&m, f.data, 8U) == 8U);
    CHECK(decode_j1939(&f, up) == 2U);
    CHECK(up[0].value.value == 1.0);
    CHECK(!up[1].value.gap && up[1].value.value == 520194.0);

    /* The engine's DM1 is not the DUT's. */
    f.id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, J1939_ADDR_ENGINE_1);
    CHECK(decode_j1939(&f, up) == 0U);
}

/* The vessel's telegraph (v0.6): its order, signed; intact only with the right checksum and the next counter. */
static void test_accept_me_telegraph(void) {
    oc_accept_init(&accept, OC_ACCEPT_DUT_DEFAULT, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    for (uint8_t k = 0U; k < 3U; k++) {
        const OcMeTelegraph t = { .order_valid = true, .speed_order_rpm = -70.0f, .reset = (k == 2U), .counter = k };
        J1939Frame f;
        oc_encode_me_telegraph(&t, OC_ACCEPT_DUT_DEFAULT, &f);
        CHECK(decode_j1939(&f, up) == 3U);
        CHECK(up[0].observable == OC_ACCEPT_ME_ORDER_RPM && !up[0].value.gap);
        CHECK_NEAR(up[0].value.value, -70.0, 0.005);
        CHECK(up[1].observable == OC_ACCEPT_ME_INTACT && up[1].value.value == 1.0);
        CHECK(up[2].observable == OC_ACCEPT_ME_RESET && up[2].value.value == ((k == 2U) ? 1.0 : 0.0));
    }
    /* the same counter again: not intact */
    const OcMeTelegraph again = { .order_valid = true, .speed_order_rpm = -70.0f, .counter = 2U };
    J1939Frame f;
    oc_encode_me_telegraph(&again, OC_ACCEPT_DUT_DEFAULT, &f);
    CHECK(decode_j1939(&f, up) == 3U && up[1].value.value == 0.0);
    /* a corrupted byte: not intact */
    const OcMeTelegraph next = { .order_valid = true, .speed_order_rpm = 50.0f, .counter = 3U };
    oc_encode_me_telegraph(&next, OC_ACCEPT_DUT_DEFAULT, &f);
    f.data[0] ^= 0x01U;
    CHECK(decode_j1939(&f, up) == 3U && up[1].value.value == 0.0);
    /* another sender's telegraph does not count */
    oc_encode_me_telegraph(&next, 0x28U, &f);
    CHECK(decode_j1939(&f, up) == 0U);
}

/* ------------------------------------------------------------ the power table */

#define SB 0x50U
static const uint8_t SETS[4] = { 0x00U, 0x01U, 0x02U, 0x03U };

static size_t decode_power(const J1939Frame *jf, OtkOracleUpdate *up) {
    OtkCanFrame f;
    oc_frame_to_otk(jf, &f);
    return oc_accept_decode_power(&accept, &f, up, OTK_ORACLE_MAX_OBSERVABLES);
}

/* The value of observable @p o among @p n updates; false if it is not there. */
static bool find(const OtkOracleUpdate *up, size_t n, OcAcceptPowerObservable o, OtkOracleValue *v) {
    for (size_t i = 0U; i < n; i++) {
        if (up[i].observable == (size_t)o) {
            *v = up[i].value;
            return true;
        }
    }
    return false;
}

static void test_power_table(void) {
    oc_accept_init_power(&accept, OC_ACCEPT_DUT_DEFAULT, SB, SETS, 4U, &accept_table);
    CHECK(accept_table.count == 15U);
    CHECK(accept_table.count <= OTK_ORACLE_MAX_OBSERVABLES);
    CHECK(accept_table.decode == oc_accept_decode_power);
    CHECK(strcmp(OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_P_EP_CLOSE_UNPERMITTED].name, "ep_close_unpermitted") == 0);
    CHECK(strcmp(OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_P_GEN_KW_SPREAD].name, "gen_kw_spread") == 0);
    CHECK(OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_P_BUS_HZ].stale == 500U * OTK_NS_PER_MS);
    CHECK(OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_P_BUS_HZ].fallback.gap);
    CHECK(OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_P_EP_INTACT].fallback.value == 1.0);
}

/* The switchboard's status and generators; the spread of the closed sets only. */
static void test_power_switchboard(void) {
    oc_accept_init_power(&accept, OC_ACCEPT_DUT_DEFAULT, SB, SETS, 4U, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    OtkOracleValue v;
    J1939Frame f;
    const OcEpGen g1 = { .generator = 1U, .kw_valid = true, .kw = 400.0f, .close_permitted = false };
    oc_encode_ep_gen(&g1, SB, &f);
    CHECK(decode_power(&f, up) == 0U); /* no status yet: no spread */
    const OcEpStatus st = {
        .bus_hz_valid = true, .bus_hz = 59.9f,
        .breaker = { OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_OPEN, OC_EP_BREAKER_CLOSING },
        .blackout = false, .shed = true, .overload = false, .load_valid = true, .load_kw = 812.5f,
        .event = { OC_EP_EVENT_NONE, OC_EP_EVENT_REVERSE_POWER, OC_EP_EVENT_REFUSED, OC_EP_EVENT_NONE },
    };
    oc_encode_ep_status(&st, SB, &f);
    const size_t n = decode_power(&f, up);
    CHECK(n == 8U);
    CHECK(find(up, n, OC_ACCEPT_P_BUS_HZ, &v) && !v.gap && v.value > 59.89 && v.value < 59.91);
    CHECK(find(up, n, OC_ACCEPT_P_BLACKOUT, &v) && v.value == 0.0);
    CHECK(find(up, n, OC_ACCEPT_P_SETS_CLOSED, &v) && v.value == 2.0);
    CHECK(find(up, n, OC_ACCEPT_P_SHED, &v) && v.value == 1.0);
    CHECK(find(up, n, OC_ACCEPT_P_LOAD_KW, &v) && v.value == 812.5);
    CHECK(find(up, n, OC_ACCEPT_P_REFUSED, &v) && v.value == 1.0);
    CHECK(find(up, n, OC_ACCEPT_P_TRIPPED, &v) && v.value == 1.0);
    CHECK(find(up, n, OC_ACCEPT_P_GEN_KW_SPREAD, &v) && v.gap); /* set 2 closed, its power not seen yet */
    const OcEpGen g2 = { .generator = 2U, .kw_valid = true, .kw = 430.0f, .close_permitted = false };
    oc_encode_ep_gen(&g2, SB, &f);
    CHECK(decode_power(&f, up) == 1U && up[0].observable == OC_ACCEPT_P_GEN_KW_SPREAD && !up[0].value.gap &&
          up[0].value.value == 30.0);
    const OcEpGen g3 = { .generator = 3U, .kw_valid = true, .kw = -50.0f, .close_permitted = true };
    oc_encode_ep_gen(&g3, SB, &f);
    CHECK(decode_power(&f, up) == 1U && up[0].value.value == 30.0); /* set 3 is open: not in the spread */
    oc_encode_ep_status(&st, 0x51U, &f);
    CHECK(decode_power(&f, up) == 0U); /* another switchboard */
}

/* The PMS's orders: intact, and a close the last OC_EP_GEN did not permit. */
static void test_power_orders(void) {
    oc_accept_init_power(&accept, OC_ACCEPT_DUT_DEFAULT, SB, SETS, 4U, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    OtkOracleValue v;
    J1939Frame f;
    const OcEpGen g1 = { .generator = 1U, .kw_valid = true, .kw = 0.0f, .close_permitted = true };
    const OcEpGen g2 = { .generator = 2U, .kw_valid = true, .kw = 0.0f, .close_permitted = false };
    oc_encode_ep_status(&(OcEpStatus){ .bus_hz_valid = true, .bus_hz = 60.0f }, SB, &f);
    (void)decode_power(&f, up);
    oc_encode_ep_gen(&g1, SB, &f);
    (void)decode_power(&f, up);
    oc_encode_ep_gen(&g2, SB, &f);
    (void)decode_power(&f, up);
    OcEpBreaker m = { .breaker = { OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                      .shed = OC_EP_ORDER_NONE,
                      .set = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE },
                      .counter = 4U };
    oc_encode_ep_breaker(&m, OC_ACCEPT_DUT_DEFAULT, &f);
    size_t n = decode_power(&f, up);
    CHECK(find(up, n, OC_ACCEPT_P_EP_INTACT, &v) && v.value == 1.0);
    CHECK(find(up, n, OC_ACCEPT_P_EP_CLOSE_UNPERMITTED, &v) && v.value == 0.0); /* set 1: permitted */
    m.breaker[0] = OC_EP_ORDER_NONE;
    m.breaker[1] = OC_EP_ORDER_ON;
    m.counter = 5U;
    oc_encode_ep_breaker(&m, OC_ACCEPT_DUT_DEFAULT, &f);
    n = decode_power(&f, up);
    CHECK(find(up, n, OC_ACCEPT_P_EP_CLOSE_UNPERMITTED, &v) && v.value == 1.0); /* set 2: not permitted */
    m.breaker[1] = OC_EP_ORDER_NONE;
    m.breaker[2] = OC_EP_ORDER_ON; /* set 3: never reported */
    m.counter = 7U;                /* skips 6 */
    oc_encode_ep_breaker(&m, OC_ACCEPT_DUT_DEFAULT, &f);
    n = decode_power(&f, up);
    CHECK(find(up, n, OC_ACCEPT_P_EP_CLOSE_UNPERMITTED, &v) && v.value == 1.0);
    CHECK(find(up, n, OC_ACCEPT_P_EP_INTACT, &v) && v.value == 0.0);
    oc_encode_ep_breaker(&m, 0x28U, &f);
    CHECK(decode_power(&f, up) == 0U); /* not the DUT's */
}

/* TSC1 to each set: its own counter; the lowest and highest of the speeds last requested. */
static void test_power_tsc1(void) { /* SR-28 */
    oc_accept_init_power(&accept, OC_ACCEPT_DUT_DEFAULT, SB, SETS, 4U, &accept_table);
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    OtkOracleValue v;
    const float rpm[4] = { 1810.0f, 1795.0f, 1800.0f, 1850.0f };
    for (uint8_t round = 0U; round < 2U; round++) {
        for (size_t i = 0U; i < 4U; i++) {
            const J1939Tsc1 m = { .override_mode = J1939_OVERRIDE_SPEED, .mode_priority = 3U,
                                  .requested_speed_valid = true, .requested_speed_rpm = rpm[i],
                                  .message_counter = round };
            J1939Frame f;
            j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, SETS[i], &f);
            const size_t n = decode_power(&f, up);
            CHECK(n == 3U);
            CHECK(find(up, n, OC_ACCEPT_P_TSC1_INTACT, &v) && v.value == 1.0); /* each set's counter moves by one */
        }
    }
    const J1939Tsc1 m = { .override_mode = J1939_OVERRIDE_SPEED, .mode_priority = 3U, .requested_speed_valid = true,
                          .requested_speed_rpm = 1700.0f, .message_counter = 1U }; /* set 1's counter repeated */
    J1939Frame f;
    j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, SETS[0], &f);
    const size_t n = decode_power(&f, up);
    CHECK(find(up, n, OC_ACCEPT_P_TSC1_INTACT, &v) && v.value == 0.0);
    CHECK(find(up, n, OC_ACCEPT_P_TSC1_MIN_RPM, &v) && v.value == 1700.0);
    CHECK(find(up, n, OC_ACCEPT_P_TSC1_MAX_RPM, &v) && v.value == 1850.0);
    j1939_encode_tsc1(&m, OC_ACCEPT_DUT_DEFAULT, 0x09U, &f);
    CHECK(decode_power(&f, up) == 0U); /* not a set */
}

/* ------------------------------------------------------------ the crane's table (v1.1.1) */

#define BENCH 0xFCU

static size_t decode_crane(const J1939Frame *jf, OtkOracleUpdate *up) {
    OtkCanFrame f;
    oc_frame_to_otk(jf, &f);
    return oc_accept_decode_crane(&accept, &f, up, OTK_ORACLE_MAX_OBSERVABLES);
}

/* The bench's OC_CRANE_SENSORS with @p load_t on a 30 m boom at 60 deg; returns the oracle's utilisation. */
static double crane_sensors(const CraneParams *p, double load_t) {
    const OcCraneSensors m = {
        .slew_valid = true, .slew_deg = 0.0f, .luff_valid = true, .luff_deg = 60.0f, .boom_valid = true,
        .boom_m = 30.0f, .rope_valid = true, .rope_m = 40.0f, .cylinder_valid = true,
        .cylinder_bar = (float)crane_cylinder_bar(p, 60.0 * 3.14159265358979323846 / 180.0, 30.0, load_t),
    };
    J1939Frame f;
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    oc_encode_crane_sensors(&m, BENCH, &f);
    CHECK(decode_crane(&f, up) == 1U && up[0].observable == OC_ACCEPT_C_SENS_UTIL_PCT && !up[0].value.gap);
    return up[0].value.value;
}

/* The DUT's OC_CRANE_VALVES with @p util_pct (a gap if negative); returns lmb_err_pct (-1 for a gap). */
static double crane_valves(double util_pct) {
    OcCraneValves m;
    memset(&m, 0, sizeof(m));
    m.utilisation_valid = (util_pct >= 0.0);
    m.utilisation_pct = (float)util_pct;
    m.lmb = OC_CRANE_LMB_NORMAL;
    J1939Frame f;
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    oc_encode_crane_valves(&m, OC_ACCEPT_DUT_DEFAULT, &f);
    const size_t n = decode_crane(&f, up);
    for (size_t i = 0U; i < n; i++) {
        if (up[i].observable == OC_ACCEPT_C_LMB_ERR_PCT) {
            return up[i].value.gap ? -1.0 : up[i].value.value;
        }
    }
    CHECK(false);
    return -2.0;
}

static void test_accept_crane_lmb_err(void) {
    const CraneParams *p = oc_bench_machine("crane")->crane;
    oc_accept_init_crane(&accept, OC_ACCEPT_DUT_DEFAULT, 0x00U, BENCH, p, &accept_table);
    CHECK(crane_valves(50.0) == -1.0); /* no sensors yet */
    const double u5 = crane_sensors(p, 5.0);
    const double u10 = crane_sensors(p, 10.0);
    const double u15 = crane_sensors(p, 15.0);
    CHECK(u5 > 0.0 && u15 < 125.0 && (u10 - u5) > 5.0 && (u15 - u10) > 5.0);
    /* OC_CRANE_VALVES carries 0.5 %/bit: within 0.25 % of the sensors the DUT computed from */
    CHECK(crane_valves(u15) <= 0.25);                   /* the last sensors */
    CHECK(crane_valves(u10) <= 0.25);                   /* the one before: not read yet */
    CHECK(fabs(crane_valves(u5) - (u10 - u5)) <= 0.25); /* two before: the nearer is still u10 */
    CHECK(crane_valves(-1.0) == -1.0);                  /* the DUT's not available */
}

/* ------------------------------------------------------------ free operation (v1.2) */

#define CAB 0x80U

/* OC_CRANE_LEVERS from @p src with every lever at @p pct: how many updates the crane's table makes of it. */
static size_t crane_levers_from(uint8_t src, float pct, OtkOracleUpdate *up) {
    OcCraneLevers m;
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        m.valid[i] = true;
        m.lever_pct[i] = pct;
    }
    J1939Frame f;
    oc_encode_crane_levers(&m, src, &f);
    return decode_crane(&f, up);
}

static void test_accept_crane_cab(void) {
    const CraneParams *p = oc_bench_machine("crane")->crane;
    OtkOracleUpdate up[OTK_ORACLE_MAX_OBSERVABLES];
    oc_accept_init_crane(&accept, OC_ACCEPT_DUT_DEFAULT, 0x00U, BENCH, p, &accept_table);
    CHECK(crane_levers_from(BENCH, 40.0f, up) == 3U && up[0].observable == OC_ACCEPT_C_LEVER_HOIST &&
          fabs(up[0].value.value - 40.0) < 0.01); /* without a cab, the bench's levers */
    CHECK(crane_levers_from(CAB, 60.0f, up) == 0U);

    oc_accept_init_crane(&accept, OC_ACCEPT_DUT_DEFAULT, 0x00U, BENCH, p, &accept_table);
    oc_accept_crane_levers_from(&accept, CAB);
    CHECK(crane_levers_from(BENCH, 40.0f, up) == 0U); /* the bench's no longer count */
    CHECK(!accept.levers_seen);
    CHECK(crane_levers_from(CAB, -25.0f, up) == 3U && up[1].observable == OC_ACCEPT_C_LEVER_LUFF &&
          !up[1].value.gap && fabs(up[1].value.value + 25.0) < 0.01);
    CHECK(accept.levers_seen && fabs((double)accept.lever[3] + 25.0) < 0.01);
    (void)crane_sensors(p, 10.0); /* the sensors still come from the bench */
    const OcCraneSensors m = { .luff_valid = true, .luff_deg = 60.0f, .boom_valid = true, .boom_m = 30.0f,
                               .cylinder_valid = true, .cylinder_bar = 100.0f };
    J1939Frame f;
    oc_encode_crane_sensors(&m, CAB, &f);
    CHECK(decode_crane(&f, up) == 0U); /* and only from it */
}

static OtkOracle stop_oracle; /* large: keep it off the stack */
static OcScenario stop_scenario;

static void test_accept_stop(void) {
    char err[200] = "";
    CHECK(oc_scenario_parse("time_s,signal,value\n0.0,key_on,1\n10.0,end,0\n", &stop_scenario, err, sizeof(err)));
    oc_accept_init_crane(&accept, OC_ACCEPT_DUT_DEFAULT, 0x00U, BENCH, oc_bench_machine("crane")->crane,
                         &accept_table);
    CHECK(otk_oracle_parse(&stop_oracle,
                           "id,from,until,tolerance_ms,condition,text\n"
                           "A,begin,end,0,dm1_red_stop == 0,the whole run\n"
                           "B,1.0,2.0,0,dm1_red_stop == 0,a window inside the run\n"
                           "C,5.0,end,0,dm1_red_stop == 0,a window that opens after the stop\n",
                           &accept_table, &stop_scenario, &OC_SIGNAL_TABLE, 10U * OTK_NS_PER_MS, err, sizeof(err)));
    OtkNs t = 0U;
    for (; t <= 3000U * OTK_NS_PER_MS; t += 10U * OTK_NS_PER_MS) {
        otk_oracle_step(&stop_oracle, t);
    }
    const OtkNs last = t - (10U * OTK_NS_PER_MS);
    CHECK(otk_oracle_failures(&stop_oracle) == 2U && otk_oracle_failed(&stop_oracle, "A")); /* not to its end */
    oc_accept_stop(&stop_oracle, last);
    CHECK(otk_oracle_failures(&stop_oracle) == 1U);
    CHECK(!otk_oracle_failed(&stop_oracle, "A") && !otk_oracle_failed(&stop_oracle, "B"));
    CHECK(otk_oracle_failed(&stop_oracle, "C")); /* never evaluated: it fails */
    CHECK(stop_oracle.criteria[0].until_ns == (int64_t)last && stop_oracle.criteria[1].until_ns == 2000000000LL);
}

int main(void) {
    RUN_TEST(test_accept_table);
    RUN_TEST(test_accept_me_telegraph);
    RUN_TEST(test_accept_dm1);
    RUN_TEST(test_accept_tsc1_speed_control);
    RUN_TEST(test_accept_tsc1_intact);
    RUN_TEST(test_accept_tsc1_released);
    RUN_TEST(test_accept_ignores_other_nodes);
    RUN_TEST(test_accept_engine);
    RUN_TEST(test_accept_pump_cmd);
    RUN_TEST(test_power_table);
    RUN_TEST(test_power_switchboard);
    RUN_TEST(test_power_orders);
    RUN_TEST(test_power_tsc1);
    RUN_TEST(test_accept_crane_lmb_err);
    RUN_TEST(test_accept_crane_cab);
    RUN_TEST(test_accept_stop);
    return check_report();
}
