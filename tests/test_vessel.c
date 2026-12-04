/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_vessel.c
 * @brief The machine vessel on the bench (v0.6): a corrupted order is not
 *        obeyed (SR-19), an unpowered control system hears nothing, the
 *        engine's status goes out every 100 ms through the engine link and
 *        stops with fault.engine_tx_lost, the lever every 100 ms, and the
 *        bench's step is the profile's.
 */

#include <string.h>

#include "check.h"
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/runtime/bench.h>

static OcBench bench;

static const OcBenchConfig *vessel(void) {
    const OcBenchConfig *c = oc_bench_machine("vessel");
    CHECK(c != NULL && c->vessel != NULL);
    return c;
}

static J1939Frame telegraph(float rpm, uint8_t counter) {
    const OcMeTelegraph t = { .order_valid = true, .speed_order_rpm = rpm, .counter = counter };
    J1939Frame f;
    oc_encode_me_telegraph(&t, OC_ADDR_MACHINE_CTRL, &f);
    return f;
}

/* Steps for @p ms; counts the frames of each kind it sends. */
static void run(uint32_t ms, int *status, int *bridge) {
    for (uint32_t t = 0; t < ms; t += bench.cfg->step_ms) {
        J1939Frame tx[16];
        const size_t n = oc_bench_step(&bench, tx, 16U);
        for (size_t i = 0; i < n; i++) {
            OcMeStatus s;
            OcMeBridge b;
            if (oc_decode_me_status(&tx[i], &s)) {
                (*status)++;
                CHECK(j1939_id_source(tx[i].id) == bench.cfg->vessel->engine_address);
            } else if (oc_decode_me_bridge(&tx[i], &b)) {
                (*bridge)++;
                CHECK(j1939_id_source(tx[i].id) == OC_ADDR_BENCH);
            }
        }
    }
}

static void test_step_is_the_profiles(void) {
    const OcBenchConfig *c = vessel();
    CHECK(c->step_ms == c->vessel->step_ms);
    CHECK(c->n_engines == 0U && c->pump == NULL);
}

/* SR-19 */
static void test_corrupted_order_not_obeyed(void) {
    oc_bench_init(&bench, vessel());
    bench.sig.key_on = true;
    int status = 0;
    int bridge = 0;
    run(100U, &status, &bridge);

    J1939Frame f = telegraph(60.0f, 0U);
    oc_bench_rx(&bench, &f);
    CHECK(bench.engine[0].two.telegraph_accepted == 1U);
    CHECK(bench.engine[0].two.ecs.order_held_rpm == 60.0);

    f = telegraph(120.0f, 1U);
    f.data[0] ^= 0x01U; /* one bit changed on the way */
    oc_bench_rx(&bench, &f);
    CHECK(bench.engine[0].two.telegraph_rejected == 1U);
    CHECK(bench.engine[0].two.ecs.order_held_rpm == 60.0); /* still the last valid order */
    CHECK(bench.rx_frames == 1U);
}

/* An unpowered control system hears nothing. */
static void test_unpowered_hears_nothing(void) {
    oc_bench_init(&bench, vessel());
    const J1939Frame f = telegraph(60.0f, 0U);
    oc_bench_rx(&bench, &f);
    CHECK(bench.engine[0].two.telegraph_accepted == 0U);
    CHECK(bench.engine[0].two.telegraph_rejected == 1U);
    CHECK(!bench.engine[0].two.ecs.order_seen);
}

static void test_status_and_lever_every_100_ms(void) {
    oc_bench_init(&bench, vessel());
    bench.sig.key_on = true;
    int status = 0;
    int bridge = 0;
    run(1000U, &status, &bridge);
    CHECK(status == 10);
    CHECK(bridge == 10);

    bench.sig.fault_engine_tx_lost = true;
    status = 0;
    bridge = 0;
    run(1000U, &status, &bridge);
    CHECK(status == 0);
    CHECK(bridge == 10); /* the lever is the bench's, not the engine's */

    bench.sig.fault_engine_tx_lost = false;
    bench.sig.key_on = false;
    status = 0;
    run(1000U, &status, &bridge);
    CHECK(status == 0); /* unpowered: silent */
}

/* The bench's own faults on the engine: the lube-oil pumps, the jacket water's reading, the receiver. */
static void test_engine_faults(void) {
    oc_bench_init(&bench, vessel());
    bench.sig.key_on = true;
    int status = 0;
    int bridge = 0;
    run(5000U, &status, &bridge);
    CHECK(bench.engine[0].two.plant.oil_pressure_kpa > 200.0);
    bench.sig.fault_lube_oil_pumps = true;
    run(5000U, &status, &bridge);
    CHECK(bench.engine[0].two.plant.oil_pressure_kpa < 50.0);
    bench.sig.fault_coolant_c = 97.0;
    run(100U, &status, &bridge);
    CHECK(bench.engine[0].two.ecs.slowdown);
    bench.sig.fault_start_air_lost = true;
    run(100U, &status, &bridge);
    CHECK(bench.engine[0].two.plant.receiver_bar < 1.0);
}

int main(void) {
    RUN_TEST(test_step_is_the_profiles);
    RUN_TEST(test_corrupted_order_not_obeyed);
    RUN_TEST(test_unpowered_hears_nothing);
    RUN_TEST(test_status_and_lever_every_100_ms);
    RUN_TEST(test_engine_faults);
    return check_report();
}
