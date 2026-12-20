/* SPDX-License-Identifier: Apache-2.0 */
/*
 * The board's way out of bus-off (platforms/stm32g4/board/bus_off.h, F-170):
 * the decision the firmware takes from FDCAN_PSR.BO and FDCAN_CCCR.INIT, with
 * no register. On the board, docs/measurements/2026-12-19-bus-off/.
 */
#include "bus_off.h"

#include "check.h"

/* SR-44 */
static void test_on_the_bus_nothing_to_do(void) {
    OcBusOff s = { 0 };
    for (int i = 0; i < 100; i++) {
        CHECK(oc_bus_off_step(&s, false, false) == OC_BUS_OFF_NONE);
    }
    CHECK(s.count == 0U);
    /* INIT set by software at start-up, not bus-off: left alone */
    CHECK(oc_bus_off_step(&s, false, true) == OC_BUS_OFF_NONE);
    CHECK(s.count == 0U);
}

/* SR-44 */
static void test_bus_off_is_left_once(void) {
    OcBusOff s = { 0 };
    /* the FDCAN goes bus-off and sets INIT: drop the frames, clear INIT, count it */
    CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_ENTERED);
    CHECK(s.count == 1U);
    /* the cleared INIT has not reached the CAN clock domain yet: clear it again, not a second bus-off */
    CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_CLEAR);
    CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_CLEAR);
    CHECK(s.count == 1U);
    /* the recovery sequence runs (BO until it ends): nothing to do, nothing dropped */
    for (int i = 0; i < 1000; i++) {
        CHECK(oc_bus_off_step(&s, true, false) == OC_BUS_OFF_NONE);
    }
    /* back on the bus */
    CHECK(oc_bus_off_step(&s, false, false) == OC_BUS_OFF_NONE);
    CHECK(s.count == 1U);
}

/* SR-44 */
static void test_every_bus_off_is_counted(void) {
    OcBusOff s = { 0 };
    for (uint32_t k = 1U; k <= 5U; k++) {
        CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_ENTERED);
        CHECK(oc_bus_off_step(&s, true, false) == OC_BUS_OFF_NONE);
        CHECK(oc_bus_off_step(&s, false, false) == OC_BUS_OFF_NONE);
        CHECK(s.count == k);
    }
}

/* SR-44 */
static void test_bus_off_again_during_recovery_is_new(void) {
    /* A second bus-off is told from the first by BO clearing in between. After a recovery the error counters
     * start at 0, and a new bus-off needs 32 errors or more (each an error frame, milliseconds at 250 kbit/s),
     * while the main loop looks every few microseconds: it sees BO clear. Should it not, the second is taken
     * as the first: INIT is cleared again, not counted twice. */
    OcBusOff s = { 0 };
    CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_ENTERED);
    CHECK(oc_bus_off_step(&s, true, false) == OC_BUS_OFF_NONE);
    CHECK(oc_bus_off_step(&s, true, true) == OC_BUS_OFF_CLEAR);
    CHECK(s.count == 1U);
}

int main(void) {
    RUN_TEST(test_on_the_bus_nothing_to_do);
    RUN_TEST(test_bus_off_is_left_once);
    RUN_TEST(test_every_bus_off_is_counted);
    RUN_TEST(test_bus_off_again_during_recovery_is_new);
    return check_report();
}
