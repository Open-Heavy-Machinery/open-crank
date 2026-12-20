/* SPDX-License-Identifier: Apache-2.0 */
/*
 * Leaving bus-off without a reset (F-170, docs/safety.md SR-44): the decision
 * only, with no register, so that the host can test it (tests/test_bus_off.c).
 * The firmware reads the two bits, acts on the answer and writes the registers.
 *
 * In bus-off the FDCAN stops and sets its own INIT bit (RM0440, "Error
 * management"). Once the CPU clears INIT, the FDCAN waits for 129 x 11
 * consecutive recessive bits and rejoins the bus, its error counters reset.
 * Clearing INIT reaches the CAN clock domain with a delay, so the next look
 * can still see it set: that is the same bus-off, to be cleared again, not a
 * new one.
 */
#ifndef OC_STM32G4_BUS_OFF_H
#define OC_STM32G4_BUS_OFF_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    OC_BUS_OFF_NONE = 0, /* on the bus, or the recovery sequence is running: nothing to do */
    OC_BUS_OFF_ENTERED,  /* a new bus-off: drop every frame waiting to be sent, then clear INIT */
    OC_BUS_OFF_CLEAR     /* the same bus-off, INIT still read set: clear INIT again */
} OcBusOffAction;

typedef struct {
    bool recovering; /* this bus-off was seen and INIT cleared */
    uint32_t count;  /* bus-offs since start */
} OcBusOff;

/* bo: FDCAN_PSR.BO; init: FDCAN_CCCR.INIT. Call every pass of the main loop. */
static inline OcBusOffAction oc_bus_off_step(OcBusOff *s, bool bo, bool init) {
    if (!bo) {
        s->recovering = false;
        return OC_BUS_OFF_NONE;
    }
    if (!init) {
        return OC_BUS_OFF_NONE; /* INIT cleared: the recovery sequence is running */
    }
    if (s->recovering) {
        return OC_BUS_OFF_CLEAR;
    }
    s->recovering = true;
    s->count++;
    return OC_BUS_OFF_ENTERED;
}

#endif /* OC_STM32G4_BUS_OFF_H */
