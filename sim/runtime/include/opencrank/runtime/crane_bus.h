/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file crane_bus.h
 * @brief The bench's half of the crane messages (v0.9, opencrank/oc_crane_msgs.h):
 *        it sends OC_CRANE_LEVERS and OC_CRANE_SENSORS and reads OC_CRANE_VALVES.
 *        Host code, beside the controller's half in portable/j1939, with the
 *        same layout; tests/test_crane_msgs.c checks each half against the other.
 */

#ifndef OPEN_CRANK_RUNTIME_CRANE_BUS_H
#define OPEN_CRANK_RUNTIME_CRANE_BUS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/runtime/load.h>

void oc_encode_crane_levers(const OcCraneLevers *m, uint8_t src, J1939Frame *f);
void oc_encode_crane_sensors(const OcCraneSensors *m, uint8_t src, J1939Frame *f);
bool oc_decode_crane_valves(const J1939Frame *f, OcCraneValves *m);

/** @brief OC_CRANE_SENSORS from the crane's state, from the bench's address: the Level 1 bench's and Level 2's. */
void oc_crane_sensors_of(const OcLoadCrane *c, J1939Frame *f);

#endif /* OPEN_CRANK_RUNTIME_CRANE_BUS_H */
