/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file load_external.h
 * @brief The external load's step (v1.1), inside the runtime: load.c calls it.
 *        The public contract is OC_LOAD_EXTERNAL in opencrank/runtime/load.h.
 */

#ifndef OPEN_CRANK_RUNTIME_LOAD_EXTERNAL_H
#define OPEN_CRANK_RUNTIME_LOAD_EXTERNAL_H

#include <opencrank/runtime/load.h>

void oc_load_external_init(OcLoadExternal *e, const CraneParams *p, const HydraulicPumpParams *pump);

/** @brief One step: the hydraulics, one exchange with the peer, the state. @return the pump's torque [Nm]. */
double oc_load_external_step(OcLoadExternal *e, const OcSignals *sig, double engine_rpm, double dt);

#endif /* OPEN_CRANK_RUNTIME_LOAD_EXTERNAL_H */
