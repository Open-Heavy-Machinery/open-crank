/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file vessel.h
 * @brief The machine `vessel` (v0.6): one two-stroke engine (s50me) with its
 *        engine control system, driving a fixed-pitch propeller. Built
 *        beside the four-stroke machines on purpose (ROADMAP v0.6: the plant
 *        interface is extracted from both afterwards); the bench (bench.h)
 *        hands its work here when its configuration names a vessel.
 *
 * On the bus (docs/bus-interface.md, "The two-stroke engine's control
 * interface"): the engine control system receives OC_ME_TELEGRAPH and sends
 * OC_ME_STATUS through the engine link; the bench sends OC_ME_BRIDGE (the
 * lever). An OC_ME_TELEGRAPH whose checksum does not match is ignored and
 * counted (docs/safety.md, SR-19).
 *
 * Signals (signals.h): key_on powers the control system; lever_rpm and
 * bridge_reset are the bridge's; local_control, local_order_rpm and
 * local_reset the engine room's; prop.heavy_factor and prop.emergence the
 * sea's; fault.lube_oil_pumps, fault.coolant_c and fault.start_air_lost the
 * engine's faults; fault.engine_tx_lost, fault.mc_tx_lost and the links'
 * faults as on the other machines.
 */

#ifndef OPEN_CRANK_RUNTIME_VESSEL_H
#define OPEN_CRANK_RUNTIME_VESSEL_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/engine_ecs.h>
#include <opencrank/j1939.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/plants/two_stroke.h>
#include <opencrank/runtime/signals.h>

/** @brief What the machine `vessel` is made of (profiles/machines/vessel.yml). */
typedef struct {
    const TwoStrokeParams *plant;
    const EngineEcsParams *ecs;
    const PropellerParams *propeller;
    uint8_t engine_address;      /**< the engine control system's source address */
    uint32_t step_ms;            /**< physics step */
    uint32_t status_period_ms;   /**< OC_ME_STATUS */
    uint32_t bridge_period_ms;   /**< OC_ME_BRIDGE */
} OcVesselConfig;

/** @brief The machine `vessel`'s state. */
typedef struct {
    TwoStrokeState plant;
    EngineEcs ecs;
    TwoStrokeInputs cmd;          /**< what the control system commanded in the last step */
    double load_torque_nm;        /**< the propeller's torque in the last step */
    uint32_t telegraph_accepted;  /**< valid orders handed to the control system */
    uint32_t telegraph_rejected;  /**< orders refused: wrong checksum (SR-19), or the control system unpowered */
} OcVesselSim;

void oc_vessel_init(OcVesselSim *v, const OcVesselConfig *cfg);

/**
 * @brief A frame from the device under test, as the engine control system
 *        receives it. @return true if it was an OC_ME_TELEGRAPH (accepted or not).
 */
bool oc_vessel_rx(OcVesselSim *v, const OcSignals *sig, const J1939Frame *f);

/** @brief One step of the engine control system, the propeller and the plant. */
void oc_vessel_step(OcVesselSim *v, const OcVesselConfig *cfg, const OcSignals *sig, uint32_t step_ms);

/** @brief The engine's OC_ME_STATUS for its current state. */
void oc_vessel_status_frame(const OcVesselSim *v, const OcVesselConfig *cfg, J1939Frame *f);

/** @brief The propeller's heavy-running factor for @p sig: prop.heavy_factor, or the heavy curve's when it is 0. */
double oc_vessel_heavy_factor(const OcVesselConfig *cfg, const OcSignals *sig);

#endif /* OPEN_CRANK_RUNTIME_VESSEL_H */
