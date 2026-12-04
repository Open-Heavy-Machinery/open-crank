/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file vessel.h
 * @brief The machine `vessel` (v0.6): one two-stroke engine (s50me) with its
 *        engine control system, driving a fixed-pitch propeller. This header
 *        holds its configuration, the C type of its profile; the engine runs
 *        on the bench through the plant interface (engine.h, kind
 *        OC_ENGINE_TWO_STROKE), and the bench turns the propeller and sends
 *        the bridge's lever.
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

#include <stdint.h>

#include <opencrank/engine_ecs.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/plants/two_stroke.h>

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

#endif /* OPEN_CRANK_RUNTIME_VESSEL_H */
