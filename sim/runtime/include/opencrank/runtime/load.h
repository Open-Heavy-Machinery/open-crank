/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file load.h
 * @brief The load port (v0.7): the contract every load of a machine meets.
 *
 * Once per step, after the engines' control units have decided and before
 * their physics moves (ARCHITECTURE §4.6's step order), each load:
 *   - reads the engines it is coupled to, as they were before the step
 *     (OcLoadView: signed speed, the scenario's signals);
 *   - advances its own state by the bench's step;
 *   - writes the torque it puts on each engine it turns into torque[].
 * An engine is turned by at most one load, so a load assigns its engines'
 * torques and leaves the others alone. No I/O, no clock, no allocation,
 * deterministic.
 *
 * The kinds are a closed set, a tag and a union as the plant interface's
 * (D20): the hoist pump (on the engine that drives it, answering the
 * machine controller's command), the fixed-pitch propeller (v0.6), and the
 * electrical plant (v0.7, opencrank/elec.h: every engine of the machine, one
 * generator each), and the crane (v0.9, opencrank/crane.h: its four movements
 * on one pump, on the engine that drives it). Orders a load takes from the
 * device under test reach it through its own calls (oc_load_pump_command(),
 * oc_load_elec_breaker(), oc_load_elec_shed(), oc_load_crane_spools()),
 * as an engine's ECU takes TSC1.
 *
 * After v1.0 an external physics engine (MuJoCo first) is meant to enter
 * through this same port, *(planned)*: ARCHITECTURE §4.6, "The load port".
 */

#ifndef OPEN_CRANK_RUNTIME_LOAD_H
#define OPEN_CRANK_RUNTIME_LOAD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/crane.h>
#include <opencrank/elec.h>
#include <opencrank/loads/hydraulic_pump.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/runtime/signals.h>

/** @brief The most loads a machine has: a pump or the electrical plant, plus one propeller per engine. */
#define OC_LOAD_MAX (OC_SIG_MAX_ENGINES + 1U)

/** @brief What every load reads, as it was before the step. */
typedef struct {
    size_t n_engines;
    double rpm[OC_SIG_MAX_ENGINES]; /**< each engine's speed, signed (oc_engine_rpm()) */
    const OcSignals *sig;           /**< the scenario's signals */
} OcLoadView;

/** @brief The kinds of load. */
typedef enum {
    OC_LOAD_PUMP = 0,      /**< the hoist pump, sim/loads/src/hydraulic_pump.c */
    OC_LOAD_PROPELLER = 1, /**< a fixed-pitch propeller, sim/loads/src/propeller.c (v0.6) */
    OC_LOAD_ELEC = 2,      /**< the electrical plant, sim/elec/src/elec.c (v0.7) */
    OC_LOAD_CRANE = 3      /**< the crane, sim/crane/src/crane.c (v0.9) */
} OcLoadKind;

typedef struct {
    const HydraulicPumpParams *params;
    HydraulicPumpState state;
    double command_pct; /**< the displacement command it answers this step */
} OcLoadPump;

typedef struct {
    const PropellerParams *params;
} OcLoadPropeller;

typedef struct {
    const ElecParams *params;
    ElecState state;
    bool close_signal[ELEC_MAX_GENERATORS]; /**< elec.genN.close at the last step: an order on a change */
    bool shed_signal;                       /**< elec.shed at the last step */
} OcLoadElec;

typedef struct {
    const CraneParams *params;
    const HydraulicPumpParams *pump;
    CraneState state;
    double command_pct;          /**< the pump's displacement command it answers this step */
    double spool[CRANE_AXES];    /**< the spool commands it answers this step, -1 .. 1 */
    double pose_signal[CRANE_AXES]; /**< crane.pose.* at the last step: the pose is set on a change */
} OcLoadCrane;

/** @brief One load of a machine. */
typedef struct {
    OcLoadKind kind;
    size_t engine; /**< the pump's or the propeller's engine; the electrical plant turns engines 0 .. n-1 */
    union {
        OcLoadPump pump;
        OcLoadPropeller propeller;
        OcLoadElec elec;
        OcLoadCrane crane;
    } u;
} OcLoad;

void oc_load_init_pump(OcLoad *l, const HydraulicPumpParams *p, size_t engine);
void oc_load_init_propeller(OcLoad *l, const PropellerParams *p, size_t engine);
void oc_load_init_elec(OcLoad *l, const ElecParams *p);
void oc_load_init_crane(OcLoad *l, const CraneParams *p, const HydraulicPumpParams *pump, size_t engine);

/** @brief The pump's displacement command for the next step (the bench's, after its timeout). */
void oc_load_pump_command(OcLoad *l, double command_pct);

/** @brief The crane's spool commands for the next step (the bench's, after its timeout), -1 .. 1 each. */
void oc_load_crane_spools(OcLoad *l, const double spool[CRANE_AXES]);

/** @brief An order to the switchboard: close or open generator @p i's breaker. */
void oc_load_elec_breaker(OcLoad *l, size_t i, bool close);

/** @brief An order to the switchboard: shed (true) or restore (false) the non-essential load. */
void oc_load_elec_shed(OcLoad *l, bool shed);

/** @brief Advances the load by @p dt_ms and assigns the torque on each engine it turns. */
void oc_load_step(OcLoad *l, const OcLoadView *v, uint32_t dt_ms, double torque[OC_SIG_MAX_ENGINES]);

#endif /* OPEN_CRANK_RUNTIME_LOAD_H */
