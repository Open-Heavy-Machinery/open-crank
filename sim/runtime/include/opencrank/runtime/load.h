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
 * An external mechanics (v1.1, OC_LOAD_EXTERNAL): the crane's hydraulics stay
 * here (crane.h, crane_hyd_step()) and a peer process computes its mechanics
 * (MuJoCo, open-crane's ohm_cosim.py), in lockstep over open-tick's
 * co-simulation link. The load never does I/O itself: the runner gives it an
 * exchange (oc_load_external_attach()), one call per step, and checks
 * oc_load_external_failed() after each step. What crosses each step is
 * OC_EXTERNAL_TO_PEER and OC_EXTERNAL_TO_BENCH below (ARCHITECTURE §4.6).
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
    OC_LOAD_CRANE = 3,     /**< the crane, sim/crane/src/crane.c (v0.9) */
    OC_LOAD_EXTERNAL = 4   /**< the crane's hydraulics here, its mechanics a peer's (v1.1), sim/runtime/src/load_external.c */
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
    bool external;               /**< v1.1: its mechanics are a peer's (OC_LOAD_EXTERNAL); cylinder_bar is the peer's */
} OcLoadCrane;

/**
 * @brief The values the bench sends the peer each step (v1.1), in this order, named as in the protocol's
 *        HELLO (open-tick docs/cosim-protocol.md). Per movement, a speed target (the spool times the share
 *        times the full speed, 0 when stalled) and the largest force its actuator may give (relief minus the
 *        margin, times its displacement, while it raises its load; OC_EXTERNAL_HOLD_FACTOR times relief while
 *        a brake valve holds it); the hook's mass and the falls; the pose to start from (crane.pose.*, or the
 *        crane's start pose), which the peer sets at step 0 and on each change. Units: m/s and N of a single
 *        line (hoist; > 0 raises the hook), rad/s and N·m (luff; > 0 raises the boom), m/s and N (tele; > 0
 *        extends it), rad/s and N·m (slew; > 0 anticlockwise from above); t; falls; m of rope, deg, m, deg.
 */
enum {
    OC_EXT_HOIST_SPEED = 0, OC_EXT_HOIST_FMAX, OC_EXT_LUFF_SPEED, OC_EXT_LUFF_FMAX, OC_EXT_TELE_SPEED,
    OC_EXT_TELE_FMAX, OC_EXT_SLEW_SPEED, OC_EXT_SLEW_FMAX, OC_EXT_HOOK_T, OC_EXT_REEVING, OC_EXT_POSE_ROPE_M,
    OC_EXT_POSE_LUFF_DEG, OC_EXT_POSE_BOOM_M, OC_EXT_POSE_SLEW_DEG, OC_EXT_N_TO_PEER
};

/**
 * @brief The values the peer sends back each step, after it has advanced one bench step: per movement its
 *        position, its speed and its actuator's force (same units and signs as above; the rope paid out and
 *        the pull are a single line's: the peer turns its hook's hang and its rope's tension into them with
 *        the falls); the hook's offset from the boom's head, along the boom's horizontal direction (dx) and
 *        across it (dy, > 0 to the left), and its height above the ground.
 */
enum {
    OC_EXT_ROPE_M = 0, OC_EXT_LUFF_RAD, OC_EXT_BOOM_M, OC_EXT_SLEW_RAD, OC_EXT_HOIST_M_S, OC_EXT_LUFF_RAD_S,
    OC_EXT_BOOM_M_S, OC_EXT_SLEW_RAD_S, OC_EXT_HOIST_N, OC_EXT_LUFF_NM, OC_EXT_TELE_N, OC_EXT_SLEW_NM,
    OC_EXT_HOOK_DX_M, OC_EXT_HOOK_DY_M, OC_EXT_HOOK_Z_M, OC_EXT_N_TO_BENCH
};

/** @brief The names of the values above, for the protocol's HELLO. */
extern const char *const OC_EXTERNAL_TO_PEER[OC_EXT_N_TO_PEER];
extern const char *const OC_EXTERNAL_TO_BENCH[OC_EXT_N_TO_BENCH];

/** @brief A brake valve holds an overrunning load up to this times relief (an estimate, docs/parameters.md). */
#define OC_EXTERNAL_HOLD_FACTOR 1.5

/**
 * @brief One exchange with the peer: sends OC_EXT_N_TO_PEER values, fills OC_EXT_N_TO_BENCH. False on any
 *        error, which ends the run (the runner names it).
 */
typedef bool (*OcExternalExchange)(void *ctx, const double *to_peer, double *to_bench);

typedef struct {
    OcLoadCrane crane;           /**< the hydraulics' state and the joints as the peer last gave them */
    double pose[CRANE_AXES];     /**< the pose sent to the peer: the crane's start, then crane.pose.* on a change */
    double force[CRANE_AXES];    /**< the peer's actuator forces after the last step: N (single line), N·m, N, N·m */
    double hook_dx_m;            /**< the hook's offset from the boom's head, along the boom (the sway) */
    double hook_dy_m;            /**< across the boom */
    double hook_z_m;             /**< the hook's height above the ground */
    OcExternalExchange exchange; /**< NULL: no peer attached, and the first step fails */
    void *ctx;
    bool failed;                 /**< an exchange failed: the run must stop */
} OcLoadExternal;

/** @brief One load of a machine. */
typedef struct {
    OcLoadKind kind;
    size_t engine; /**< the pump's or the propeller's engine; the electrical plant turns engines 0 .. n-1 */
    union {
        OcLoadPump pump;
        OcLoadPropeller propeller;
        OcLoadElec elec;
        OcLoadCrane crane;
        OcLoadExternal external;
    } u;
} OcLoad;

void oc_load_init_pump(OcLoad *l, const HydraulicPumpParams *p, size_t engine);
void oc_load_init_propeller(OcLoad *l, const PropellerParams *p, size_t engine);
void oc_load_init_elec(OcLoad *l, const ElecParams *p);
void oc_load_init_crane(OcLoad *l, const CraneParams *p, const HydraulicPumpParams *pump, size_t engine);

/** @brief The crane with its mechanics a peer's (v1.1); attach the peer before the first step. */
void oc_load_init_external(OcLoad *l, const CraneParams *p, const HydraulicPumpParams *pump, size_t engine);

/** @brief Gives an external load its exchange with the peer (the runner's, over open-tick's link). */
void oc_load_external_attach(OcLoad *l, OcExternalExchange exchange, void *ctx);

/** @brief True once an external load's exchange has failed (or it had none): the run must stop. */
bool oc_load_external_failed(const OcLoad *l);

/** @brief The crane of a crane or an external load (its state, its params), or NULL for any other kind. */
const OcLoadCrane *oc_load_crane(const OcLoad *l);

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
