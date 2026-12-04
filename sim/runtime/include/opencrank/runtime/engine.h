/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine.h
 * @brief The plant interface (v0.6): what the bench needs from any engine.
 *
 * An engine on the bench is a plant, its control unit and what it says on
 * the bus. The bench owns the machine around it: the scenario's signals, the
 * links, the loads it turns, the operator's or the bridge's panel, and time.
 * Two kinds of engine exist, extracted from the code that ran both side by
 * side (ROADMAP v0.6; ARCHITECTURE §4.6 and D20):
 *
 * | Kind | Plant | Control unit | From the device under test | To it |
 * |---|---|---|---|---|
 * | OC_ENGINE_FOUR_STROKE | plant.h (d936la6, d9508a7) | engine_ecu.h, the J1939 engine ECU | TSC1 (and J1939-81) | EEC1, EFL/P1, ET1, DM1 (and J1939-81) |
 * | OC_ENGINE_TWO_STROKE  | two_stroke.h (s50me) | engine_ecs.h, the ME-style control system | OC_ME_TELEGRAPH | OC_ME_STATUS |
 *
 * Every step the bench calls, for each engine and in this order:
 * 1. oc_engine_control(): the control unit reads its sensors and the
 *    scenario's signals, and decides (fuel, starter or start air, blowers);
 * 2. the bench computes the machine's loads at oc_engine_rpm();
 * 3. oc_engine_physics(): the plant moves one step under that load;
 * 4. oc_engine_transmit(): the frames due now enter the engine's link.
 * Frames from the device under test reach it through oc_engine_rx(), and
 * network management that other nodes put on the bus through oc_engine_hear().
 *
 * Why a tag and a union, not a table of function pointers: the bench holds
 * its engines by value (no allocation), so it must know every kind's state
 * to store it, and a new kind is a change to this file whatever the dispatch;
 * the compiler then names every switch that misses it (-Wswitch). The state
 * stays typed: tests and traces read a four-stroke's ECU or a two-stroke's
 * control system by name, not through a void pointer.
 */

#ifndef OPEN_CRANK_RUNTIME_ENGINE_H
#define OPEN_CRANK_RUNTIME_ENGINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/engine_ecs.h>
#include <opencrank/engine_ecu.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag_tx.h>
#include <opencrank/l2/plant_l2.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/plant.h>
#include <opencrank/plants/two_stroke.h>
#include <opencrank/runtime/signals.h>
#include <opencrank/runtime/vessel.h>
#include <opentick/framelog.h>
#include <opentick/link.h>

struct OcBenchConfig;

/** @brief The kinds of engine the bench can run. */
typedef enum {
    OC_ENGINE_FOUR_STROKE = 0, /**< four-stroke plant and J1939 engine ECU */
    OC_ENGINE_TWO_STROKE = 1   /**< two-stroke plant and ME-style engine control system */
} OcEngineKind;

/** @brief One four-stroke engine of a machine, as its profile gives it (profiles/machines/). */
typedef struct {
    const PlantParams *plant;
    const EngineEcuParams *ecu;     /**< its source_address is replaced by address */
    const OcL2Params *level2;       /**< NULL: no Level 2 numbers (SIL only) */
    uint8_t address;                /**< preferred source address */
    J1939Name name;                 /**< its J1939 NAME */
    bool drives_pump;               /**< this engine turns the hoist pump */
} OcBenchEngine;

/** @brief How long an engine waits after its Address Claimed before anything else [ms] (J1939-81). */
#define OC_BENCH_CLAIM_WAIT_MS 250U

/** @brief A four-stroke engine's J1939-81 claim. */
typedef enum {
    OC_CLAIM_NONE = 0, /**< key off, or a machine without claiming */
    OC_CLAIM_WAITING,  /**< Address Claimed sent; silent until OC_BENCH_CLAIM_WAIT_MS have passed */
    OC_CLAIM_CLAIMED,  /**< holds its address */
    OC_CLAIM_LOST      /**< sent Cannot Claim: silent until key-off */
} OcClaimState;

/**
 * @brief A four-stroke engine on the bench: its physics, its ECU and what it
 *        sends. Engine A (index 0) answers to the unprefixed signals, engine
 *        B (index 1) to engine2.*, C and D to engine3.* and engine4.* (bench.h).
 */
typedef struct {
    const OcBenchEngine *cfg;
    const struct OcBenchConfig *machine; /**< its periods (EEC1, EFL/P1, ET1, DM1) and address_claiming */
    size_t index;                 /**< 0 engine A, 1 engine B, …: which signals it answers to */
    EngineEcuParams ecu_params;   /**< cfg->ecu, with this engine's address */
    uint64_t name;                /**< cfg->name, packed */
    PlantState plant;
    EngineEcu ecu;
    EngineEcuOutputs ecu_out;     /**< what the ECU decided in the last step */

    uint32_t tsc1_rejected;       /**< TSC1 refused by the ECU: wrong checksum or repeated counter (SPN 4207/4206) */
    bool tsc1_counter_seen;
    uint8_t tsc1_counter;         /**< message counter of the last TSC1 accepted */

    /* J1939-81 (machines with address_claiming) */
    OcClaimState claim;
    uint32_t claim_ms;            /**< when its first Address Claimed went out */
    bool key_was_on;
    bool claim_due;               /**< send Address Claimed at the next step (a Request, a conflict won) */
    bool cannot_claim_due;        /**< send Cannot Claim at the next step */

    /* Its DM1 (fault.engine_dtc_* or engineN.fault.engine_dtc_*): what was last sent, and a BAM in progress. */
    bool dm1_sent;
    bool dm1_red;
    bool dm1_amber;
    bool dm1_pending;                        /**< a DM1 is due but a BAM is still being sent */
    J1939Frame bam[J1939_TP_MAX_PACKETS + 1U];
    uint8_t bam_n;                           /**< frames of the BAM in progress (TP.CM included) */
    uint8_t bam_next;                        /**< next one to send */
    uint32_t bam_next_ms;                    /**< when */
} OcFourStrokeSim;

/**
 * @brief A two-stroke engine on the bench (the machine vessel, vessel.h): its
 *        plant and its engine control system.
 */
typedef struct {
    const OcVesselConfig *cfg;
    TwoStrokeState plant;
    EngineEcs ecs;
    TwoStrokeInputs cmd;          /**< what the control system commanded in the last step, and the load */
    double load_torque_nm;        /**< the load in the last step (the propeller's) */
    uint32_t telegraph_accepted;  /**< valid orders handed to the control system */
    uint32_t telegraph_rejected;  /**< orders refused: wrong checksum (SR-19), or the control system unpowered */
} OcTwoStrokeSim;

/** @brief An engine on the bench, of either kind. */
typedef struct {
    OcEngineKind kind;
    const char *link_name;              /**< "engine", "engine2", "engine3" or "engine4", for the frame log */
    OtkLink link;                       /**< what the engine sends to the device under test; the bench sets its faults */
    bool drives_pump;                   /**< the machine's hoist pump is on this engine */
    const PropellerParams *propeller;   /**< the propeller on this engine's shaft, or NULL */
    union {
        OcFourStrokeSim four;           /**< kind OC_ENGINE_FOUR_STROKE */
        OcTwoStrokeSim two;             /**< kind OC_ENGINE_TWO_STROKE */
    };
} OcEngine;

/**
 * @brief Starts a four-stroke engine: engine @p index of @p machine. The
 *        link is the bench's to initialise.
 */
void oc_engine_init_four_stroke(OcEngine *e, const OcBenchEngine *cfg, size_t index,
                                const struct OcBenchConfig *machine);

/** @brief Starts the two-stroke engine of the machine vessel. The link is the bench's to initialise. */
void oc_engine_init_two_stroke(OcEngine *e, const OcVesselConfig *cfg);

/**
 * @brief A frame from the device under test, as the engine's control unit
 *        receives it.
 * @param accepted incremented for each order the control unit took
 * @return true if it was this kind's order frame (TSC1, OC_ME_TELEGRAPH),
 *         taken or not; nothing else reads it then.
 */
bool oc_engine_rx(OcEngine *e, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted);

/**
 * @brief Network management another node put on the bus (J1939-81's Address
 *        Claimed and Request). Only a four-stroke on a machine with claiming
 *        acts on it.
 */
void oc_engine_hear(OcEngine *e, const J1939Frame *f);

/** @brief The control unit reads its sensors and @p sig, and decides for this step. */
void oc_engine_control(OcEngine *e, const OcSignals *sig, uint32_t step_ms);

/** @brief Shaft speed [rpm], signed for a reversing engine: the speed the loads turn at. */
double oc_engine_rpm(const OcEngine *e);

/** @brief The plant moves one step of @p dt seconds under @p load_nm (resistive when positive with speed). */
void oc_engine_physics(OcEngine *e, double load_nm, double dt);

/**
 * @brief The frames due at @p t_ms enter the engine's link. A frame the link
 *        loses at once is written to @p log (may be NULL).
 */
void oc_engine_transmit(OcEngine *e, const OcSignals *sig, uint32_t t_ms, OtkFrameLog *log);

/** @brief The plant's name, for reports. */
const char *oc_engine_name(const OcEngine *e);

/** @brief The source address the engine holds, or J1939_ADDR_NULL (lost, or key off with claiming). */
uint8_t oc_engine_address(const OcEngine *e);

#endif /* OPEN_CRANK_RUNTIME_ENGINE_H */
