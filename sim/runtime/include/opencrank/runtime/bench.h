/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file bench.h
 * @brief The simulated machine as seen from the CAN bus.
 *
 * The bench owns the machine's engines (each a plant and a simulated engine
 * ECU) and the hoist pump. It decodes the frames a Level 1 device under test
 * sends (TSC1, OC_PUMP_CMD), advances the physics by one fixed step, and
 * returns the frames the simulated machine transmits (EEC1, ET1, EFL/P1, DM1,
 * OC_OPERATOR).
 *
 * Engines (v0.5): a machine has one or more (OcBenchConfig.engines). Engine
 * A (index 0) answers to the unprefixed signals (key_on, fault.engine_*,
 * fault.link.engine.*), engine B (index 1) to engine2.*. Only the engine
 * with drives_pump turns the hoist pump. Each engine has its own plant, ECU,
 * link, DM1 and, on a machine with address_claiming, its own J1939-81 claim
 * (docs/bus-interface.md, "Address claiming"): at key-on it sends Address
 * Claimed for its address, waits 250 ms before anything else, answers a
 * Request for Address Claimed, and on a conflict the higher NAME sends Cannot
 * Claim and stays silent until key-off.
 *
 * test.mc_address_claim (v0.5): on its rising edge the bench sends one
 * Address Claimed for 0x27 with OC_BENCH_TEST_CLAIM_NAME, lower than the
 * reference controller's NAME, as another node taking its address would.
 *
 * The machine vessel (v0.6, vessel.h): a configuration with `vessel` set has
 * no engines[] and no pump; the bench hands its frames and its steps to
 * vessel.c, sends the engine's OC_ME_STATUS through the engine link and the
 * bridge lever's OC_ME_BRIDGE directly. Built beside the four-stroke machines
 * on purpose; the plant interface is extracted later (ROADMAP v0.6).
 *
 * Time: the bench owns simulated time as an integer millisecond count and
 * never reads a clock. Whoever calls oc_bench_step() decides how fast time
 * passes: a free-running loop (tests, CI), a wall-clock-paced loop (SIL demo)
 * or, later, an emulator (virtual time).
 *
 * Frame log (open-tick framelog.h): with oc_bench_set_frame_log(), the bench
 * writes the rows it can complete itself: every frame from the device under
 * test (delivered or lost on the mc link, or dropped by fault.mc_tx_lost),
 * and every machine frame lost on the engine link. The frames it puts on the
 * bus (oc_bench_step_ex()) come with an OcBenchTxInfo; the runner writes
 * their rows once it knows when they were on the bus.
 */

#ifndef OPEN_CRANK_RUNTIME_BENCH_H
#define OPEN_CRANK_RUNTIME_BENCH_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/engine_ecu.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/l2/plant_l2.h>
#include <opencrank/loads/hydraulic_pump.h>
#include <opencrank/plant.h>
#include <opencrank/runtime/scenario.h>
#include <opencrank/runtime/signals.h>
#include <opencrank/runtime/vessel.h>
#include <opencrank/j1939_diag_tx.h>
#include <opentick/framelog.h>
#include <opentick/link.h>
#include <opentick/player.h>

/** @brief What the bench simulates, and how. */
/** @brief What the frame log needs about a frame the bench puts on the bus. */
typedef struct {
    OtkNs t;             /**< logical time: the step that sent it (it may have waited in the engine link) */
    const char *link;    /**< "engine", or NULL (operator panel, test frame: no link) */
    OtkFrameFault fault; /**< OTK_FRAME_OK or OTK_FRAME_CORRUPT */
} OcBenchTxInfo;

/** @brief A frame from the device under test in the mc link, with its bus time. */
typedef struct {
    OtkNs pushed;
    uint32_t id;
    OtkNs t_bus;
} OcBenchInFlight;

/** @brief The most engines a machine may have. */
#define OC_BENCH_MAX_ENGINES 2U

/** @brief How long an engine waits after its Address Claimed before anything else [ms] (J1939-81). */
#define OC_BENCH_CLAIM_WAIT_MS 250U

/**
 * @brief The NAME the bench claims the controller's address 0x27 with, on
 *        test.mc_address_claim: the reference controller's (MC_NAME_DEFAULT)
 *        with identity number 0, so it is the lower and wins.
 */
#define OC_BENCH_TEST_CLAIM_NAME 0x30001E00FFE00000ULL

/** @brief The address it claims: the reference controller's. */
#define OC_BENCH_TEST_CLAIM_ADDRESS 0x27U

/** @brief One engine of a machine. */
typedef struct {
    const PlantParams *plant;
    const EngineEcuParams *ecu;     /**< its source_address is replaced by address */
    const OcL2Params *level2;       /**< NULL: no Level 2 numbers (SIL only) */
    uint8_t address;                /**< preferred source address */
    J1939Name name;                 /**< its J1939 NAME */
    bool drives_pump;               /**< this engine turns the hoist pump */
} OcBenchEngine;

typedef struct {
    const OcBenchEngine *engines;   /**< engine A first */
    size_t n_engines;               /**< 1 .. OC_BENCH_MAX_ENGINES; 0 for the vessel */
    const OcVesselConfig *vessel;   /**< the machine vessel (v0.6): its engine instead of engines[]; NULL otherwise */
    bool address_claiming;          /**< the engines claim their addresses (J1939-81) */
    const HydraulicPumpParams *pump;
    uint32_t step_ms;               /**< physics step */
    uint32_t pump_cmd_timeout_ms;   /**< a stale pump command counts as zero (solenoid de-energised) */
    uint32_t eec1_period_ms;
    uint32_t eflp1_period_ms;
    uint32_t et1_period_ms;
    uint32_t operator_period_ms;
    uint32_t dm1_period_ms;         /**< DM1 is sent this often, and at once when it changes */
} OcBenchConfig;

/**
 * @brief Seeds of the links' PRNGs (jitter). Fixed, so a scenario with jitter
 *        gives the same trace on every run.
 */
#define OC_BENCH_LINK_MC_SEED 1U
#define OC_BENCH_LINK_ENGINE_SEED 2U

/** @brief The reference configuration: one d936la6, the hoist pump (profiles/machines/single.yml). */
extern const OcBenchConfig OC_BENCH_SINGLE;

/** @brief An engine's J1939-81 claim. */
typedef enum {
    OC_CLAIM_NONE = 0, /**< key off, or a machine without claiming */
    OC_CLAIM_WAITING,  /**< Address Claimed sent; silent until OC_BENCH_CLAIM_WAIT_MS have passed */
    OC_CLAIM_CLAIMED,  /**< holds its address */
    OC_CLAIM_LOST      /**< sent Cannot Claim: silent until key-off */
} OcClaimState;

/** @brief One engine of the bench: its physics, its ECU, its link and what it sends. */
typedef struct {
    const OcBenchEngine *cfg;
    EngineEcuParams ecu_params;   /**< cfg->ecu, with this engine's address */
    uint64_t name;                /**< cfg->name, packed */
    PlantState plant;
    EngineEcu ecu;
    OtkLink link;                 /**< engine -> controller (fault.link.engine.* or fault.link.engine2.*) */
    const char *link_name;        /**< "engine" or "engine2", for the frame log */

    uint32_t tsc1_rejected;       /**< TSC1 refused by the ECU: wrong checksum or repeated counter (SPN 4207/4206) */
    bool tsc1_counter_seen;
    uint8_t tsc1_counter;         /**< message counter of the last TSC1 accepted */

    /* J1939-81 (machines with address_claiming) */
    OcClaimState claim;
    uint32_t claim_ms;            /**< when its first Address Claimed went out */
    bool key_was_on;
    bool claim_due;               /**< send Address Claimed at the next step (a Request, a conflict won) */
    bool cannot_claim_due;        /**< send Cannot Claim at the next step */

    /* Its DM1 (fault.engine_dtc_* or engine2.fault.engine_dtc_*): what was last sent, and a BAM in progress. */
    bool dm1_sent;
    bool dm1_red;
    bool dm1_amber;
    bool dm1_pending;                        /**< a DM1 is due but a BAM is still being sent */
    J1939Frame bam[J1939_TP_MAX_PACKETS + 1U];
    uint8_t bam_n;                           /**< frames of the BAM in progress (TP.CM included) */
    uint8_t bam_next;                        /**< next one to send */
    uint32_t bam_next_ms;                    /**< when */
} OcBenchEngineSim;

typedef struct {
    const OcBenchConfig *cfg;
    OcSignals sig;               /**< operator, environment and fault-injection inputs */
    OtkPlayer player;            /**< optional scenario: drives sig over time */

    OcBenchEngineSim engine[OC_BENCH_MAX_ENGINES]; /**< engine A is engine[0] */
    bool test_claim_was_on;      /**< test.mc_address_claim at the last step: its claim goes out on 0 -> 1 */
    size_t n_engines;
    HydraulicPumpState pump;

    uint32_t t_ms;               /**< simulated time at the start of the next step */
    double pump_cmd_pct;         /**< last received displacement command */
    bool pump_cmd_seen;
    uint32_t pump_cmd_ms;
    double pump_cmd_applied_pct; /**< command actually applied (after timeout) */
    double load_torque_nm;       /**< total load torque applied in the last step */

    uint32_t rx_frames;          /**< frames accepted from the device under test */
    uint32_t rx_dropped;         /**< frames dropped by fault.mc_tx_lost */

    /**
     * Transport faults (opentick/link.h), driven by the fault.link.* signals.
     * mc: what the controller sends to the machine (TSC1, OC_PUMP_CMD), applied
     * in oc_bench_rx(). Each engine's link (OcBenchEngineSim.link): what that
     * engine sends to the controller, applied in oc_bench_step(); the operator
     * panel's frames do not pass through it. No filters: a fault applies to
     * every frame of its direction. With no fault set, every link is transparent.
     */
    OtkLink mc_link;

    /* The machine vessel (v0.6): its engine, and the link of what it sends. */
    OcVesselSim vessel;
    OtkLink vessel_link;

    /* Frame log (optional): the bus times of the frames in the mc link. */
    OtkFrameLog *frames;
    OcBenchInFlight mc_in_flight[OTK_CAN_QUEUE_MAX];
    size_t mc_in_flight_n;
} OcBench;

void oc_bench_init(OcBench *b, const OcBenchConfig *cfg);

/** @brief Lets a scenario drive the signals. Events apply at the start of the step they fall in. */
void oc_bench_set_scenario(OcBench *b, const OcScenario *s);

/** @brief True once the scenario's `end` time is reached (never true without a scenario or `end`). */
bool oc_bench_scenario_done(const OcBench *b);

/**
 * @brief Hands the bench one frame received from the device under test. It
 *        passes through the mc link: with no fault set it applies at once.
 */
void oc_bench_rx(OcBench *b, const J1939Frame *f);

/**
 * @brief oc_bench_rx(), with the time the frame was on the bus (@p t_bus,
 *        or OTK_FRAMELOG_NO_TIME) for the frame log.
 */
void oc_bench_rx_at(OcBench *b, const J1939Frame *f, OtkNs t_bus);

/**
 * @brief Advances the simulated machine by one step.
 * @return number of frames written to @p tx (at most @p cap) to put on the bus.
 */
size_t oc_bench_step(OcBench *b, J1939Frame *tx, size_t cap);

/**
 * @brief oc_bench_step(), and for each frame in @p tx what the frame log
 *        needs (@p info, @p cap entries; may be NULL).
 */
size_t oc_bench_step_ex(OcBench *b, J1939Frame *tx, OcBenchTxInfo *info, size_t cap);

/**
 * @brief Writes the bench's rows (see above) into @p log, or stops if NULL.
 *        The log's step must be the bench's. Set it before the first step.
 */
void oc_bench_set_frame_log(OcBench *b, OtkFrameLog *log);

/**
 * @brief Frames lost because a link's line was full (opentick/link.h). Not a
 *        fault the scenario asked for: a run with any is broken.
 */
uint32_t oc_bench_link_overflows(const OcBench *b);

/** @brief An engine's source address while it holds one, else J1939_ADDR_NULL (lost, or key off with claiming). */
uint8_t oc_bench_engine_address(const OcBench *b, size_t i);

/** @brief The machine named @p name ("single", "twin", ...), or NULL. */
const OcBenchConfig *oc_bench_machine(const char *name);

/** @brief The machines oc_bench_machine() knows, comma-separated, for usage messages. */
const char *oc_bench_machine_names(void);

/** @brief The machine's name for reports: engine A's plant, or the vessel's. */
const char *oc_bench_name(const OcBench *b);

/** @brief Simulated time in seconds. */
double oc_bench_time_s(const OcBench *b);

#endif /* OPEN_CRANK_RUNTIME_BENCH_H */
