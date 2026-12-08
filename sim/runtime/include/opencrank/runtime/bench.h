/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file bench.h
 * @brief The simulated machine as seen from the CAN bus.
 *
 * The bench owns the machine's engines (engine.h: each a plant, its control
 * unit and what it says on the bus) and what is around them: the loads they
 * turn (the hoist pump, the propeller), the operator's or the bridge's panel,
 * the links and time. It hands the frames a Level 1 device under test sends
 * to the engines (TSC1, OC_ME_TELEGRAPH) or takes them itself (OC_PUMP_CMD),
 * advances the physics by one fixed step, and returns the frames the
 * simulated machine transmits (EEC1, ET1, EFL/P1, DM1 or OC_ME_STATUS through
 * each engine's link; OC_OPERATOR or OC_ME_BRIDGE directly).
 *
 * Engines (v0.5): a machine has one or more (OcBenchConfig.engines), up to
 * four since v0.7. Engine A (index 0) answers to the unprefixed signals
 * (key_on, fault.engine_*, fault.link.engine.*), engine B (index 1) to
 * engine2.*, engines C and D to engine3.* and engine4.*. Only the engine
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
 * no engines[] and no pump. Its one engine is a two-stroke (engine.h, kind
 * OC_ENGINE_TWO_STROKE) on the engine link, with the propeller on its shaft;
 * the bench sends the bridge lever's OC_ME_BRIDGE directly.
 *
 * The machine crane (v0.9): the crane's plant behind the load port
 * (OC_LOAD_CRANE) turns the pump on engine A. The bench sends the operator's
 * OC_CRANE_LEVERS with the operator panel and the crane's OC_CRANE_SENSORS
 * every sensors_period_ms, directly, and takes the controller's
 * OC_CRANE_VALVES from the mc link; a stale spool command counts as zero
 * after pump_cmd_timeout_ms, as the pump's does.
 *
 * Free operation (v1.2): after oc_bench_set_cab(), the bench sends neither
 * OC_OPERATOR nor OC_CRANE_LEVERS; another node on the bus, a cab, does. Only
 * the runners on a real or virtual bus offer it (--cab), on a machine with a
 * crane; everything else the bench sends stays.
 *
 * The machine crane_mj (v1.1): the machine crane with crane_external set, so
 * its crane is OC_LOAD_EXTERNAL: the hydraulics here, the mechanics a peer's
 * over open-tick's co-simulation link. The runner attaches the exchange
 * (oc_bench_attach_external()) and stops the run when
 * oc_bench_external_failed() says the peer failed; with no peer attached the
 * first step fails.
 *
 * The machine power (v0.7): four engines, each a generator set, and the
 * electrical plant behind the load port (load.h). With `switchboard` set the
 * switchboard is on the bus (switchboard.h): it takes the PMS's OC_EP_BREAKER
 * from the mc link and sends OC_EP_STATUS and OC_EP_GEN through its own link.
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

#include <opencrank/crane.h>
#include <opencrank/j1939.h>
#include <opencrank/loads/hydraulic_pump.h>
#include <opencrank/runtime/engine.h>
#include <opencrank/runtime/load.h>
#include <opencrank/runtime/scenario.h>
#include <opencrank/runtime/signals.h>
#include <opencrank/runtime/switchboard.h>
#include <opencrank/runtime/vessel.h>
#include <opentick/framelog.h>
#include <opentick/link.h>
#include <opentick/player.h>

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
#define OC_BENCH_MAX_ENGINES 4U

/** @brief Room for the frames one bench step puts on the bus: a runner's tx array. The machine power sends
 *         17 at a whole second (four engines' EEC1, EFL/P1, ET1 and DM1, and the switchboard's status). */
#define OC_BENCH_TX_MAX 32U

/**
 * @brief The NAME the bench claims the controller's address 0x27 with, on
 *        test.mc_address_claim: the reference controller's (MC_NAME_DEFAULT)
 *        with identity number 0, so it is the lower and wins.
 */
#define OC_BENCH_TEST_CLAIM_NAME 0x30001E00FFE00000ULL

/** @brief The address it claims: the reference controller's. */
#define OC_BENCH_TEST_CLAIM_ADDRESS 0x27U

/** @brief What the bench simulates, and how. */
typedef struct OcBenchConfig {
    const OcBenchEngine *engines;   /**< engine A first */
    size_t n_engines;               /**< 1 .. OC_BENCH_MAX_ENGINES; 0 for the vessel */
    const OcVesselConfig *vessel;   /**< the machine vessel (v0.6): its engine instead of engines[]; NULL otherwise */
    bool address_claiming;          /**< the engines claim their addresses (J1939-81) */
    const HydraulicPumpParams *pump; /**< NULL: no hoist pump (vessel, power) */
    const ElecParams *elec;          /**< the electrical plant (v0.7): one generator per engine; NULL otherwise */
    const OcSwitchboardBus *switchboard; /**< the switchboard on the bus (v0.7 step 3), with elec; NULL: not on the bus */
    const CraneParams *crane;        /**< the crane's plant (v0.9), on the pump's engine with `pump` as its pump; NULL otherwise */
    uint32_t step_ms;               /**< physics step */
    uint32_t pump_cmd_timeout_ms;   /**< a stale pump command counts as zero (solenoid de-energised) */
    uint32_t eec1_period_ms;
    uint32_t eflp1_period_ms;
    uint32_t et1_period_ms;
    uint32_t operator_period_ms;
    uint32_t dm1_period_ms;         /**< DM1 is sent this often, and at once when it changes */
    bool crane_external;            /**< v1.1: the crane's mechanics are a peer's (OC_LOAD_EXTERNAL); false in every profile */
} OcBenchConfig;

/**
 * @brief Seeds of the links' PRNGs (jitter). Fixed, so a scenario with jitter
 *        gives the same trace on every run.
 */
#define OC_BENCH_LINK_MC_SEED 1U
#define OC_BENCH_LINK_ENGINE_SEED 2U

/** @brief The reference configuration: one d936la6, the hoist pump (profiles/machines/single.yml). */
extern const OcBenchConfig OC_BENCH_SINGLE;

typedef struct {
    const OcBenchConfig *cfg;
    OcSignals sig;               /**< operator, environment and fault-injection inputs */
    OtkPlayer player;            /**< optional scenario: drives sig over time */

    OcEngine engine[OC_BENCH_MAX_ENGINES]; /**< engine A is engine[0]; the vessel's one engine too */
    bool test_claim_was_on;      /**< test.mc_address_claim at the last step: its claim goes out on 0 -> 1 */
    size_t n_engines;
    OcLoad loads[OC_LOAD_MAX];   /**< the machine's loads, behind the load port (load.h), stepped in this order */
    size_t n_loads;

    uint32_t t_ms;               /**< simulated time at the start of the next step */
    double pump_cmd_pct;         /**< last received displacement command */
    bool pump_cmd_seen;
    uint32_t pump_cmd_ms;
    double pump_cmd_applied_pct; /**< command actually applied (after timeout) */
    double load_torque_nm;       /**< total load torque applied in the last step */
    double crane_spool_pct[4];   /**< the crane's last received spool commands (OC_CRANE_VALVES), v0.9 */
    bool crane_valves_seen;
    uint32_t crane_valves_ms;

    bool cab;                    /**< v1.2: a cab sends OC_OPERATOR and OC_CRANE_LEVERS, not the bench (oc_bench_set_cab()) */

    uint32_t rx_frames;          /**< frames accepted from the device under test */
    uint32_t rx_dropped;         /**< frames dropped by fault.mc_tx_lost */

    /**
     * Transport faults (opentick/link.h), driven by the fault.link.* signals.
     * mc: what the controller sends to the machine (TSC1, OC_PUMP_CMD), applied
     * in oc_bench_rx(). Each engine's link (OcEngine.link): what that
     * engine sends to the controller, applied in oc_bench_step(); the operator
     * panel's frames do not pass through it. No filters: a fault applies to
     * every frame of its direction. With no fault set, every link is transparent.
     */
    OtkLink mc_link;

    OcSwitchboard switchboard;   /**< the switchboard on the bus (v0.7 step 3), when cfg->switchboard is set */
    OcSignals engine_sig;        /**< with a switchboard: sig with the sets' panels applied, what the engines see
                                      (v0.7 step 4); unused otherwise, where the engines see sig itself */

    /* Frame log (optional): the bus times of the frames in the mc link. */
    OtkFrameLog *frames;
    OcBenchInFlight mc_in_flight[OTK_CAN_QUEUE_MAX];
    size_t mc_in_flight_n;
} OcBench;

void oc_bench_init(OcBench *b, const OcBenchConfig *cfg);

/** @brief Lets a scenario drive the signals. Events apply at the start of the step they fall in. */
void oc_bench_set_scenario(OcBench *b, const OcScenario *s);

/**
 * @brief Checks a cab's address against the machine (v1.2): the machine must have a crane, and the address must
 *        not be the bench's (OC_ADDR_BENCH) or one of its engines'.
 * @return NULL when the cab may be there, else the sentence to print.
 */
const char *oc_bench_cab_check(const OcBenchConfig *cfg, uint8_t cab);

/**
 * @brief Free operation (v1.2): from now on the bench sends neither OC_OPERATOR nor OC_CRANE_LEVERS; a cab on
 *        the bus does. Call before the first step, after oc_bench_cab_check() agreed.
 */
void oc_bench_set_cab(OcBench *b);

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

/** @brief The machine's name for reports: engine A's plant. */
const char *oc_bench_name(const OcBench *b);

/** @brief The kind of the machine's engines (all of one kind): it decides the device under test's protocol. */
OcEngineKind oc_bench_machine_kind(const OcBenchConfig *cfg);

/** @brief The hoist pump's state, or NULL if the machine has no pump. */
const HydraulicPumpState *oc_bench_pump(const OcBench *b);

/** @brief The crane (v0.9) behind the load port, the external one's included (v1.1), or NULL if the machine has none. */
const OcLoadCrane *oc_bench_crane(const OcBench *b);

/** @brief The external crane (v1.1) behind the load port, or NULL if the machine has none. */
const OcLoadExternal *oc_bench_external(const OcBench *b);

/** @brief Gives the external crane (v1.1) its exchange with the peer; no effect on a machine without one. */
void oc_bench_attach_external(OcBench *b, OcExternalExchange exchange, void *ctx);

/** @brief True once the external crane's exchange has failed: the run must stop (the runner names why). */
bool oc_bench_external_failed(const OcBench *b);

/** @brief The electrical plant's state (v0.7), or NULL if the machine has none. */
const ElecState *oc_bench_elec(const OcBench *b);

/** @brief The switchboard on the bus (v0.7 step 3), or NULL if the machine has none. */
const OcSwitchboard *oc_bench_switchboard(const OcBench *b);

/** @brief Simulated time in seconds. */
double oc_bench_time_s(const OcBench *b);

#endif /* OPEN_CRANK_RUNTIME_BENCH_H */
