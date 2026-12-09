/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file machine_ctrl.h
 * @brief Reference Level 1 machine controller. Portable: no I/O, no clock,
 *        no allocation, float only. This is the code meant for the STM32.
 *
 * The platform feeds it every received frame and calls mc_step() every
 * period; it sends whatever frames mc_step() returns. Time is a millisecond
 * counter supplied by the caller (wrap-safe).
 *
 * States:
 *
 *   WAIT_ENGINE --(fresh EEC1, speed >= running for run_confirm)--> RUN
 *   RUN --(EEC1 timeout | overspeed | stall | override not honoured)--> FAULT
 *   FAULT --(fault-reset button or mc_clear_fault())--> WAIT_ENGINE
 *
 * In RUN it asks the engine for the operator's target speed through TSC1
 * (speed control, slew-limited) and passes the hoist lever to the pump.
 * Outside RUN it releases the override (TSC1 override disabled, so the
 * engine returns to its own idle governor) and commands zero displacement.
 *
 * It reports its own faults as DM1 (PGN 65226) from its source address,
 * every MC_DM1_PERIOD_MS from the first mc_step(): in FAULT the red stop
 * lamp is on and the one DTC is SPN MC_DM1_SPN_BASE + the McFault number,
 * FMI MC_DM1_FMI, occurrence count 1; outside FAULT every lamp is off and
 * there is no active DTC. The controller keeps one fault, so its DM1 is
 * always one frame.
 *
 * J1939-81 (v0.5, McParams.address_claiming; docs/bus-interface.md, "Address
 * claiming"). Off, the controller commands engine_address, as before v0.5.
 * On:
 *   - at its first mc_step() it sends a Request for Address Claimed to
 *     global, then Address Claimed for source_address with its NAME, and
 *     sends nothing else for MC_CLAIM_WAIT_MS (answers to a Request apart);
 *   - its engine is the address of the last Address Claimed carrying
 *     engine_name. Until then, or once that NAME sends Cannot Claim or
 *     another NAME claims that address, the engine is unbound: EEC1 and DM1
 *     from nowhere count, it sends no TSC1 and commands the pump to 0, and
 *     in RUN it goes to FAULT (MC_FAULT_ENGINE_ADDRESS_LOST);
 *   - another NAME claiming source_address: a higher one gets Address
 *     Claimed again; a lower one wins, and the controller sends Cannot Claim
 *     and then nothing else (TSC1, pump, DM1) until it is restarted. It
 *     stays in FAULT (MC_FAULT_OWN_ADDRESS_LOST), which no fault reset clears.
 *
 * The machine crane (v0.9, McParams.crane; docs/bus-interface.md, "The
 * crane's interface"). The levers come from OC_CRANE_LEVERS (OC_OPERATOR's
 * hoist lever is ignored), and the controller sends OC_CRANE_VALVES with
 * each TSC1. Its calibration of the crane (each movement's full-speed flow,
 * the pump's displacement, the luffing cylinder, the boom and the load
 * chart) is its own, inside machine_ctrl.c. Each step, in RUN:
 *   - the load moment limiter (LMB) computes the load on the hook from the
 *     luffing cylinder's pressure, the angle and the length
 *     (OC_CRANE_SENSORS), and the radius from the angle and the length, as
 *     LICCON does, and compares the load with its chart at that length and
 *     radius. From 90 % it warns; from 100 %, or with its sensors stale, it
 *     cuts the movements that increase the load moment: hoisting up, luffing
 *     down and telescoping out. Slewing, lowering the hook, luffing up and
 *     telescoping in stay allowed (BAL 4.01, 4.02 §1.1). A movement it cut
 *     stays cut until its lever returns to the dead band, even once the
 *     utilisation falls back under 100 % (SR-43, F-144);
 *   - speed with flow: the speed request is at least the speed at which the
 *     pump gives the flow the levers ask for, up to flow_rpm_max (LICCON's
 *     "additional speed control when adjusting the diesel engine rpm");
 *   - flow sharing: the flow it commands is the lowest of the flow asked for,
 *     the flow the pump gives at EEC1's speed under the pump limit (limp-home,
 *     anti-stall, the power cap with the crane's pump), and the ramp; every
 *     spool is its lever times that flow over the flow asked for, so no spool
 *     exceeds its lever and none goes to zero while its lever is held
 *     (docs/safety.md, SR-38 to SR-41);
 *   - easing down at a release (v1.0, F-102, SR-42): a lever moving towards 0
 *     is followed down at most at 100 %/s, so a released movement's flow
 *     comes off engine A within 1 s instead of at once; a lost lever, the
 *     LMB's cut and FAULT are not eased, and speed with flow follows the
 *     levers themselves;
 *   - OC_PUMP_CMD carries the commanded flow as the pump's displacement at
 *     EEC1's speed.
 * Outside RUN every spool is 0.
 *
 * API (docs/api.md): the functions, MC_STEP_MAX_FRAMES, McParams with
 * MC_DEFAULT_PARAMS, and the context rules of docs/porting.md are open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 * The fields of McCtx are storage, not contract: never rely on them.
 */

#ifndef OPEN_CRANK_MACHINE_CTRL_H
#define OPEN_CRANK_MACHINE_CTRL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_msgs.h>

#define MC_DM1_PERIOD_MS 1000U /**< the controller's DM1 is sent this often */
#define MC_DM1_SPN_BASE 520192U /**< 0x7F000, start of J1939's proprietary SPN range; SPN = this + McFault */
#define MC_DM1_FMI 31U          /**< FMI 31: condition exists */
#define MC_CLAIM_WAIT_MS 250U   /**< after its Address Claimed, nothing else is sent for this long (J1939-81) */
/** @brief The most frames one mc_step() sends (the crane's). */
enum { MC_STEP_MAX_FRAMES = 5 };

/** @brief The reference controller's NAME: identity 3, manufacturer code 2047,
 *         function 30 (management computer #1), industry group 3 (construction);
 *         every other field 0. Values and sources: docs/bus-interface.md. */
#define MC_NAME_DEFAULT 0x30001E00FFE00003ULL
/** @brief Its engine's NAME: engine A of the two-engine machines (profiles/machines/twin.yml). */
#define MC_ENGINE_NAME_DEFAULT 0x30000000FFE00001ULL

/** @brief The controller's state. */
typedef enum {
    MC_STATE_WAIT_ENGINE = 0, /**< waiting for the engine to run (running_rpm for run_confirm_ms) */
    MC_STATE_RUN,             /**< the engine runs: the controller commands it and the pump */
    MC_STATE_FAULT            /**< a fault: the safe state is sent until the operator's fault reset (MC_FAULT_OWN_ADDRESS_LOST: until restarted) */
} McState;

/** @brief Why the controller is in FAULT. */
typedef enum {
    MC_FAULT_NONE = 0,            /**< no fault */
    MC_FAULT_ENGINE_STATUS_LOST,  /**< no valid EEC1 within eec1_timeout_ms */
    MC_FAULT_OVERSPEED,           /**< engine speed above overspeed_rpm */
    MC_FAULT_STALL,               /**< engine speed fell below stall_rpm while in RUN */
    MC_FAULT_OVERRIDE_REJECTED,   /**< EEC1 SPN 1483 does not show this controller in control */
    MC_FAULT_WATCHDOG_RESET,      /**< the platform restarted after its watchdog fired (mc_init_after_watchdog) */
    MC_FAULT_ENGINE_RED_STOP,     /**< the engine's DM1 shows its red stop lamp */
    MC_FAULT_ENGINE_ADDRESS_LOST, /**< J1939-81: no address carries the engine's NAME any more (v0.5) */
    MC_FAULT_OWN_ADDRESS_LOST     /**< J1939-81: another NAME won source_address; never on the bus, the controller is silent (v0.5) */
} McFault;

/** @brief Points of the engine's full-load curve in McParams (the power cap). */
#define MC_FULL_LOAD_POINTS 6U

/** @brief Controller configuration. Provenance: docs/parameters.md. */
typedef struct {
    uint8_t source_address;         /**< this controller's address */
    uint8_t engine_address;         /**< its engine's address (without address_claiming) */
    uint32_t eec1_timeout_ms;       /**< in RUN, no valid EEC1 for this long: MC_FAULT_ENGINE_STATUS_LOST */
    uint32_t operator_timeout_ms;   /**< no OC_OPERATOR for this long: the target falls to idle and the hoist command to 0 */
    uint32_t run_confirm_ms;        /**< the engine speed stays above running_rpm this long before RUN */
    uint32_t override_confirm_ms;   /**< time allowed for EEC1's SPN 1483 to show this controller in control */
    float running_rpm;              /**< the engine counts as running above this speed */
    float stall_rpm;                /**< in RUN, a speed below this is MC_FAULT_STALL */
    float overspeed_rpm;            /**< in RUN, a speed above this is MC_FAULT_OVERSPEED */
    float request_min_rpm;          /**< the lowest speed requested in TSC1 */
    float request_max_rpm;          /**< the highest speed requested in TSC1 */
    float slew_rpm_per_s;           /**< the requested speed moves at most this fast */
    float limp_rpm;                 /**< limp-home: requested speed at most this while the engine's amber lamp is on */
    float limp_pump_pct;            /**< limp-home: pump command at most this */
    float limp_pump_rate_pct_per_s; /**< how fast the pump limit moves in and out of limp-home */
    bool address_claiming;          /**< J1939-81: claim source_address and follow the engine by NAME */
    uint64_t name;                  /**< this controller's NAME (address_claiming) */
    uint64_t engine_name;           /**< its engine's NAME (address_claiming); engine_address is then unused */
    /* v0.8: the pump is limited so that the engine does not stall (docs/safety.md, SR-36, SR-37). */
    float work_rpm;                 /**< while the lever asks for flow, the speed request is at least this (0: off) */
    float as_on_rpm;                /**< anti-stall: engaged when the request exceeds EEC1's speed by more than this */
    float as_off_rpm;               /**< anti-stall: released when the deficit falls below this (hysteresis) */
    float as_down_pct_per_s;        /**< anti-stall: how fast its limit falls while engaged */
    float as_up_pct_per_s;          /**< anti-stall: how fast its limit recovers once released */
    float as_floor_pct;             /**< anti-stall: the lowest its limit goes */
    float pump_rate_pct_per_s;      /**< the pump command rises at most this fast (falls at once) */
    float pump_full_torque_nm;      /**< the pump's torque at full displacement and relief pressure (power cap) */
    float full_load_rpm[MC_FULL_LOAD_POINTS]; /**< the engine's full-load curve: speeds, rising */
    float full_load_nm[MC_FULL_LOAD_POINTS];  /**< brake torque at each speed (power cap) */
    /* v0.9: the machine crane. */
    bool crane;                     /**< the crane's levers, spools and load moment limiter (see above) */
} McParams;

/** @brief The reference configuration; address_claiming off (the machine `single`, Level 2). */
extern const McParams MC_DEFAULT_PARAMS;

/**
 * @brief Controller state. Read-only for callers. Its fields are storage,
 *        not part of the API (docs/api.md), and are left out of this reference.
 */
typedef struct {
    /** @cond OC_CONTEXT_FIELDS */
    const McParams *p;
    McState state;
    McFault fault;

    bool stepped;
    uint32_t last_step_ms;

    bool eec1_seen;
    uint32_t eec1_ms;
    float engine_rpm;
    uint8_t controlling_address;

    bool operator_seen;
    uint32_t operator_ms;
    OcOperator op;
    bool reset_was_pressed;
    bool reset_requested;

    bool running_seen;
    uint32_t running_since_ms;
    bool override_mismatch;
    uint32_t override_mismatch_since_ms;

    float target_rpm;     /**< operator target after clamping */
    float requested_rpm;  /**< slew-limited request sent in TSC1 */
    float pump_cmd_pct;   /**< displacement command sent to the pump */
    uint8_t tsc1_counter; /**< message counter of the next TSC1 (SPN 4206), 0..15 */

    J1939BamRx engine_bam;  /**< the engine's multi-packet DM1 (BAM) */
    bool engine_red_stop;   /**< the engine's last DM1 shows the red stop lamp */
    bool engine_amber;      /**< the engine's last DM1 shows the amber warning lamp: limp-home */
    float pump_limit_pct;   /**< limp-home's pump limit: 100, or moving towards limp_pump_pct */
    bool as_engaged;        /**< anti-stall engaged (the speed deficit above as_on_rpm with the pump commanded, not yet below as_off_rpm) */
    float as_limit_pct;     /**< anti-stall's pump limit: 100, or moving towards as_floor_pct */
    float power_cap_pct;    /**< the power cap at the engine's last speed: may be above 100 */
    float pump_limit_eff_pct; /**< the limit applied: the lowest of limp-home, anti-stall and the power cap */

    bool dm1_sent;   /**< this controller's DM1 has been sent at least once */
    uint32_t dm1_ms; /**< when it was last sent */

    uint8_t engine_sa;      /**< the engine's address: engine_address, or with address_claiming the bound one (J1939_ADDR_NULL: unbound) */
    bool claim_started;     /**< J1939-81: the first Address Claimed has gone out */
    uint32_t claim_ms;      /**< when */
    bool claim_wait_over;   /**< MC_CLAIM_WAIT_MS have passed since */
    bool claim_due;         /**< send Address Claimed at the next step (a Request, a conflict won) */
    bool cannot_claim_due;  /**< send Cannot Claim at the next step */
    bool own_address_lost;  /**< another NAME won source_address: silent until restarted */

    /* v0.9, the machine crane (McParams.crane), in the order hoist, luff, telescope, slew. */
    bool levers_seen;
    uint32_t levers_ms;
    OcCraneLevers levers;               /**< the last OC_CRANE_LEVERS */
    bool sensors_seen;
    uint32_t sensors_ms;
    OcCraneSensors sensors;             /**< the last OC_CRANE_SENSORS */
    float crane_lever_pct[OC_CRANE_AXES]; /**< the levers it acts on: fresh, past the dead band, after the LMB's cut */
    float crane_demand_lpm;             /**< the flow those levers ask for */
    float crane_flow_lpm;               /**< the flow it commands (shared, limited, ramped) */
    float spool_pct[OC_CRANE_AXES];     /**< the spool commands sent in OC_CRANE_VALVES */
    bool lmb_valid;                     /**< the LMB's utilisation is known (sensors fresh and valid) */
    float lmb_pct;                      /**< its utilisation */
    OcCraneLmbState lmb;                /**< its state */
    bool lmb_held[OC_CRANE_AXES];       /**< a movement its stop cut, held until its lever returns to the dead band (SR-43) */
    /** @endcond */
} McCtx;

/**
 * @brief Starts the controller in WAIT_ENGINE, with no fault.
 * @param c the context, cleared
 * @param p its configuration; kept by pointer, so it must outlive @p c
 */
void mc_init(McCtx *c, const McParams *p);

/**
 * @brief As mc_init(), but for a restart caused by the platform's watchdog:
 *        the controller starts in FAULT (MC_FAULT_WATCHDOG_RESET) instead of
 *        WAIT_ENGINE, so it sends the safe state (TSC1 mode 00, pump at 0)
 *        and waits for the operator's fault reset (docs/safety.md, SR-7 and
 *        SR-11). A fault reset button already held when the controller
 *        starts does not count: it must be released and pressed again.
 *        The platform decides when to call it (for example, on IWDGRSTF).
 */
void mc_init_after_watchdog(McCtx *c, const McParams *p);

/** @brief Feeds one received frame. Frames the controller does not use are ignored. */
void mc_handle_frame(McCtx *c, const J1939Frame *f, uint32_t now_ms);

/**
 * @brief Runs one control period.
 * @return number of frames written to @p out (TSC1, OC_PUMP_CMD, on the
 *         crane OC_CRANE_VALVES, this controller's DM1 when due, and with
 *         address_claiming the J1939-81 frames due), at most @p cap. At most
 *         four, five on the crane: a @p cap of MC_STEP_MAX_FRAMES never drops
 *         a frame.
 */
size_t mc_step(McCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap);

/** @brief Explicit fault clear (same effect as the operator's fault-reset button). */
void mc_clear_fault(McCtx *c);

/** @brief The state's name, such as "RUN"; "?" outside the enumeration. For logs and reports. */
const char *mc_state_name(McState s);
/** @brief The fault's name, such as "engine status lost"; "?" outside the enumeration. For logs and reports. */
const char *mc_fault_name(McFault f);

#endif /* OPEN_CRANK_MACHINE_CTRL_H */
