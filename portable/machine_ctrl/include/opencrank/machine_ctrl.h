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
 */

#ifndef OPEN_CRANK_MACHINE_CTRL_H
#define OPEN_CRANK_MACHINE_CTRL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_msgs.h>

#define MC_DM1_PERIOD_MS 1000U /**< the controller's DM1 is sent this often */
#define MC_DM1_SPN_BASE 520192U /**< 0x7F000, start of J1939's proprietary SPN range; SPN = this + McFault */
#define MC_DM1_FMI 31U          /**< FMI 31: condition exists */
#define MC_CLAIM_WAIT_MS 250U   /**< after its Address Claimed, nothing else is sent for this long (J1939-81) */

/** @brief The reference controller's NAME: identity 3, manufacturer code 2047,
 *         function 30 (management computer #1), industry group 3 (construction);
 *         every other field 0. Values and sources: docs/bus-interface.md. */
#define MC_NAME_DEFAULT 0x30001E00FFE00003ULL
/** @brief Its engine's NAME: engine A of the two-engine machines (profiles/machines/twin.yml). */
#define MC_ENGINE_NAME_DEFAULT 0x30000000FFE00001ULL

typedef enum {
    MC_STATE_WAIT_ENGINE = 0,
    MC_STATE_RUN,
    MC_STATE_FAULT
} McState;

typedef enum {
    MC_FAULT_NONE = 0,
    MC_FAULT_ENGINE_STATUS_LOST,  /**< no valid EEC1 within eec1_timeout_ms */
    MC_FAULT_OVERSPEED,           /**< engine speed above overspeed_rpm */
    MC_FAULT_STALL,               /**< engine speed fell below stall_rpm while in RUN */
    MC_FAULT_OVERRIDE_REJECTED,   /**< EEC1 SPN 1483 does not show this controller in control */
    MC_FAULT_WATCHDOG_RESET,      /**< the platform restarted after its watchdog fired (mc_init_after_watchdog) */
    MC_FAULT_ENGINE_RED_STOP,     /**< the engine's DM1 shows its red stop lamp */
    MC_FAULT_ENGINE_ADDRESS_LOST, /**< J1939-81: no address carries the engine's NAME any more (v0.5) */
    MC_FAULT_OWN_ADDRESS_LOST     /**< J1939-81: another NAME won source_address; never on the bus, the controller is silent (v0.5) */
} McFault;

/** @brief Controller configuration. Provenance: docs/parameters.md. */
/** @brief Points of the engine's full-load curve in McParams (the power cap). */
#define MC_FULL_LOAD_POINTS 6U

typedef struct {
    uint8_t source_address;
    uint8_t engine_address;
    uint32_t eec1_timeout_ms;
    uint32_t operator_timeout_ms;
    uint32_t run_confirm_ms;
    uint32_t override_confirm_ms;
    float running_rpm;
    float stall_rpm;
    float overspeed_rpm;
    float request_min_rpm;
    float request_max_rpm;
    float slew_rpm_per_s;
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
} McParams;

/** @brief The reference configuration; address_claiming off (the machine `single`, Level 2). */
extern const McParams MC_DEFAULT_PARAMS;

/** @brief Controller state. Read-only for callers. */
typedef struct {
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
} McCtx;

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
 * @return number of frames written to @p out (TSC1, OC_PUMP_CMD, this
 *         controller's DM1 when due, and with address_claiming the J1939-81
 *         frames due), at most @p cap. At most four: a @p cap of 4 never
 *         drops a frame.
 */
size_t mc_step(McCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap);

/** @brief Explicit fault clear (same effect as the operator's fault-reset button). */
void mc_clear_fault(McCtx *c);

const char *mc_state_name(McState s);
const char *mc_fault_name(McFault f);

#endif /* OPEN_CRANK_MACHINE_CTRL_H */
