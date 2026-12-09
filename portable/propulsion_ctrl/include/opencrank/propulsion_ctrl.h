/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file propulsion_ctrl.h
 * @brief Reference propulsion controller (the bridge's remote control) for
 *        the two-stroke engine (v0.6). Portable: no I/O, no clock, no
 *        allocation, float only. The platform feeds it every received frame
 *        and calls pc_step() every period; it sends whatever pc_step()
 *        returns. Time is a millisecond counter supplied by the caller.
 *
 * It follows the bridge lever (OC_ME_BRIDGE) and sends the engine its order
 * (OC_ME_TELEGRAPH, with a counter and checksum) every PC_TELEGRAPH_PERIOD_MS;
 * the engine control system starts, reverses and stops the engine from that
 * order (docs/bus-interface.md). It reads the engine's state (OC_ME_STATUS).
 *
 * States:
 *   STANDBY --(engine status fresh, no shutdown, lever fresh and at stop)--> CONTROL
 *   CONTROL --(engine status lost | engine shutdown | lever lost)--> FAULT
 *   FAULT --(a reset press, the cause gone; after a shutdown also the lever at stop)--> CONTROL
 *
 * The order is the lever's, within the engine's range, except:
 * - in STANDBY, 0 (stop): no start from power-up with the lever left ahead;
 * - after an engine shutdown, 0 until the lever is at stop and the reset
 *   pressed; the telegraph's reset is set only then;
 * - with the lever lost, the last valid lever position is held.
 * A lost engine status does not change the order: on a ship, a controller
 * that cannot see the engine must not cut its propulsion (docs/safety.md).
 *
 * It reports its own fault as DM1 (PGN 65226) from its source address every
 * PC_DM1_PERIOD_MS from the first pc_step(): in FAULT the red stop lamp and
 * one DTC, SPN PC_DM1_SPN_BASE + the PcFault number, FMI 31, occurrence
 * count 1; outside FAULT every lamp off and no DTC. Always one frame.
 *
 * API (docs/api.md): the functions, PC_STEP_MAX_FRAMES, PcParams with
 * PC_DEFAULT_PARAMS, and the context rules of docs/porting.md are open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 * The fields of PcCtx are storage, not contract: never rely on them.
 */

#ifndef OPEN_CRANK_PROPULSION_CTRL_H
#define OPEN_CRANK_PROPULSION_CTRL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/oc_me_msgs.h>

#define PC_TELEGRAPH_PERIOD_MS 100U /**< one OC_ME_TELEGRAPH this often */
#define PC_STEP_MAX_FRAMES 2U       /**< pc_step() writes at most this many frames (v1.0) */
#define PC_DM1_PERIOD_MS 1000U      /**< the controller's DM1 this often */
#define PC_DM1_SPN_BASE 520224U     /**< 0x7F020, in J1939's proprietary SPN range, after the machine controller's; SPN = this + PcFault */
#define PC_DM1_FMI 31U              /**< FMI 31: condition exists */

/** @brief The propulsion controller's state. */
typedef enum {
    PC_STATE_STANDBY = 0, /**< not yet in control: waiting for the engine's status and the lever at stop */
    PC_STATE_CONTROL,     /**< the lever's order goes to the engine */
    PC_STATE_FAULT        /**< a fault, until the operator's reset. A lost status or lever does not cut propulsion: the last lever's order is held. After a shutdown the order is 0 */
} PcState;

/** @brief Why the controller is in FAULT. */
typedef enum {
    PC_FAULT_NONE = 0,           /**< no fault */
    PC_FAULT_ENGINE_STATUS_LOST, /**< no OC_ME_STATUS within status_timeout_ms */
    PC_FAULT_ENGINE_SHUTDOWN,    /**< the engine reports a safety shutdown */
    PC_FAULT_LEVER_LOST          /**< no OC_ME_BRIDGE within lever_timeout_ms */
} PcFault;

/** @brief Controller configuration. Provenance: docs/parameters.md. */
typedef struct {
    uint8_t source_address;     /**< the controller's address */
    uint8_t engine_address;     /**< the engine control system's address */
    uint32_t status_timeout_ms; /**< no OC_ME_STATUS for this long: PC_FAULT_ENGINE_STATUS_LOST */
    uint32_t lever_timeout_ms;  /**< no OC_ME_BRIDGE for this long: PC_FAULT_LEVER_LOST */
    float max_ahead_rpm;   /**< the order never above this */
    float max_astern_rpm;  /**< nor below minus this */
    float stop_band_rpm;   /**< a lever within this of 0 is at stop, and orders 0 */
} PcParams;

/** @brief The reference configuration (the machine `vessel`, the engine `s50me`). */
extern const PcParams PC_DEFAULT_PARAMS;

/**
 * @brief Controller state. Read-only for callers. Its fields are storage,
 *        not part of the API (docs/api.md), and are left out of this reference.
 */
typedef struct {
    /** @cond OC_CONTEXT_FIELDS */
    const PcParams *p;
    PcState state;
    PcFault fault;

    bool stepped;
    uint32_t telegraph_ms;  /**< when the last telegraph went out */
    uint32_t dm1_ms;        /**< when the last DM1 went out */
    uint8_t counter;        /**< counter of the next telegraph, 0..15 */

    bool status_seen;
    uint32_t status_ms;
    OcMeStatus status;

    bool lever_seen;
    uint32_t lever_ms;
    float lever_rpm;        /**< last valid lever position */
    bool reset_pressed;     /**< the bridge's reset button, as last received */
    bool reset_prev;
    bool reset_requested;   /**< a new press since the fault */

    float order_rpm;        /**< the order sent */
    bool order_reset;       /**< the telegraph's reset */
    /** @endcond */
} PcCtx;

/**
 * @brief Starts the controller in STANDBY, with no fault.
 * @param c the context, cleared
 * @param p its configuration; kept by pointer, so it must outlive @p c
 */
void pc_init(PcCtx *c, const PcParams *p);

/** @brief Feeds one received frame. Frames the controller does not use are ignored. */
void pc_handle_frame(PcCtx *c, const J1939Frame *f, uint32_t now_ms);

/**
 * @brief Runs one control period.
 * @return frames written to @p out (OC_ME_TELEGRAPH and this controller's DM1
 *         when due), at most @p cap; at most PC_STEP_MAX_FRAMES.
 */
size_t pc_step(PcCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap);

#endif /* OPEN_CRANK_PROPULSION_CTRL_H */
