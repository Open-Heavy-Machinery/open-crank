/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file l2_loop.h
 * @brief The Level 2 loop in memory (v0.4): the Level 2 plant, the hoist
 *        pump, the simulated machine controller and the operator panel on one
 *        side; the reference engine-ECU logic (portable/engine_ecu), as it runs
 *        on the board, on the other. Deterministic, no clock.
 *
 * One step is 1 ms, the bridge's step. In each step:
 *   1. the captures due now reach the plant (the DUT-to-plant delay);
 *   2. scenario events; the plant computes the step (oc_l2_step);
 *   3. the edge model turns the step's accumulator into the crank and cam
 *      edges the bridge would put out, in the bridge's ticks, converts them
 *      to the ECU's timer (170 MHz, with the HSI's bias) and calls the ECU's
 *      wheel in time order; an armed injection starts on the next crank edge
 *      the ECU sees, plus its delay, and becomes a capture on the bridge's
 *      tick grid; ecu_wheel_poll() once a step;
 *   4. every 10 ms the machine controller and the ECU's governor run, with
 *      TSC1 and EEC1 between them one step late, as in sim/runtime/loop.c;
 *      every 20 ms the operator panel; the pump follows its command with the
 *      bench's 200 ms timeout.
 *
 * With an external ECU (oc_l2_loop_init_external(), the hard-run runner,
 * open-crank-hil) steps 3 and the ECU's half of 4 are left out: the real
 * ECU reads the bridge's edges, its injections come back through
 * oc_l2_loop_capture(), its EEC1 through oc_l2_loop_rx(), and the frames the
 * controller puts on the bus (TSC1, its DM1) are what oc_l2_loop_step()
 * returns. The machine side is the same code in both modes.
 *
 * With an external controller (v0.8; oc_l2_loop_init_modes(): open-crank-mc
 * on vcan0 with open-crank-l2-run --can, or on can0 with open-crank-hil
 * --external-mc) the controller's half of 4 is left out: the operator panel's
 * frame goes onto the bus (oc_l2_loop_step() returns it), and the controller's
 * TSC1 and OC_PUMP_CMD come back through oc_l2_loop_rx(): TSC1 to the ECU in
 * memory at its next step, the pump command to the pump. The four modes are
 * the controller internal or external by the ECU internal or external; in
 * memory both stay internal, the deterministic loop.
 *
 * The bridge's crank output follows its gateware (open-tick rotary.v): tooth i
 * of a revolution begins where the top 32 bits of the accumulator, less
 * crank_offset, reach ceil(i * 2^31 / 60); the cam where they reach cam_start.
 */

#ifndef OPEN_CRANK_L2_LOOP_H
#define OPEN_CRANK_L2_LOOP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/ecu.h>
#include <opencrank/l2/plant_l2.h>
#include <opencrank/loads/hydraulic_pump.h>
#include <opencrank/machine_ctrl.h>
#include <opencrank/runtime/scenario.h>
#include <opencrank/runtime/signals.h>
#include <opentick/can.h>
#include <opentick/player.h>

/** @brief The reference board's HSI against a host clock (F-22 in the project's notes; WIRING-L2.md). */
#define OC_L2_HSI_BIAS_DEFAULT (-2658e-6)

/** @brief Frames a step can exchange inside the loop: the operator's, and the controller's four. */
#define OC_L2_MONITOR 8U

/** @brief Captures in flight to the plant, at most. */
#define OC_L2_CAPTURES 64U

/** @brief Configuration of the loop. */
typedef struct {
    const PlantParams *plant;
    const OcL2Params *l2;
    const HydraulicPumpParams *pump;
    const McParams *mc;
    const EcuParams *ecu;
    double hsi_bias;          /**< the ECU's clock, relative: -2658e-6 runs 0.27 % slow */
    uint32_t capture_delay_steps; /**< DUT-to-plant delay: H + a round trip, 17 by default */
    uint32_t pump_cmd_timeout_ms;
} OcL2LoopConfig;

/** @brief d936la6, the hoist pump, the reference controller and ECU, H = 16 plus a round trip. */
extern const OcL2LoopConfig OC_L2_LOOP_D936LA6;

typedef struct {
    uint64_t start;   /**< bridge ticks from step 0 */
    uint32_t width;   /**< bridge ticks */
    uint8_t channel;  /**< 0-5 */
    uint32_t due;     /**< the step it reaches the plant */
    float width_us_commanded; /**< what the ECU asked for, in its own microseconds */
} OcL2Capture;

/** @brief What the last counted injection was, for the trace, the oracle and the jitter budget. */
typedef struct {
    bool valid;
    double soi_err_deg;   /**< captured start - (its TDC - the ECU's start of injection) */
    double width_us;      /**< captured, in the bridge's time */
    double width_err_us;  /**< captured - commanded (in the ECU's microseconds) */
} OcL2Injection;

typedef struct {
    const OcL2LoopConfig *cfg;
    OcSignals sig;
    OtkPlayer player;

    OcL2Plant plant;
    HydraulicPumpState pump;
    McCtx mc;
    EcuWheel wheel;
    EcuCtx ecu;

    uint32_t t_ms;            /**< time at the start of the next step */
    double load_torque_nm;
    double pump_cmd_pct;
    bool pump_cmd_seen;
    uint32_t pump_cmd_ms;

    OtkCanQueue to_ecu;       /**< TSC1 from the controller, delivered at the ECU's next step */
    OtkCanQueue to_mc;        /**< EEC1 from the ECU and the operator's frames, delivered at the controller's next step */

    /* The edge model. */
    uint32_t offset32;        /**< the bridge's crank_offset */
    uint64_t next_tooth_u;    /**< unwrapped accumulator of the next crank edge */
    int64_t next_tooth_rev;
    uint32_t next_tooth_idx;
    uint64_t next_cam_u;
    uint32_t teeth_to_drop;
    double last_drop_signal;
    bool arm_pending;
    EcuArm arm;
    uint32_t teeth_seen;      /**< crank edges given to the ECU */

    OcL2Capture cap[OC_L2_CAPTURES];
    size_t n_cap;
    uint32_t captures_lost;   /**< the in-flight list was full (a broken run) */

    /* What the oracle and the trace see. */
    OcL2Injection last;
    bool first_injection_seen;
    double first_injection_rev;
    uint32_t first_injection_ms;
    uint32_t misfire_hist[1000]; /**< the plant's misfire count, a step each, for misfires_1s */
    uint32_t misfires_1s;
    double ecu_eec1_rpm;
    bool ecu_eec1_seen;

    /* With an external ECU (a hard run). */
    bool external_ecu;
    /* With an external controller (v0.8): another process on the bus. */
    bool external_mc;
    uint32_t mc_frames;       /**< frames received from the controller's address (external controller) */
    OtkCanFrame monitor[OC_L2_MONITOR]; /**< this step's bus frames that stayed inside the loop (oc_l2_loop_monitor()) */
    size_t n_monitor;
    uint32_t capture_lag_max; /**< the most steps between a capture's start and the step it was handed in */

    /* For the jitter budget: every counted injection after the first second of FULL sync. */
    double *soi_err;          /**< caller's buffer, or NULL */
    size_t soi_cap;
    size_t soi_n;
    double width_err_max_us;
    double width_rel_err_max;
    double width_excess_max_us; /**< the largest |width error| - 0.3 % of the width (decision 14: within 1 us) */
    bool width_measured;
} OcL2Loop;

void oc_l2_loop_init(OcL2Loop *l, const OcL2LoopConfig *cfg, const OcScenario *scenario);

/**
 * @brief The same loop with an external ECU (a board on the bus, through a
 *        bridge): no edge model and no ECU in memory.
 */
void oc_l2_loop_init_external(OcL2Loop *l, const OcL2LoopConfig *cfg, const OcScenario *scenario);

/**
 * @brief The loop in one of its four modes (v0.8): the ECU and the machine
 *        controller each in memory or on the bus. Both false is
 *        oc_l2_loop_init(); @p external_ecu alone is oc_l2_loop_init_external().
 */
void oc_l2_loop_init_modes(OcL2Loop *l, const OcL2LoopConfig *cfg, const OcScenario *scenario, bool external_ecu,
                           bool external_mc);

/**
 * @brief An injection the bridge captured (external ECU): @p start_tick in
 *        bridge ticks from the beginning of step 0, @p width_ticks, on capture
 *        channel @p channel (0-5). It reaches the plant at the next step; it is
 *        placed by its own tick. Its commanded width is not known here, so the
 *        width errors are not measured in this mode.
 * @return false if the in-flight list is full (counted in captures_lost)
 */
bool oc_l2_loop_capture(OcL2Loop *l, unsigned channel, uint64_t start_tick, uint32_t width_ticks);

/**
 * @brief A frame from the bus. With the controller in memory: to the controller
 *        at its next step. With an external controller: OC_PUMP_CMD to the
 *        pump, and with the ECU in memory every frame to the ECU at its next
 *        step (it takes TSC1). With an external ECU its EEC1 also gives ecu_rpm.
 */
void oc_l2_loop_rx(OcL2Loop *l, const OtkCanFrame *f);

/** @brief Keeps every injection's start error in @p buf (up to @p cap) for the jitter budget. */
void oc_l2_loop_keep_errors(OcL2Loop *l, double *buf, size_t cap);

/**
 * @brief One 1 ms step. Returns in @p ecu_tx, at most @p cap, the frames the
 *        loop puts on the bus this step: the ECU's in memory (EEC1); the
 *        controller's in memory with an external ECU (TSC1, its DM1); the
 *        operator panel's with an external controller (OC_OPERATOR). Every
 *        frame is sent on a step that is a multiple of 10 ms.
 */
size_t oc_l2_loop_step(OcL2Loop *l, OtkCanFrame *ecu_tx, size_t cap);

/**
 * @brief The frames of the last step that would be on a bus but stayed inside
 *        the loop, so that the oracle can read them (v0.8, the Level 1
 *        criteria): the operator's with the controller in memory, the
 *        controller's OC_PUMP_CMD, and its TSC1 and DM1 with the ECU in
 *        memory too. Frames the step returned, or that come from the bus, are
 *        not repeated here. Copies at most @p cap.
 */
size_t oc_l2_loop_monitor(const OcL2Loop *l, OtkCanFrame *out, size_t cap);

/** @brief True once the scenario's `end` is reached. */
bool oc_l2_loop_done(const OcL2Loop *l);

/** @brief Simulated time, seconds. */
double oc_l2_loop_time_s(const OcL2Loop *l);

#endif /* OPEN_CRANK_L2_LOOP_H */
