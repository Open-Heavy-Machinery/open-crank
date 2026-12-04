/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine_ecs.h
 * @brief Simulated engine control system of the two-stroke engine (v0.6):
 *        the ME-style counterpart of the engine ECU (engine_ecu.h). It
 *        decides; the plant (two_stroke.h) only responds.
 *
 * - The order: a signed speed from the remote control (ahead > 0, astern
 *   < 0, 0 = stop), or from local control when the scenario takes it.
 *   A non-zero order from stop starts the engine in its direction; 0 stops
 *   it; the opposite sign reverses it.
 * - Starting on air in the order's direction, with the blowers running;
 *   fuel once the shaft turns at the firing speed in that direction. A start
 *   that does not reach it in time, or no air in the receiver, blocks the
 *   start until the order returns to 0.
 * - Reversing: fuel cut; once the shaft is below the reversing speed, start
 *   air in the new direction brakes it and turns it the other way.
 * - The governor: a PI on the speed's magnitude, its setpoint ramped (the
 *   load programme) and never held inside the barred speed range.
 * - The auxiliary blowers: on while starting and at low fuel index, off
 *   above it (with hysteresis).
 * - Safety: overspeed and low lube-oil pressure shut the engine down,
 *   latched until it has stopped and a reset arrives; high coolant
 *   temperature slows it down.
 * - When the remote control's orders stop, it holds the last valid order
 *   and raises an alarm: on a ship, cutting propulsion on a communication
 *   fault can be the dangerous choice (ROADMAP v0.6; the project's design,
 *   not a class society's rule).
 *
 * It keeps its own millisecond time, advanced only by engine_ecs_step(),
 * and knows nothing about frames: the bench decodes OC_ME_TELEGRAPH and
 * checks its counter and checksum before handing over an order.
 */

#ifndef OPEN_CRANK_ENGINE_ECS_H
#define OPEN_CRANK_ENGINE_ECS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/oc_me_msgs.h>         /* OcMeState, the causes */
#include <opencrank/plants/two_stroke.h>  /* TwoStrokeInputs: what it commands */

/** @brief Control-system calibration. Provenance: docs/parameters.md. */
typedef struct {
    double firing_rpm;            /**< start air off and fuel on above this |speed|, in the start's direction */
    double max_start_s;           /**< a start that has not fired by then is abandoned */
    double start_fuel_pct;        /**< fuel index the governor starts from */
    double start_air_min_bar;     /**< no start below this receiver pressure */
    double reverse_rpm;           /**< below this |speed| start air may brake and reverse the shaft */
    double stopped_rpm;           /**< below this |speed| the shaft counts as stopped */
    double min_order_rpm;         /**< lowest running setpoint (a non-zero order below it asks for it) */
    double max_ahead_rpm;         /**< highest setpoint ahead */
    double max_astern_rpm;        /**< highest setpoint astern (magnitude) */
    double ramp_rpm_per_s;        /**< load programme: setpoint rate */
    double barred_low_rpm;        /**< barred speed range, never held: lower bound */
    double barred_high_rpm;       /**< barred speed range: upper bound */
    double kp_pct_per_rpm;        /**< governor proportional gain */
    double ki_pct_per_rpm_s;      /**< governor integral gain */
    double blowers_on_below_pct;  /**< blowers on below this fuel index while running */
    double blowers_off_above_pct; /**< blowers off above this fuel index while running */
    double overspeed_rpm;         /**< shutdown above this |speed| */
    double lube_oil_min_kpa;      /**< shutdown below this lube-oil pressure while running */
    double coolant_slowdown_c;    /**< slowdown above this jacket-water temperature */
    double coolant_reset_c;       /**< the slowdown ends below this temperature */
    double slowdown_rpm;          /**< highest setpoint during a slowdown */
    uint32_t order_timeout_ms;    /**< a remote order older than this counts as lost */
} EngineEcsParams;

/** @brief Inputs sampled every step. */
typedef struct {
    bool power_on;           /**< control system powered */
    double rpm;              /**< measured shaft speed, signed */
    double oil_kpa;          /**< lube-oil pressure */
    double coolant_c;        /**< jacket-water temperature */
    double receiver_bar;     /**< starting-air receiver pressure */
    bool local_control;      /**< the engine room has taken control */
    double local_order_rpm;  /**< its order while it has */
    bool local_reset;        /**< the engine room's reset button */
} EngineEcsInputs;

/** @brief Control-system state. Read-only for callers except through the functions below. */
typedef struct {
    OcMeState state;
    int direction;            /**< +1 ahead, -1 astern, 0 none */
    double setpoint_rpm;      /**< ramped setpoint (magnitude) */
    double target_rpm;        /**< setpoint the ramp moves to (magnitude) */
    double integrator_pct;
    double fuel_index_pct;
    double start_time_s;
    bool blowers;
    bool start_blocked;       /**< a start failed or had no air: cleared when the order returns to 0 */
    bool slowdown;
    OcMeShutdownCause shutdown_cause;
    OcMeSlowdownCause slowdown_cause;
    bool remote_lost;         /**< alarm: orders from the remote control stopped */
    bool local_control;
    double order_rpm;         /**< the order in force this step (signed) */

    uint32_t t_ms;            /**< own time, advanced by engine_ecs_step() */
    bool order_seen;
    double order_held_rpm;    /**< last valid remote order */
    uint32_t order_t_ms;
    bool remote_reset;        /**< reset in the last valid order */
    bool reset_prev;          /**< for the reset's rising edge */
} EngineEcs;

void engine_ecs_init(EngineEcs *e);

/** @brief Hands over a valid remote order received now (counter and checksum already checked). */
void engine_ecs_order(EngineEcs *e, double speed_order_rpm, bool reset);

/** @brief Advances by @p dt_ms and sets the plant's commands in @p out (all but its load torque). */
void engine_ecs_step(EngineEcs *e, const EngineEcsParams *p, const EngineEcsInputs *in, uint32_t dt_ms,
                     TwoStrokeInputs *out);

#endif /* OPEN_CRANK_ENGINE_ECS_H */
