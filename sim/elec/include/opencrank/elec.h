/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file elec.h
 * @brief The electrical plant (v0.7): one main bus fed by up to four
 *        generator sets, each through its breaker, and the loads on it.
 *
 * Mean-value, active power only: the voltage regulators are taken as ideal,
 * so there is no voltage and no reactive power (ROADMAP v0.7, not in scope).
 *
 * Each connected generator is held to the bus by a linearised synchronising
 * power and a damping power:
 *
 *     P_i = P_s * (theta_i - theta_b) + P_d * (w_i - w_b) / w_n
 *
 * theta_i is the set's electrical angle (integrated from its speed), w_i its
 * electrical speed, w_n the rated one. The bus speed w_b is the mean of the
 * connected sets' speeds (the sets are all of one type, so their P_d weigh
 * the same), and the bus angle theta_b is the
 * one at which the sets' powers add up to the load: sum(P_i) = P_load. A
 * set alone on the bus therefore carries the whole load, and several sets
 * share it as their governors' droop decides. The power becomes a torque on
 * each set's engine (through the generator's efficiency), a load like the
 * pump's or the propeller's (runtime/load.h).
 *
 * The angles are integrated first, from the speeds before the step, then the
 * powers are computed from the new angles; the engine's physics then moves
 * its speed. That is a symplectic Euler step, stable at the bench's 10 ms for
 * the synchronising frequencies the profiles give (tests/test_elec.c).
 *
 * Breakers: an order to close is checked at once by the switchboard's
 * synchronism check (slip and phase angle against the bus; a dead bus only
 * needs the set's frequency near rated). A refused order is reported; an
 * accepted one closes after the breaker's closing time. Protections:
 * reverse power (a set driven as a motor) opens its breaker after a delay;
 * a set more than 90 electrical degrees from the bus has slipped a pole,
 * which the linear model cannot represent, so its breaker is opened at once
 * (a limit of the model, reported as such). Overload (the load above the
 * connected sets' rating) is reported; a load above the overload setting
 * for its delay opens one breaker, the most loaded set's (the overload
 * trip, v0.7 step 3). Shedding load before that happens is the PMS's job.
 *
 * Host code: double, no I/O, no clock, no allocation, deterministic.
 */

#ifndef OPEN_CRANK_ELEC_H
#define OPEN_CRANK_ELEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ELEC_MAX_GENERATORS 4U

/** @brief The switchboard and its generators, all of one type. Provenance: docs/parameters.md. */
typedef struct {
    double rated_kva;            /**< each generator's apparent power */
    double power_factor;         /**< rated power factor: rated kW = rated_kva * power_factor */
    double efficiency;           /**< generator: electrical out / mechanical in */
    double rated_hz;             /**< bus frequency at the sets' rated speed */
    double rated_rpm;            /**< the sets' synchronous speed at rated_hz */
    double sync_pu_per_rad;      /**< P_s, per unit of rated kW per electrical radian */
    double damping_pu;           /**< P_d, per unit of rated kW per unit of speed difference */
    uint32_t breaker_close_ms;   /**< from an accepted close order to the breaker closed */
    double sync_max_slip_hz;     /**< synchronism check: largest frequency difference */
    double sync_max_angle_deg;   /**< synchronism check: largest phase angle difference */
    double dead_bus_max_dev_pct; /**< a close onto a dead bus: the set within this of rated frequency */
    double reverse_power_pct;    /**< reverse power above this, percent of rated kW, ... */
    uint32_t reverse_power_ms;   /**< ... for this long, opens the breaker */
    double overload_pct;         /**< load above this, percent of the closed sets' rated kW, ... */
    uint32_t overload_ms;        /**< ... for this long, opens the most loaded set's breaker */
    double load_freq_factor;     /**< the load's dP/P per df/f (0: independent of frequency) */
} ElecParams;

/** @brief A breaker's state. */
typedef enum {
    ELEC_BREAKER_OPEN = 0,
    ELEC_BREAKER_CLOSING = 1,
    ELEC_BREAKER_CLOSED = 2
} ElecBreaker;

/** @brief The last thing that happened to a breaker, latched until its next order. */
typedef enum {
    ELEC_EVENT_NONE = 0,
    ELEC_EVENT_REFUSED = 1,       /**< a close order outside the synchronism window */
    ELEC_EVENT_REVERSE_POWER = 2, /**< opened by reverse power */
    ELEC_EVENT_POLE_SLIP = 3,     /**< opened: more than 90 degrees from the bus (the model's limit) */
    ELEC_EVENT_OVERLOAD = 4       /**< opened by the overload trip */
} ElecEvent;

/** @brief Inputs sampled every step. */
typedef struct {
    size_t n;                          /**< generators: one per engine of the machine */
    double rpm[ELEC_MAX_GENERATORS];   /**< each set's shaft speed, before the step */
    double essential_kw;               /**< load at rated frequency */
    double nonessential_kw;            /**< load at rated frequency, off while shed */
} ElecInputs;

/** @brief State, and what the switchboard reports. */
typedef struct {
    double theta_rad[ELEC_MAX_GENERATORS]; /**< electrical angle against a rated-speed reference, wrapped */
    ElecBreaker breaker[ELEC_MAX_GENERATORS];
    uint32_t closing_ms[ELEC_MAX_GENERATORS];
    uint32_t reverse_ms[ELEC_MAX_GENERATORS];
    uint32_t overload_ms;                  /**< how long the load has been above the overload setting */
    ElecEvent event[ELEC_MAX_GENERATORS];
    bool shed;                             /**< non-essential load shed */
    double speed_pu[ELEC_MAX_GENERATORS];  /**< each set's speed at the last step, per unit of rated */
    double bus_theta_rad;                  /**< the bus angle at the last step */
    double bus_speed_pu;                   /**< the bus speed at the last step (0 in a blackout) */

    double gen_kw[ELEC_MAX_GENERATORS];    /**< electrical power each set delivers (< 0: driven as a motor) */
    double torque_nm[ELEC_MAX_GENERATORS]; /**< the load torque on each set's engine */
    double bus_hz;                         /**< 0 in a blackout */
    double load_kw;                        /**< what the loads draw */
    bool blackout;                         /**< no breaker closed */
    bool overload;                         /**< load above the connected sets' rated kW */
} ElecState;

void elec_init(ElecState *s);

/** @brief An order to close (true) or open (false) breaker @p i, given at the speeds of the last step. */
void elec_order_breaker(ElecState *s, const ElecParams *p, size_t i, bool close);

/** @brief Sheds (true) or restores (false) the non-essential load. */
void elec_order_shed(ElecState *s, bool shed);

/** @brief Advances one step of @p dt_ms: angles, breakers, protections, powers and torques. */
void elec_step(ElecState *s, const ElecParams *p, const ElecInputs *in, uint32_t dt_ms);

/** @brief True if an order to close breaker @p i would be accepted now: its synchronism check (onto a live
 *         bus) or the dead-bus rule, at the speeds of the last step. False for a breaker not open. */
bool elec_close_permitted(const ElecState *s, const ElecParams *p, size_t i);

/** @brief Each generator's rated active power [kW]. */
double elec_rated_kw(const ElecParams *p);

/** @brief Frequency difference [Hz] and phase angle [deg] of set @p i against the bus, at the last step;
 *         false on a dead bus. */
bool elec_sync_state(const ElecState *s, const ElecParams *p, size_t i, double *slip_hz, double *angle_deg);

#endif /* OPEN_CRANK_ELEC_H */
