/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file two_stroke.h
 * @brief Mean-value plant of a slow-speed, direct-drive two-stroke engine
 *        (v0.6): physics only. Built beside the four-stroke plant (plant.h)
 *        on purpose; the interface both share was extracted from them
 *        afterwards (opencrank/runtime/engine.h, ARCHITECTURE section 4.6).
 *
 * What it adds to the four-stroke model (ARCHITECTURE section 4.1):
 * - signed speed: the engine turns ahead (rpm > 0) or astern (rpm < 0);
 *   combustion torque only acts in the direction the engine is fired in,
 *   and friction always opposes motion;
 * - air start instead of an electric starter: torque while start air is
 *   admitted, drawn from a receiver whose pressure falls with each start
 *   and is refilled by a compressor; no start below the minimum pressure;
 * - auxiliary blowers in the air path: at low load the turbocharger cannot
 *   scavenge the cylinders, and the blowers set a floor under the air.
 *
 *   J * domega/dt = T_ind - T_fric - T_load + T_air
 *   T_ind  = dir * min(fuel, air) * (T_fl_brake(|n|) + T_fric(|n|))   when firing and turning in dir
 *   air    = max(boost_floor + (1 - boost_floor) * boost, blowers ? blower_air : 0)
 *   T_air  = dir * T_air_stall * (1 - |n| / n_air_cut)                  while admitted, receiver >= minimum
 *
 * The plant never decides: firing, the direction, start air and the
 * blowers come from outside (the engine control system). No I/O, no clock,
 * no allocation, no global state; same inputs, same outputs, bit for bit.
 */

#ifndef OPEN_CRANK_PLANTS_TWO_STROKE_H
#define OPEN_CRANK_PLANTS_TWO_STROKE_H

#include <stdbool.h>

#include <opencrank/plant.h> /* PlantTable and its lookup */

/** @brief Static parameters of one two-stroke engine. Provenance in docs/parameters.md. */
typedef struct {
    const char *name;

    double inertia_kgm2;          /**< engine, shafting and propeller (with entrained water) */
    PlantTable full_load_brake;   /**< full-load brake torque [Nm] vs |speed| [rpm] */

    double friction_c0_nm;        /**< friction: c0 + c1 * |rpm|, opposing motion */
    double friction_c1_nm_per_rpm;

    double boost_floor_frac;      /**< air available with no boost and no blowers */
    double boost_tau_s;           /**< turbocharger time constant */
    double blower_air_frac;       /**< air the auxiliary blowers alone provide */

    double air_start_torque_nm;   /**< start-air torque at standstill */
    double air_start_cut_rpm;     /**< |speed| at which start-air torque falls to zero */
    double receiver_max_bar;      /**< starting-air receiver, full */
    double receiver_min_bar;      /**< below this no start is possible */
    double air_use_bar_per_s;     /**< receiver pressure drop while start air is admitted */
    double compressor_bar_per_s;  /**< receiver pressure gain while below full */

    double coolant_initial_c;     /**< jacket water at plant init (ambient) */
    double coolant_warm_c;        /**< settled jacket water at zero fuel while turning */
    double coolant_gain_c_per_pct;/**< extra settled temperature per percent fuel index */
    double coolant_tau_s;

    double oil_nominal_kpa;       /**< lube-oil pressure with the (electric) pumps running */
    double oil_tau_s;
} TwoStrokeParams;

/** @brief Inputs applied during one step, decided outside the plant. */
typedef struct {
    double fuel_index_pct;   /**< 0..100 % of full-load fuelling; clamped */
    int direction;           /**< +1 ahead, -1 astern: the direction fuel and start air act in */
    bool start_air;          /**< start air admitted to the cylinders */
    bool blowers;            /**< auxiliary blowers running */
    bool lube_oil_pumps;     /**< main lube-oil pumps running (assumed electric, separate from the engine) */
    double load_torque_nm;   /**< from the load, signed: it opposes motion when positive with rpm */
} TwoStrokeInputs;

/** @brief State and the telemetry of the last step. */
typedef struct {
    double rpm;              /**< signed: > 0 ahead, < 0 astern */
    double boost_frac;       /**< turbocharger state, 0..1 */
    double receiver_bar;     /**< starting-air receiver pressure */
    double coolant_temp_c;
    double oil_pressure_kpa;

    double fuel_index_pct;   /**< after clamping */
    double air_frac;         /**< air available this step, 0..1 */
    double burnt_frac;       /**< min(fuel, air) */
    double indicated_torque_nm;
    double friction_torque_nm;
    double air_start_torque_nm;
    double load_torque_nm;
    double brake_torque_nm;
    double net_torque_nm;
} TwoStrokeState;

/** @brief Full-load brake torque at |rpm|. */
double two_stroke_full_load_brake_nm(const TwoStrokeParams *p, double rpm);

/** @brief Stationary, boost at zero, receiver full, ambient temperatures. */
void two_stroke_init(TwoStrokeState *s, const TwoStrokeParams *p);

/** @brief Advance one fixed step of @p dt seconds. */
void two_stroke_step(TwoStrokeState *s, const TwoStrokeParams *p, const TwoStrokeInputs *in, double dt);

#endif /* OPEN_CRANK_PLANTS_TWO_STROKE_H */
