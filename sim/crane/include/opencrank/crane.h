/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file crane.h
 * @brief The crane's plant (v0.9): a mobile crane's telescopic boom, its hook
 *        and the four movements fed by one load-sensing pump, behind the load
 *        port (runtime/load.h, OC_LOAD_CRANE).
 *
 * Kinematics, four joints from a fixed base:
 *   - slew phi about the vertical axis, unlimited, with an inertia;
 *   - luff theta about the boom's pivot, from luff_min_deg to luff_max_deg;
 *   - the boom's length L, one equivalent prismatic joint, boom_min_m to boom_max_m;
 *   - the rope paid out from the boom's head, on `reeving` falls.
 * Derived: the radius R = L cos(theta) + pivot_offset_m (from the slewing
 * axis), the hook's height pivot_height_m + L sin(theta) - rope / reeving,
 * and the load moment's utilisation against the crane's load chart. The hook
 * is a point mass hanging straight down; a hook at or below the ground rests
 * there and loads nothing. There is no sway, no boom deflection and no
 * outrigger reaction (ROADMAP v0.9, not in scope).
 *
 * The axes and their signs: hoist > 0 raises the hook (the rope comes in),
 * luff > 0 raises the boom, tele > 0 extends it, slew > 0 turns
 * anticlockwise seen from above. A spool command is signed, -1 .. 1.
 *
 * Hydraulics: one load-sensing pump (opencrank/loads/hydraulic_pump.h) for
 * the four movements. Each movement asks for its spool command times its
 * full-speed flow; a movement's displacement (litres per metre of rope, per
 * degree of luff, per metre of boom, per revolution of the superstructure)
 * turns its flow into a speed and its load into a pressure:
 *   - hoist: the hook's weight over the falls, per metre of single-line rope;
 *   - luff: the moment of the hook and the boom about the pivot, per radian;
 *   - tele: the hook's and half the boom's weight along the boom, plus friction;
 *   - slew: the torque that accelerates the inertia, plus friction.
 * The pump is commanded to the lower of the machine controller's command
 * (OC_PUMP_CMD) and the flow the spools ask for at the engine's speed, and
 * holds the highest load pressure plus its margin, capped by relief. When
 * the flow it delivers is less than the flow asked for, every movement slows
 * by the same factor: the plant's saturation, before the controller shares
 * anything. A movement that would need more than relief minus the margin to
 * raise its load does not move (it stalls against relief). Lowering (hoist
 * down, luff down, telescoping in) is an overrunning load held by a brake
 * valve: it needs flow at lowering_bar only. Slewing accelerates at most at
 * the torque relief minus the margin gives, and decelerates at most at the
 * same torque (the motor's brake valves); its pressure then is the
 * acceleration's.
 *
 * The end stops of the joints are clamped; nothing judges them (ROADMAP
 * v0.9: travel limits are not a controller law).
 *
 * Two parts (v1.1): the hydraulics (crane_hyd.c: the pump, the flow sharing,
 * relief, the brake valves and the torque on the engine), which take each
 * movement's load pressure, and the kinematics (crane.c: the joints, their end
 * stops and the load pressures above). OC_LOAD_CRANE uses both through
 * crane_step(); an external mechanics (OC_LOAD_EXTERNAL, runtime/load.h) uses
 * the hydraulics alone, with pressures from its own forces.
 *
 * Host code: double, no I/O, no clock, no allocation, deterministic.
 */

#ifndef OPEN_CRANK_CRANE_H
#define OPEN_CRANK_CRANE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/loads/hydraulic_pump.h>
#include <opencrank/plant.h>

/** @brief The four movements, in the order of OC_CRANE_LEVERS (docs/bus-interface.md). */
typedef enum {
    CRANE_HOIST = 0,
    CRANE_LUFF = 1,
    CRANE_TELE = 2,
    CRANE_SLEW = 3,
    CRANE_AXES = 4
} CraneAxis;

/** @brief The crane, its boom and its movements. Provenance: docs/parameters.md. */
typedef struct {
    double pivot_height_m;        /**< the boom's pivot above the ground */
    double pivot_offset_m;        /**< the pivot's distance from the slewing axis, along the boom (negative: behind) */
    double luff_min_deg;          /**< the boom's lowest angle */
    double luff_max_deg;          /**< its highest */
    double boom_min_m;            /**< the boom retracted */
    double boom_max_m;            /**< the boom extended */
    double rope_max_m;            /**< the rope on the drum */
    double hook_min_hang_m;       /**< the shortest the hook hangs below the boom's head (the two-block limit) */
    double boom_mass_t;           /**< the boom, all its sections */
    double boom_cg_frac;          /**< the boom's centre of gravity, a fraction of its length from the pivot */
    double base_inertia_kgm2;     /**< the superstructure about the slewing axis, without the boom and the hook */
    double hoist_full_mpm;        /**< the rope's full speed on a single line */
    double luff_full_deg_s;       /**< the boom's full luffing speed */
    double tele_full_m_s;         /**< the boom's full telescoping speed */
    double slew_full_rpm;         /**< the full slewing speed */
    double hoist_l_per_m;         /**< hoist: litres per metre of single-line rope */
    double luff_l_per_deg;        /**< luff: litres per degree */
    double tele_l_per_m;          /**< telescoping: litres per metre of boom */
    double slew_l_per_rev;        /**< slew: litres per revolution of the superstructure */
    double tele_friction_kn;      /**< telescoping: the sections' friction */
    double slew_friction_knm;     /**< slewing: the roller ring's friction */
    double lowering_bar;          /**< the pressure an overrunning load needs through its brake valve */
    double start_luff_deg;        /**< the pose at the start: luff */
    double start_boom_m;          /**< boom length */
    double start_rope_m;          /**< rope paid out */
    PlantTable chart_moment_tm;   /**< the load chart: the largest load moment [t·m] at a boom length [m] */
    PlantTable chart_max_t;       /**< the load chart: the largest load [t] at a boom length [m] */
    uint32_t sensors_period_ms;   /**< OC_CRANE_SENSORS is sent this often */
} CraneParams;

/** @brief The scenario's signals the crane reads (crane.*). */
typedef struct {
    double hook_t;   /**< crane.hook_t: the hook's mass, with its load */
    double reeving;  /**< crane.reeving: the falls; below 1 counts as 1 */
} CraneInputs;

/** @brief The crane's state and what it reports. */
typedef struct {
    double slew_rad;            /**< phi, unbounded */
    double slew_rad_s;          /**< its speed */
    double luff_rad;            /**< theta */
    double boom_m;              /**< L */
    double rope_m;              /**< rope paid out */
    double speed[CRANE_AXES];   /**< each movement's speed: m/min of rope (> 0 raising), deg/s, m/s, rpm */
    double pressure_bar[CRANE_AXES]; /**< each movement's load pressure in the last step */
    bool stalled[CRANE_AXES];   /**< the movement could not raise its load (relief) */
    double demand_lpm;          /**< the flow the spools asked for */
    double share;               /**< the delivered flow over the flow asked for, 0..1 (1 with none asked) */
    double cylinder_bar;        /**< the luffing cylinder's holding pressure (the sensor) */
    double reeving;             /**< the falls in use */
    double hook_load_t;         /**< the load on the hook: 0 while it rests on the ground */
    HydraulicPumpState pump;    /**< the pump */
} CraneState;

/** @brief The pressures the hydraulics answer in a step, from the mechanics. */
typedef struct {
    double raise_bar[3]; /**< hoist, luff, tele: the pressure that would raise each movement's load */
    double slew_bar;     /**< the slewing motor's pressure against the pump (the brake valves' while braking) */
} CraneLoadBar;

/** @brief The full-speed flow of a movement [L/min]. */
double crane_full_lpm(const CraneParams *p, CraneAxis axis);

/**
 * @brief A movement's displacement in SI units (v1.1): m³ per metre of single-line rope (hoist), per radian
 *        (luff), per metre of boom (tele), per radian of the superstructure (slew). Force or torque over it
 *        is a pressure in Pa.
 */
double crane_disp_m3(const CraneParams *p, CraneAxis axis);

/** @brief A movement's full speed in SI units (v1.1): m/s of single-line rope, rad/s, m/s, rad/s. */
double crane_full_speed(const CraneParams *p, CraneAxis axis);

/** @brief The highest pressure a movement can raise its load with: relief minus the load-sensing margin [bar]. */
double crane_hyd_pmax_bar(const HydraulicPumpParams *pump);

/**
 * @brief The hydraulics' step (crane_hyd.c): from the four spools @p u (-1 .. 1, already clamped) and the
 *        mechanics' pressures, each movement's stall, pressure and the flow it asks for; the pump's step; and
 *        the share of the flow every movement gets. Writes stalled[], pressure_bar[], demand_lpm, pump and
 *        share of @p s.
 * @return the torque the pump absorbs at the crankshaft [Nm]
 */
double crane_hyd_step(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump,
                      const double u[CRANE_AXES], const CraneLoadBar *loads, double pump_cmd_pct, double engine_rpm,
                      double dt);

/** @brief The load chart: the largest load [t] at boom length @p boom_m and radius @p radius_m. */
double crane_chart_t(const CraneParams *p, double boom_m, double radius_m);

/** @brief The holding pressure of the luffing cylinder [bar] for a pose and a load on the hook [t]. */
double crane_cylinder_bar(const CraneParams *p, double luff_rad, double boom_m, double hook_load_t);

/**
 * @brief The load [t] a load moment limiter computes from the luffing cylinder's pressure, the angle and
 *        the length, as the inverse of crane_cylinder_bar() (the boom's own moment taken off).
 */
double crane_load_from_cylinder_t(const CraneParams *p, double luff_rad, double boom_m, double cylinder_bar);

/** @brief The radius of the hook [m] from the slewing axis. */
double crane_radius_m(const CraneParams *p, double luff_rad, double boom_m);

/** @brief The hook's height above the ground [m]. */
double crane_hook_height_m(const CraneParams *p, const CraneState *s);

/** @brief The load moment's utilisation [%]: the load on the hook over the chart at the pose. */
double crane_utilisation_pct(const CraneParams *p, const CraneState *s);

void crane_init(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump);

/** @brief Sets one joint of the pose (a scenario's start): @p axis's position, in deg, m or m of rope. */
void crane_set_pose(CraneState *s, const CraneParams *p, CraneAxis axis, double value);

/**
 * @brief Advances the crane by @p dt seconds.
 * @param spool        the four spool commands, -1 .. 1
 * @param pump_cmd_pct the machine controller's pump command (OC_PUMP_CMD), 0..100 %
 * @param engine_rpm   the speed of the engine that turns the pump
 * @return the torque the pump absorbs at the crankshaft [Nm]
 */
double crane_step(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump, const CraneInputs *in,
                  const double spool[CRANE_AXES], double pump_cmd_pct, double engine_rpm, double dt);

#endif /* OPEN_CRANK_CRANE_H */
