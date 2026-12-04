/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file propeller.h
 * @brief Fixed-pitch propeller on a direct drive (v0.6): a load that
 *        follows the propeller law and reverses with the shaft.
 *
 * Power on a fixed-pitch propeller goes as the cube of speed (the
 * propeller law, MAN B&W project guide 199 06 11, "Engine layout and load
 * diagram"), so torque goes as its square, and it always opposes motion:
 *
 *   T = k_light * heavy * (1 - emergence) * n * |n|
 *   k_light = T_rated / (n_rated^2 * (1 + LRM)^3)
 *
 * The rated point (the engine's specified MCR) lies on the heavy propeller
 * curve; the light curve (clean hull, calm sea) runs lighter by the light
 * running margin LRM, an rpm margin. heavy = 1 is the light curve, and
 * heavy = (1 + LRM)^3 the heavy one; emergence is the fraction of the
 * propeller out of the water. There is no ship speed (ROADMAP v0.6): the
 * hull's momentum is not modelled, so a crash stop does not see it.
 */

#ifndef OPEN_CRANK_LOADS_PROPELLER_H
#define OPEN_CRANK_LOADS_PROPELLER_H

/** @brief Static propeller parameters. Provenance: docs/parameters.md. */
typedef struct {
    double rated_power_kw;         /**< the engine's specified MCR power, on the heavy curve */
    double rated_rpm;              /**< the engine's specified MCR speed */
    double light_running_margin;   /**< rpm margin of the light curve, a fraction */
} PropellerParams;

/** @brief The propeller of the s50me engine (profiles/loads/fpp.yml, compiled at build time). */
extern const PropellerParams PROPELLER_FPP;

/** @brief The light curve's torque coefficient, Nm per rpm^2. */
double propeller_k_light(const PropellerParams *p);

/** @brief Heavy-running factor of the heavy (layout) curve: (1 + LRM)^3. */
double propeller_heavy_curve_factor(const PropellerParams *p);

/**
 * @brief Torque the propeller absorbs at @p rpm (signed: same sign as rpm).
 * @param heavy     heavy-running factor, >= 0; 1 is the light curve
 * @param emergence fraction of the propeller out of the water, clamped to 0..1
 */
double propeller_torque_nm(const PropellerParams *p, double rpm, double heavy, double emergence);

#endif /* OPEN_CRANK_LOADS_PROPELLER_H */
