/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file propeller.c
 * @brief Fixed-pitch propeller load. See propeller.h.
 */

#include <opencrank/loads/propeller.h>

#include <math.h>

#define PROP_PI 3.14159265358979323846

double propeller_heavy_curve_factor(const PropellerParams *p) {
    const double m = 1.0 + p->light_running_margin;
    return m * m * m;
}

double propeller_k_light(const PropellerParams *p) {
    const double omega = p->rated_rpm * 2.0 * PROP_PI / 60.0;
    const double rated_torque_nm = p->rated_power_kw * 1000.0 / omega;
    return rated_torque_nm / (p->rated_rpm * p->rated_rpm * propeller_heavy_curve_factor(p));
}

double propeller_torque_nm(const PropellerParams *p, double rpm, double heavy, double emergence) {
    double e = emergence;
    if (!(e >= 0.0)) { /* also catches NaN */
        e = 0.0;
    } else if (e > 1.0) {
        e = 1.0;
    }
    const double h = (heavy > 0.0) ? heavy : 0.0;
    return propeller_k_light(p) * h * (1.0 - e) * rpm * fabs(rpm);
}
