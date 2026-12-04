/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file two_stroke.c
 * @brief Mean-value two-stroke plant: physics only. See two_stroke.h.
 */

#include <opencrank/plants/two_stroke.h>

#include <math.h>
#include <string.h>

#define TS_PI 3.14159265358979323846
#define TS_RPM_TO_RAD_S (2.0 * TS_PI / 60.0)

static double ts_clamp(double v, double lo, double hi) {
    if (!(v >= lo)) { /* also catches NaN */
        return lo;
    }
    return (v > hi) ? hi : v;
}

static double ts_min(double a, double b) {
    return (a < b) ? a : b;
}

static double ts_max(double a, double b) {
    return (a > b) ? a : b;
}

double two_stroke_full_load_brake_nm(const TwoStrokeParams *p, double rpm) {
    return plant_table_lookup(&p->full_load_brake, fabs(rpm));
}

void two_stroke_init(TwoStrokeState *s, const TwoStrokeParams *p) {
    memset(s, 0, sizeof(*s));
    s->receiver_bar = p->receiver_max_bar;
    s->coolant_temp_c = p->coolant_initial_c;
}

void two_stroke_step(TwoStrokeState *s, const TwoStrokeParams *p, const TwoStrokeInputs *in, double dt) {
    const double rpm = s->rpm;
    const double speed = fabs(rpm);
    const double fuel = ts_clamp(in->fuel_index_pct, 0.0, 100.0);
    const double dir = (in->direction > 0) ? 1.0 : ((in->direction < 0) ? -1.0 : 0.0);

    /* 1. Air: the turbocharger's boost, with the blowers' floor under it. */
    double air = p->boost_floor_frac + (1.0 - p->boost_floor_frac) * s->boost_frac;
    if (in->blowers) {
        air = ts_max(air, p->blower_air_frac);
    }

    /* 2. Combustion only while turning in the direction the engine is fired in. */
    const bool firing = (dir != 0.0) && (rpm * dir > 0.0);
    const double burnt = firing ? ts_min(fuel / 100.0, air) : 0.0;
    double indicated = 0.0;
    if (firing) {
        const double full_load_indicated =
            two_stroke_full_load_brake_nm(p, rpm) + p->friction_c0_nm + p->friction_c1_nm_per_rpm * speed;
        indicated = dir * burnt * full_load_indicated;
    }

    /* 3. Start air, from the receiver, in the commanded direction. */
    double air_start = 0.0;
    const bool admitted = in->start_air && (dir != 0.0) && (s->receiver_bar >= p->receiver_min_bar);
    if (admitted && (p->air_start_cut_rpm > 0.0) && (speed < p->air_start_cut_rpm)) {
        air_start = dir * p->air_start_torque_nm * (1.0 - speed / p->air_start_cut_rpm);
    }

    /* 4. Friction opposes motion; at standstill it is static, up to c0 either way. */
    const double drive = indicated + air_start - in->load_torque_nm;
    double friction;
    if (rpm > 0.0) {
        friction = p->friction_c0_nm + p->friction_c1_nm_per_rpm * speed;
    } else if (rpm < 0.0) {
        friction = -(p->friction_c0_nm + p->friction_c1_nm_per_rpm * speed);
    } else {
        friction = ts_clamp(drive, -p->friction_c0_nm, p->friction_c0_nm);
    }

    /* 5. Shaft dynamics, signed. Losses alone never turn the shaft through zero:
     *    a step that would cross zero stops it there. */
    const double net = drive - friction;
    double omega = rpm * TS_RPM_TO_RAD_S + (net / p->inertia_kgm2) * dt;
    if ((rpm > 0.0 && omega < 0.0) || (rpm < 0.0 && omega > 0.0)) {
        omega = 0.0;
    }
    s->rpm = omega / TS_RPM_TO_RAD_S;

    /* 6. Turbocharger follows the fuel actually burnt. */
    if (p->boost_tau_s > 0.0) {
        s->boost_frac += (burnt - s->boost_frac) * (dt / p->boost_tau_s);
    } else {
        s->boost_frac = burnt;
    }
    s->boost_frac = ts_clamp(s->boost_frac, 0.0, 1.0);

    /* 7. Starting-air receiver: drawn down while admitted, refilled by the compressor. */
    double receiver = s->receiver_bar;
    if (admitted) {
        receiver -= p->air_use_bar_per_s * dt;
    }
    receiver += p->compressor_bar_per_s * dt;
    s->receiver_bar = ts_clamp(receiver, 0.0, p->receiver_max_bar);

    /* 8. Placeholder thermal state, and lube oil from the electric pumps. */
    const double coolant_target = (speed > 0.0) ? (p->coolant_warm_c + p->coolant_gain_c_per_pct * fuel)
                                                : p->coolant_initial_c;
    if (p->coolant_tau_s > 0.0) {
        s->coolant_temp_c += (coolant_target - s->coolant_temp_c) * ts_min(dt / p->coolant_tau_s, 1.0);
    }
    const double oil_target = in->lube_oil_pumps ? p->oil_nominal_kpa : 0.0;
    if (p->oil_tau_s > 0.0) {
        s->oil_pressure_kpa += (oil_target - s->oil_pressure_kpa) * ts_min(dt / p->oil_tau_s, 1.0);
    } else {
        s->oil_pressure_kpa = oil_target;
    }

    /* 9. Telemetry. */
    s->fuel_index_pct = fuel;
    s->air_frac = air;
    s->burnt_frac = burnt;
    s->indicated_torque_nm = indicated;
    s->friction_torque_nm = friction;
    s->air_start_torque_nm = air_start;
    s->load_torque_nm = in->load_torque_nm;
    s->brake_torque_nm = indicated - friction;
    s->net_torque_nm = net;
}
