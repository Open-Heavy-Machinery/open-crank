/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file crane_hyd.c
 * @brief The crane's hydraulics (v1.1): the load-sensing pump, the flow
 *        sharing, relief and the brake valves, from each movement's load
 *        pressure. See crane.h. The kinematic plant (crane.c) and an external
 *        mechanics (v1.1, OC_LOAD_EXTERNAL) both give it their pressures.
 */

#include <opencrank/crane.h>

#include <math.h>

#define CRANE_HYD_PI 3.14159265358979323846

static double clamp(double v, double lo, double hi) {
    if (!(v >= lo)) {
        return lo;
    }
    return (v > hi) ? hi : v;
}

double crane_full_lpm(const CraneParams *p, CraneAxis axis) {
    switch (axis) {
    case CRANE_HOIST:
        return p->hoist_full_mpm * p->hoist_l_per_m;
    case CRANE_LUFF:
        return p->luff_full_deg_s * 60.0 * p->luff_l_per_deg;
    case CRANE_TELE:
        return p->tele_full_m_s * 60.0 * p->tele_l_per_m;
    case CRANE_SLEW:
        return p->slew_full_rpm * p->slew_l_per_rev;
    default:
        return 0.0;
    }
}

double crane_hyd_pmax_bar(const HydraulicPumpParams *pump) {
    return pump->relief_pressure_bar - pump->ls_margin_bar;
}

double crane_hyd_step(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump,
                      const double u[CRANE_AXES], const CraneLoadBar *loads, double pump_cmd_pct, double engine_rpm,
                      double dt) {
    const double pmax = crane_hyd_pmax_bar(pump);
    double demand = 0.0;
    double load_bar = 0.0;
    bool any_stalled = false;
    for (size_t i = 0U; i < 3U; i++) {
        const bool raising = u[i] > 0.0;
        s->stalled[i] = raising && (loads->raise_bar[i] > pmax);
        s->pressure_bar[i] = (u[i] == 0.0) ? 0.0 : (raising ? loads->raise_bar[i] : p->lowering_bar);
        if (s->stalled[i]) {
            any_stalled = true;
        } else {
            demand += fabs(u[i]) * crane_full_lpm(p, (CraneAxis)i);
        }
        if (s->pressure_bar[i] > load_bar) {
            load_bar = s->pressure_bar[i];
        }
    }
    /* The slew's pressure, from its target at the last step's share (one step behind: 10 ms). */
    s->stalled[CRANE_SLEW] = false;
    s->pressure_bar[CRANE_SLEW] = loads->slew_bar;
    demand += fabs(u[CRANE_SLEW]) * crane_full_lpm(p, CRANE_SLEW);
    if (s->pressure_bar[CRANE_SLEW] > load_bar) {
        load_bar = s->pressure_bar[CRANE_SLEW];
    }
    s->demand_lpm = demand;

    /* The pump: the controller's command, but no more than the spools ask for at this speed. Against relief
     * alone it holds relief at a small displacement. */
    const double pump_max_lpm = pump->displacement_max_cc_rev * engine_rpm * pump->gear_ratio / 1000.0;
    double disp_pct = 0.0;
    if (pump_max_lpm > 1.0) {
        disp_pct = 100.0 * demand / pump_max_lpm;
        if (disp_pct > pump_cmd_pct) {
            disp_pct = pump_cmd_pct;
        }
        if (any_stalled && (disp_pct < (2.0 * pump->active_threshold_pct))) {
            const double floor = 2.0 * pump->active_threshold_pct;
            disp_pct = (pump_cmd_pct < floor) ? pump_cmd_pct : floor;
        }
    }
    const double torque = hydraulic_pump_step(&s->pump, pump, disp_pct, load_bar, engine_rpm, dt);
    s->share = (demand > 0.0) ? clamp(s->pump.flow_lpm / demand, 0.0, 1.0) : 1.0;
    return torque;
}

double crane_disp_m3(const CraneParams *p, CraneAxis axis) {
    switch (axis) {
    case CRANE_HOIST:
        return p->hoist_l_per_m * 1e-3;
    case CRANE_LUFF:
        return p->luff_l_per_deg * 1e-3 * 180.0 / CRANE_HYD_PI;
    case CRANE_TELE:
        return p->tele_l_per_m * 1e-3;
    case CRANE_SLEW:
        return p->slew_l_per_rev * 1e-3 / (2.0 * CRANE_HYD_PI);
    default:
        return 1.0;
    }
}

double crane_full_speed(const CraneParams *p, CraneAxis axis) {
    switch (axis) {
    case CRANE_HOIST:
        return p->hoist_full_mpm / 60.0;
    case CRANE_LUFF:
        return p->luff_full_deg_s * CRANE_HYD_PI / 180.0;
    case CRANE_TELE:
        return p->tele_full_m_s;
    case CRANE_SLEW:
        return p->slew_full_rpm * 2.0 * CRANE_HYD_PI / 60.0;
    default:
        return 0.0;
    }
}
