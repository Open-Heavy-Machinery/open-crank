/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file crane.c
 * @brief The crane's plant (v0.9). See crane.h.
 */

#include <opencrank/crane.h>

#include <math.h>
#include <string.h>

#define CRANE_PI 3.14159265358979323846
#define CRANE_G 9.81             /* m/s² */
#define CRANE_PA_PER_BAR 1e5
#define CRANE_MIN_RADIUS_M 0.5   /* the chart is read at no less than this radius */

static double clamp(double v, double lo, double hi) {
    if (!(v >= lo)) {
        return lo;
    }
    return (v > hi) ? hi : v;
}

static double deg(double rad) {
    return rad * 180.0 / CRANE_PI;
}

static double rad(double d) {
    return d * CRANE_PI / 180.0;
}

/* The luffing cylinder's displacement per radian of luff [m³/rad]. */
static double luff_m3_per_rad(const CraneParams *p) {
    return p->luff_l_per_deg * 1e-3 * 180.0 / CRANE_PI;
}

/* The slewing motor's displacement per radian of the superstructure [m³/rad]. */
static double slew_m3_per_rad(const CraneParams *p) {
    return p->slew_l_per_rev * 1e-3 / (2.0 * CRANE_PI);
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

double crane_chart_t(const CraneParams *p, double boom_m, double radius_m) {
    const double r = (radius_m > CRANE_MIN_RADIUS_M) ? radius_m : CRANE_MIN_RADIUS_M;
    const double by_moment = plant_table_lookup(&p->chart_moment_tm, boom_m) / r;
    const double most = plant_table_lookup(&p->chart_max_t, boom_m);
    return (by_moment < most) ? by_moment : most;
}

/* The load moment about the pivot [Nm]: the hook at the boom's head and the boom at its centre of gravity. */
static double luff_moment_nm(const CraneParams *p, double luff_rad, double boom_m, double hook_load_t) {
    const double arm = boom_m * cos(luff_rad);
    return CRANE_G * 1000.0 * ((hook_load_t * arm) + (p->boom_mass_t * p->boom_cg_frac * arm));
}

double crane_cylinder_bar(const CraneParams *p, double luff_rad, double boom_m, double hook_load_t) {
    return luff_moment_nm(p, luff_rad, boom_m, hook_load_t) / luff_m3_per_rad(p) / CRANE_PA_PER_BAR;
}

double crane_load_from_cylinder_t(const CraneParams *p, double luff_rad, double boom_m, double cylinder_bar) {
    const double arm = boom_m * cos(luff_rad);
    if (!(arm > 1e-6)) {
        return 0.0;
    }
    const double moment = cylinder_bar * CRANE_PA_PER_BAR * luff_m3_per_rad(p);
    const double boom = CRANE_G * 1000.0 * p->boom_mass_t * p->boom_cg_frac * arm;
    const double load = (moment - boom) / (CRANE_G * 1000.0 * arm);
    return (load > 0.0) ? load : 0.0;
}

double crane_radius_m(const CraneParams *p, double luff_rad, double boom_m) {
    return (boom_m * cos(luff_rad)) + p->pivot_offset_m;
}

/* The boom's head above the ground [m]. */
static double head_height_m(const CraneParams *p, double luff_rad, double boom_m) {
    return p->pivot_height_m + (boom_m * sin(luff_rad));
}

double crane_hook_height_m(const CraneParams *p, const CraneState *s) {
    return head_height_m(p, s->luff_rad, s->boom_m) - (s->rope_m / s->reeving);
}

double crane_utilisation_pct(const CraneParams *p, const CraneState *s) {
    const double chart = crane_chart_t(p, s->boom_m, crane_radius_m(p, s->luff_rad, s->boom_m));
    return (chart > 0.0) ? (100.0 * s->hook_load_t / chart) : 0.0;
}

/* The rope's end stops: the two-block limit above, the drum and the ground below. */
static double clamp_rope(const CraneParams *p, const CraneState *s, double rope_m) {
    const double lo = s->reeving * p->hook_min_hang_m;
    double hi = s->reeving * head_height_m(p, s->luff_rad, s->boom_m); /* the hook rests on the ground */
    if (hi > p->rope_max_m) {
        hi = p->rope_max_m;
    }
    if (hi < lo) {
        hi = lo;
    }
    return clamp(rope_m, lo, hi);
}

void crane_init(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump) {
    memset(s, 0, sizeof(*s));
    s->luff_rad = rad(clamp(p->start_luff_deg, p->luff_min_deg, p->luff_max_deg));
    s->boom_m = clamp(p->start_boom_m, p->boom_min_m, p->boom_max_m);
    s->reeving = 1.0;
    s->rope_m = clamp_rope(p, s, p->start_rope_m);
    s->share = 1.0;
    hydraulic_pump_init(&s->pump, pump);
}

void crane_set_pose(CraneState *s, const CraneParams *p, CraneAxis axis, double value) {
    switch (axis) {
    case CRANE_HOIST:
        s->rope_m = clamp_rope(p, s, value);
        break;
    case CRANE_LUFF:
        s->luff_rad = rad(clamp(value, p->luff_min_deg, p->luff_max_deg));
        break;
    case CRANE_TELE:
        s->boom_m = clamp(value, p->boom_min_m, p->boom_max_m);
        break;
    case CRANE_SLEW:
        s->slew_rad = rad(value);
        s->slew_rad_s = 0.0;
        break;
    default:
        break;
    }
}

/* The superstructure's inertia about the slewing axis, with the boom (a rod from the axis) and the hook. */
static double slew_inertia(const CraneParams *p, const CraneState *s) {
    const double r_head = s->boom_m * cos(s->luff_rad);
    const double r_hook = crane_radius_m(p, s->luff_rad, s->boom_m);
    return p->base_inertia_kgm2 + (1000.0 * p->boom_mass_t * r_head * r_head / 3.0) +
           (1000.0 * s->hook_load_t * r_hook * r_hook);
}

/* The slew: its speed follows the target as far as relief allows. Returns the motor's pressure [bar]
 * against the pump (lowering_bar while braking: the brake valves hold the overrunning inertia). */
static double slew_move(CraneState *s, const CraneParams *p, double target_rad_s, double pmax_bar, double dt,
                        bool apply) {
    const double d = slew_m3_per_rad(p);
    const double j = slew_inertia(p, s);
    const double t_max = pmax_bar * CRANE_PA_PER_BAR * d;
    const double moving = (fabs(target_rad_s) > fabs(s->slew_rad_s)) ? target_rad_s : s->slew_rad_s;
    const double friction = (moving > 0.0) ? (1000.0 * p->slew_friction_knm)
                                           : ((moving < 0.0) ? (-1000.0 * p->slew_friction_knm) : 0.0);
    const double accel_torque = (dt > 0.0) ? (j * (target_rad_s - s->slew_rad_s) / dt) : 0.0;
    const bool braking = (fabs(target_rad_s) < fabs(s->slew_rad_s)) && ((target_rad_s * s->slew_rad_s) >= 0.0);
    double torque = accel_torque + friction;
    double w = target_rad_s;
    if (fabs(torque) > t_max) {
        torque = (torque > 0.0) ? t_max : -t_max;
        w = s->slew_rad_s + ((torque - friction) / j * dt);
        if (((target_rad_s - s->slew_rad_s) * (target_rad_s - w)) < 0.0) {
            w = target_rad_s; /* no overshoot */
        }
    }
    if (apply) {
        s->slew_rad_s = w;
        s->slew_rad += w * dt;
    }
    if (target_rad_s == 0.0 && s->slew_rad_s == 0.0) {
        return 0.0;
    }
    return braking ? p->lowering_bar : (fabs(torque) / d / CRANE_PA_PER_BAR);
}

double crane_step(CraneState *s, const CraneParams *p, const HydraulicPumpParams *pump, const CraneInputs *in,
                  const double spool[CRANE_AXES], double pump_cmd_pct, double engine_rpm, double dt) {
    s->reeving = (in->reeving > 1.0) ? in->reeving : 1.0;
    s->rope_m = clamp_rope(p, s, s->rope_m);
    s->hook_load_t = (crane_hook_height_m(p, s) > 1e-9) ? in->hook_t : 0.0;
    if (s->hook_load_t < 0.0) {
        s->hook_load_t = 0.0;
    }
    const double pmax = pump->relief_pressure_bar - pump->ls_margin_bar;
    double u[CRANE_AXES];
    for (size_t i = 0U; i < (size_t)CRANE_AXES; i++) {
        u[i] = clamp(spool[i], -1.0, 1.0);
    }

    /* Each movement's load pressure, and whether it can raise its load. */
    const double hoist_raise = (s->hook_load_t * 1000.0 * CRANE_G / s->reeving) / (p->hoist_l_per_m * 1e-3) /
                               CRANE_PA_PER_BAR;
    s->cylinder_bar = crane_cylinder_bar(p, s->luff_rad, s->boom_m, s->hook_load_t);
    const double tele_force = ((s->hook_load_t + (0.5 * p->boom_mass_t)) * 1000.0 * CRANE_G * sin(s->luff_rad)) +
                              (1000.0 * p->tele_friction_kn);
    const double tele_raise = tele_force / (p->tele_l_per_m * 1e-3) / CRANE_PA_PER_BAR;
    const double raise_bar[3] = { hoist_raise, s->cylinder_bar, tele_raise };
    double demand = 0.0;
    double load_bar = 0.0;
    bool any_stalled = false;
    for (size_t i = 0U; i < 3U; i++) {
        const bool raising = u[i] > 0.0;
        s->stalled[i] = raising && (raise_bar[i] > pmax);
        s->pressure_bar[i] = (u[i] == 0.0) ? 0.0 : (raising ? raise_bar[i] : p->lowering_bar);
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
    const double slew_full_rad_s = p->slew_full_rpm * 2.0 * CRANE_PI / 60.0;
    s->stalled[CRANE_SLEW] = false;
    s->pressure_bar[CRANE_SLEW] = slew_move(s, p, u[CRANE_SLEW] * slew_full_rad_s * s->share, pmax, dt, false);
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

    /* The movements, each at its spool times the share, within its end stops. */
    const double rope0 = s->rope_m;
    const double luff0 = s->luff_rad;
    const double boom0 = s->boom_m;
    if (!s->stalled[CRANE_LUFF]) {
        s->luff_rad = rad(clamp(deg(s->luff_rad) + (u[CRANE_LUFF] * p->luff_full_deg_s * s->share * dt),
                                p->luff_min_deg, p->luff_max_deg));
    }
    if (!s->stalled[CRANE_TELE]) {
        s->boom_m = clamp(s->boom_m + (u[CRANE_TELE] * p->tele_full_m_s * s->share * dt), p->boom_min_m,
                          p->boom_max_m);
    }
    if (!s->stalled[CRANE_HOIST]) {
        s->rope_m = s->rope_m - (u[CRANE_HOIST] * p->hoist_full_mpm * s->share * dt / 60.0);
    }
    s->rope_m = clamp_rope(p, s, s->rope_m);
    (void)slew_move(s, p, u[CRANE_SLEW] * slew_full_rad_s * s->share, pmax, dt, true);
    if (dt > 0.0) {
        s->speed[CRANE_HOIST] = (rope0 - s->rope_m) / dt * 60.0;
        s->speed[CRANE_LUFF] = deg(s->luff_rad - luff0) / dt;
        s->speed[CRANE_TELE] = (s->boom_m - boom0) / dt;
    }
    s->speed[CRANE_SLEW] = s->slew_rad_s * 60.0 / (2.0 * CRANE_PI);
    return torque;
}
