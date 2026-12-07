/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file load_external.c
 * @brief The external load (v1.1): the crane's hydraulics here, its mechanics a
 *        peer's. See load.h, OC_LOAD_EXTERNAL.
 *
 * A step, at the bench's 10 ms:
 *   1. each movement's load pressure from the peer's forces of the step before
 *      (force / displacement: the pump's pressure lags by its own 0.25 s, 25
 *      steps, so one step more is small);
 *   2. the hydraulics (crane_hyd_step()): stalls, flow, the share and the
 *      torque on the engine, exactly as for the kinematic crane;
 *   3. one exchange: the speed targets and force limits out, the joints, their
 *      speeds and forces and the hook back;
 *   4. the state the trace and OC_CRANE_SENSORS read, from the peer's answer.
 */

#include "load_external.h"

#include <math.h>
#include <string.h>

#define EXT_PI 3.14159265358979323846
#define EXT_G 9.81           /* m/s², as crane.c */
#define EXT_PA_PER_BAR 1e5

const char *const OC_EXTERNAL_TO_PEER[OC_EXT_N_TO_PEER] = {
    "hoist.speed_m_s", "hoist.fmax_n",   "luff.speed_rad_s", "luff.fmax_nm",  "tele.speed_m_s",
    "tele.fmax_n",     "slew.speed_rad_s", "slew.fmax_nm",   "hook_t",        "reeving",
    "pose.rope_m",     "pose.luff_deg",  "pose.boom_m",      "pose.slew_deg",
};

const char *const OC_EXTERNAL_TO_BENCH[OC_EXT_N_TO_BENCH] = {
    "rope_m",       "luff_rad",      "boom_m",       "slew_rad",     "hoist.speed_m_s",
    "luff.speed_rad_s", "tele.speed_m_s", "slew.speed_rad_s", "hoist.force_n", "luff.torque_nm",
    "tele.force_n", "slew.torque_nm", "hook.dx_m",    "hook.dy_m",    "hook.z_m",
};

static double clamp(double v, double lo, double hi) {
    if (!(v >= lo)) {
        return lo;
    }
    return (v > hi) ? hi : v;
}

static double positive(double v) {
    return (v > 0.0) ? v : 0.0;
}

void oc_load_external_init(OcLoadExternal *e, const CraneParams *p, const HydraulicPumpParams *pump) {
    memset(e, 0, sizeof(*e));
    e->crane.params = p;
    e->crane.pump = pump;
    e->crane.external = true;
    crane_init(&e->crane.state, p, pump);
    e->pose[CRANE_HOIST] = e->crane.state.rope_m;
    e->pose[CRANE_LUFF] = e->crane.state.luff_rad * 180.0 / EXT_PI;
    e->pose[CRANE_TELE] = e->crane.state.boom_m;
    e->pose[CRANE_SLEW] = 0.0;
}

/* The scenario's pose (crane.pose.*): on each change it becomes the pose the peer starts from, as
 * crane_pose() in load.c sets the kinematic crane's. */
static void external_pose(OcLoadExternal *e, const OcSignals *sig) {
    for (size_t a = 0U; a < (size_t)CRANE_AXES; a++) {
        if (sig->crane_pose[a] != e->crane.pose_signal[a]) {
            e->crane.pose_signal[a] = sig->crane_pose[a];
            e->pose[a] = sig->crane_pose[a];
        }
    }
}

/* The slewing motor's pressure, from the peer's torque: the brake valves' while braking, as slew_move()
 * in crane.c decides it. */
static double slew_bar(const OcLoadExternal *e, double target_rad_s) {
    const CraneParams *p = e->crane.params;
    const double w = e->crane.state.slew_rad_s;
    if (target_rad_s == 0.0 && w == 0.0) {
        return 0.0;
    }
    const bool braking = (fabs(target_rad_s) < fabs(w)) && ((target_rad_s * w) >= 0.0);
    return braking ? p->lowering_bar
                   : (fabs(e->force[CRANE_SLEW]) / crane_disp_m3(p, CRANE_SLEW) / EXT_PA_PER_BAR);
}

double oc_load_external_step(OcLoadExternal *e, const OcSignals *sig, double engine_rpm, double dt) {
    const CraneParams *p = e->crane.params;
    const HydraulicPumpParams *pump = e->crane.pump;
    CraneState *s = &e->crane.state;
    external_pose(e, sig);
    s->reeving = (sig->crane_reeving > 1.0) ? sig->crane_reeving : 1.0;
    double u[CRANE_AXES];
    for (size_t i = 0U; i < (size_t)CRANE_AXES; i++) {
        u[i] = clamp(e->crane.spool[i], -1.0, 1.0);
    }

    /* 1. The load pressures, from the forces of the step before. */
    const double share0 = s->share;
    const CraneLoadBar loads = {
        { positive(e->force[CRANE_HOIST]) / crane_disp_m3(p, CRANE_HOIST) / EXT_PA_PER_BAR,
          positive(e->force[CRANE_LUFF]) / crane_disp_m3(p, CRANE_LUFF) / EXT_PA_PER_BAR,
          positive(e->force[CRANE_TELE]) / crane_disp_m3(p, CRANE_TELE) / EXT_PA_PER_BAR },
        slew_bar(e, u[CRANE_SLEW] * crane_full_speed(p, CRANE_SLEW) * share0),
    };

    /* 2. The hydraulics. */
    const double torque = crane_hyd_step(s, p, pump, u, &loads, e->crane.command_pct, engine_rpm, dt);

    /* 3. The exchange: a speed target and a force limit per movement. */
    const double pmax_pa = crane_hyd_pmax_bar(pump) * EXT_PA_PER_BAR;
    const double hold_pa = OC_EXTERNAL_HOLD_FACTOR * pump->relief_pressure_bar * EXT_PA_PER_BAR;
    double out[OC_EXT_N_TO_PEER];
    for (size_t i = 0U; i < (size_t)CRANE_AXES; i++) {
        const CraneAxis a = (CraneAxis)i;
        const bool moving = !s->stalled[i];
        const bool raising = moving && ((a == CRANE_SLEW) || (u[i] > 0.0));
        out[(2U * i)] = moving ? (u[i] * crane_full_speed(p, a) * s->share) : 0.0;
        out[(2U * i) + 1U] = (raising ? pmax_pa : hold_pa) * crane_disp_m3(p, a);
    }
    out[OC_EXT_HOOK_T] = (sig->crane_hook_t > 0.0) ? sig->crane_hook_t : 0.0;
    out[OC_EXT_REEVING] = s->reeving;
    out[OC_EXT_POSE_ROPE_M] = e->pose[CRANE_HOIST];
    out[OC_EXT_POSE_LUFF_DEG] = e->pose[CRANE_LUFF];
    out[OC_EXT_POSE_BOOM_M] = e->pose[CRANE_TELE];
    out[OC_EXT_POSE_SLEW_DEG] = e->pose[CRANE_SLEW];
    double in[OC_EXT_N_TO_BENCH];
    if (e->failed || e->exchange == NULL || !e->exchange(e->ctx, out, in)) {
        e->failed = true;
        return torque;
    }

    /* 4. The state, as the peer gives it. */
    s->rope_m = in[OC_EXT_ROPE_M];
    s->luff_rad = in[OC_EXT_LUFF_RAD];
    s->boom_m = in[OC_EXT_BOOM_M];
    s->slew_rad = in[OC_EXT_SLEW_RAD];
    s->slew_rad_s = in[OC_EXT_SLEW_RAD_S];
    s->speed[CRANE_HOIST] = in[OC_EXT_HOIST_M_S] * 60.0;
    s->speed[CRANE_LUFF] = in[OC_EXT_LUFF_RAD_S] * 180.0 / EXT_PI;
    s->speed[CRANE_TELE] = in[OC_EXT_BOOM_M_S];
    s->speed[CRANE_SLEW] = in[OC_EXT_SLEW_RAD_S] * 60.0 / (2.0 * EXT_PI);
    e->force[CRANE_HOIST] = in[OC_EXT_HOIST_N];
    e->force[CRANE_LUFF] = in[OC_EXT_LUFF_NM];
    e->force[CRANE_TELE] = in[OC_EXT_TELE_N];
    e->force[CRANE_SLEW] = in[OC_EXT_SLEW_NM];
    e->hook_dx_m = in[OC_EXT_HOOK_DX_M];
    e->hook_dy_m = in[OC_EXT_HOOK_DY_M];
    e->hook_z_m = in[OC_EXT_HOOK_Z_M];
    /* The luffing cylinder's sensor reads the peer's luffing moment; the hook carries what its rope pulls. */
    s->cylinder_bar = positive(e->force[CRANE_LUFF]) / crane_disp_m3(p, CRANE_LUFF) / EXT_PA_PER_BAR;
    s->hook_load_t = positive(e->force[CRANE_HOIST]) * s->reeving / (EXT_G * 1000.0);
    return torque;
}
