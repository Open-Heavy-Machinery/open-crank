/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine_ecs.c
 * @brief Simulated engine control system of the two-stroke engine. See engine_ecs.h.
 */

#include <opencrank/engine_ecs.h>

#include <math.h>
#include <string.h>

static double ecs_clamp(double v, double lo, double hi) {
    if (!(v >= lo)) { /* also catches NaN */
        return lo;
    }
    return (v > hi) ? hi : v;
}

static int ecs_sign(double v) {
    return (v > 0.0) ? 1 : ((v < 0.0) ? -1 : 0);
}

void engine_ecs_init(EngineEcs *e) {
    memset(e, 0, sizeof(*e));
    e->state = OC_ME_STATE_OFF;
}

void engine_ecs_order(EngineEcs *e, double speed_order_rpm, bool reset) {
    e->order_seen = true;
    e->order_held_rpm = speed_order_rpm;
    e->order_t_ms = e->t_ms;
    e->remote_reset = reset;
}

/* The order in force: local control's, a fresh remote one, or the last valid
 * remote one held when the remote control has gone quiet (with its alarm). */
static double select_order(EngineEcs *e, const EngineEcsParams *p, const EngineEcsInputs *in) {
    const uint32_t age_ms = e->t_ms - e->order_t_ms; /* wrap-safe */
    e->remote_lost = e->order_seen && (age_ms > p->order_timeout_ms);
    e->local_control = in->local_control;
    if (in->local_control) {
        return in->local_order_rpm;
    }
    return e->order_seen ? e->order_held_rpm : 0.0;
}

/* The setpoint's target: the order's magnitude within the direction's range,
 * the slowdown's limit, and never inside the barred range. */
static double target_for(const EngineEcs *e, const EngineEcsParams *p, double order) {
    const double max = (e->direction < 0) ? p->max_astern_rpm : p->max_ahead_rpm;
    double t = ecs_clamp(fabs(order), p->min_order_rpm, max);
    if (e->slowdown && t > p->slowdown_rpm) {
        t = p->slowdown_rpm;
    }
    if (t > p->barred_low_rpm && t < p->barred_high_rpm) {
        t = p->barred_low_rpm;
    }
    return t;
}

/* Load programme: the setpoint ramps, and jumps across the barred range. */
static void ramp_setpoint(EngineEcs *e, const EngineEcsParams *p, double dt) {
    const double step = p->ramp_rpm_per_s * dt;
    if (e->setpoint_rpm < e->target_rpm) {
        e->setpoint_rpm = (e->target_rpm - e->setpoint_rpm > step) ? e->setpoint_rpm + step : e->target_rpm;
        if (e->setpoint_rpm > p->barred_low_rpm && e->setpoint_rpm < p->barred_high_rpm) {
            e->setpoint_rpm = p->barred_high_rpm;
        }
    } else if (e->setpoint_rpm > e->target_rpm) {
        e->setpoint_rpm = (e->setpoint_rpm - e->target_rpm > step) ? e->setpoint_rpm - step : e->target_rpm;
        if (e->setpoint_rpm > p->barred_low_rpm && e->setpoint_rpm < p->barred_high_rpm) {
            e->setpoint_rpm = p->barred_low_rpm;
        }
    } else {
        /* at the target */
    }
}

/* PI governor on the speed's magnitude, with conditional-integration anti-windup. */
static double governor(EngineEcs *e, const EngineEcsParams *p, double speed, double dt) {
    const double error = e->setpoint_rpm - speed;
    const double proportional = p->kp_pct_per_rpm * error;
    const double unclamped = proportional + e->integrator_pct;
    const bool up_into_limit = (unclamped >= 100.0) && (error > 0.0);
    const bool down_into_limit = (unclamped <= 0.0) && (error < 0.0);
    if (!up_into_limit && !down_into_limit) {
        e->integrator_pct = ecs_clamp(e->integrator_pct + p->ki_pct_per_rpm_s * error * dt, 0.0, 100.0);
    }
    return ecs_clamp(proportional + e->integrator_pct, 0.0, 100.0);
}

static void start(EngineEcs *e, int direction) {
    e->direction = direction;
    e->state = OC_ME_STATE_STARTING;
    e->start_time_s = 0.0;
}

static void shut_down(EngineEcs *e, OcMeShutdownCause cause) {
    e->state = OC_ME_STATE_SHUTDOWN;
    e->shutdown_cause = cause;
}

void engine_ecs_step(EngineEcs *e, const EngineEcsParams *p, const EngineEcsInputs *in, uint32_t dt_ms,
                     TwoStrokeInputs *out) {
    const double dt = (double)dt_ms / 1000.0;
    const double rpm = in->rpm;
    const double speed = fabs(rpm);
    e->t_ms += dt_ms;

    const double order = select_order(e, p, in);
    e->order_rpm = order;
    const int order_dir = ecs_sign(order);
    if (order_dir == 0) {
        e->start_blocked = false;
    }

    const bool reset = in->local_control ? in->local_reset : e->remote_reset;
    const bool reset_edge = reset && !e->reset_prev;
    e->reset_prev = reset;

    /* Slowdown on high jacket-water temperature, with hysteresis. */
    if (in->coolant_c > p->coolant_slowdown_c) {
        e->slowdown = true;
    } else if (in->coolant_c < p->coolant_reset_c) {
        e->slowdown = false;
    } else {
        /* within the hysteresis band: unchanged */
    }
    e->slowdown_cause = e->slowdown ? OC_ME_SLOWDOWN_COOLANT : OC_ME_SLOWDOWN_NONE;

    if (!in->power_on) {
        engine_ecs_init(e);
    } else {
        /* Shutdowns: overspeed in any moving state; low lube oil while running. */
        const bool moving = (e->state == OC_ME_STATE_STARTING) || (e->state == OC_ME_STATE_RUNNING) ||
                            (e->state == OC_ME_STATE_STOPPING);
        if (moving && speed > p->overspeed_rpm) {
            shut_down(e, OC_ME_SHUTDOWN_OVERSPEED);
        } else if ((e->state == OC_ME_STATE_RUNNING) && (in->oil_kpa < p->lube_oil_min_kpa)) {
            shut_down(e, OC_ME_SHUTDOWN_LUBE_OIL);
        } else {
            /* no new shutdown */
        }

        switch (e->state) {
        case OC_ME_STATE_OFF:
            e->state = OC_ME_STATE_READY;
            break;
        case OC_ME_STATE_READY:
            e->direction = 0;
            if ((order_dir != 0) && !e->start_blocked) {
                if (in->receiver_bar < p->start_air_min_bar) {
                    e->start_blocked = true;
                } else {
                    start(e, order_dir);
                }
            }
            break;
        case OC_ME_STATE_STARTING:
            e->start_time_s += dt;
            if (order_dir != e->direction) {
                e->state = OC_ME_STATE_READY; /* order withdrawn or reversed before firing */
            } else if ((rpm * (double)e->direction) >= p->firing_rpm) {
                e->state = OC_ME_STATE_RUNNING;
                e->setpoint_rpm = speed;
                e->integrator_pct = p->start_fuel_pct;
            } else if ((e->start_time_s > p->max_start_s) || (in->receiver_bar < p->start_air_min_bar)) {
                e->state = OC_ME_STATE_READY;
                e->start_blocked = true;
            } else {
                /* still on start air */
            }
            break;
        case OC_ME_STATE_RUNNING:
            if (order_dir != e->direction) {
                e->state = OC_ME_STATE_STOPPING; /* stop, or the first half of a reversal */
            } else if (speed < p->stopped_rpm) {
                e->state = OC_ME_STATE_READY;    /* stalled */
            } else {
                /* under the governor */
            }
            break;
        case OC_ME_STATE_STOPPING:
            if ((order_dir == e->direction) && ((rpm * (double)e->direction) >= p->firing_rpm)) {
                e->state = OC_ME_STATE_RUNNING;  /* order back in the same direction while still turning */
                e->setpoint_rpm = speed;
                e->integrator_pct = p->start_fuel_pct;
            } else if ((order_dir == -e->direction) && (speed < p->reverse_rpm) && !e->start_blocked &&
                       (in->receiver_bar >= p->start_air_min_bar)) {
                start(e, order_dir);             /* start air brakes and reverses */
            } else if (speed < p->stopped_rpm) {
                e->state = OC_ME_STATE_READY;
            } else {
                /* running down */
            }
            break;
        case OC_ME_STATE_SHUTDOWN:
            if (reset_edge && (speed < p->stopped_rpm)) {
                e->state = OC_ME_STATE_READY;
                e->shutdown_cause = OC_ME_SHUTDOWN_NONE;
            }
            break;
        default:
            e->state = OC_ME_STATE_READY;
            break;
        }
    }

    /* Outputs. */
    double fuel = 0.0;
    bool start_air = false;
    switch (e->state) {
    case OC_ME_STATE_STARTING:
        start_air = true;
        e->blowers = true;
        e->integrator_pct = 0.0;
        break;
    case OC_ME_STATE_RUNNING:
        e->target_rpm = target_for(e, p, order);
        ramp_setpoint(e, p, dt);
        fuel = governor(e, p, speed, dt);
        if (fuel < p->blowers_on_below_pct) {
            e->blowers = true;
        } else if (fuel > p->blowers_off_above_pct) {
            e->blowers = false;
        } else {
            /* hysteresis band: unchanged */
        }
        break;
    case OC_ME_STATE_STOPPING:
        e->blowers = true;
        e->integrator_pct = 0.0;
        break;
    default:
        e->blowers = false;
        e->integrator_pct = 0.0;
        break;
    }
    e->fuel_index_pct = fuel;

    out->fuel_index_pct = fuel;
    out->direction = e->direction;
    out->start_air = start_air;
    out->blowers = e->blowers;
    out->lube_oil_pumps = in->power_on;
}
