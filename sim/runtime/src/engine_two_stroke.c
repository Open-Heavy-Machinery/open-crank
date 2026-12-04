/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine_two_stroke.c
 * @brief The two-stroke engine behind the plant interface (engine.h, kind
 *        OC_ENGINE_TWO_STROKE): the s50me plant and its engine control
 *        system, on the vessel's bus (docs/bus-interface.md, "The two-stroke
 *        engine's control interface").
 */

#include "engine_kinds.h"

#include <string.h>

#include <opencrank/oc_me_msgs.h>

void oc_two_stroke_init(OcTwoStrokeSim *v, const OcVesselConfig *cfg) {
    memset(v, 0, sizeof(*v));
    v->cfg = cfg;
    two_stroke_init(&v->plant, cfg->plant);
    engine_ecs_init(&v->ecs);
}

bool oc_two_stroke_rx(OcTwoStrokeSim *v, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted) {
    OcMeTelegraph t;
    if (!oc_decode_me_telegraph(f, &t)) {
        return false;
    }
    /* SR-19: a telegraph whose checksum does not match is not an order; to the
     * control system it is a frame that never came. An unpowered system hears nothing. */
    if (!sig->key_on || !oc_me_telegraph_checksum_ok(f) || !t.order_valid) {
        v->telegraph_rejected++;
    } else {
        engine_ecs_order(&v->ecs, (double)t.speed_order_rpm, t.reset);
        v->telegraph_accepted++;
        (*accepted)++;
    }
    return true;
}

void oc_two_stroke_control(OcTwoStrokeSim *v, const OcSignals *sig, uint32_t step_ms) {
    /* Faults the scenario sets on the engine itself. */
    if (sig->fault_start_air_lost) {
        v->plant.receiver_bar = 0.0; /* vented */
    }

    /* The control system reads its sensors and decides. */
    const EngineEcsInputs in = {
        .power_on = sig->key_on,
        .rpm = v->plant.rpm,
        .oil_kpa = v->plant.oil_pressure_kpa,
        .coolant_c = (sig->fault_coolant_c != 0.0) ? sig->fault_coolant_c : v->plant.coolant_temp_c,
        .receiver_bar = v->plant.receiver_bar,
        .local_control = sig->local_control,
        .local_order_rpm = sig->local_order_rpm,
        .local_reset = sig->local_reset,
    };
    engine_ecs_step(&v->ecs, v->cfg->ecs, &in, step_ms, &v->cmd);
    if (sig->fault_lube_oil_pumps) {
        v->cmd.lube_oil_pumps = false;
    }
}

void oc_two_stroke_physics(OcTwoStrokeSim *v, double load_nm, double dt) {
    v->load_torque_nm = load_nm;
    v->cmd.load_torque_nm = load_nm;
    two_stroke_step(&v->plant, v->cfg->plant, &v->cmd, dt);
}

bool oc_two_stroke_status_due(const OcTwoStrokeSim *v, const OcSignals *sig, uint32_t t_ms, J1939Frame *f) {
    const uint32_t period = v->cfg->status_period_ms;
    if (!sig->key_on || sig->fault_engine_tx_lost || period == 0U || (t_ms % period) != 0U) {
        return false;
    }
    const EngineEcs *e = &v->ecs;
    const OcMeStatus s = {
        .speed_valid = true,
        .speed_rpm = (float)v->plant.rpm,
        .fuel_valid = true,
        .fuel_index_pct = (float)e->fuel_index_pct,
        .receiver_valid = true,
        .receiver_bar = (float)v->plant.receiver_bar,
        .state = e->state,
        .local_control = e->local_control,
        .blowers = e->blowers,
        .shutdown = e->state == OC_ME_STATE_SHUTDOWN,
        .slowdown = e->slowdown,
        .remote_lost = e->remote_lost,
        .start_blocked = e->start_blocked,
        .shutdown_cause = e->shutdown_cause,
        .slowdown_cause = e->slowdown_cause,
    };
    oc_encode_me_status(&s, v->cfg->engine_address, f);
    return true;
}
