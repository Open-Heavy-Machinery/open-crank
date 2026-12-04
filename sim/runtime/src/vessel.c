/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file vessel.c
 * @brief The machine `vessel`: the two-stroke engine, its control system and
 *        the propeller. See vessel.h.
 */

#include <opencrank/runtime/vessel.h>

#include <string.h>

#include <opencrank/oc_me_msgs.h>

void oc_vessel_init(OcVesselSim *v, const OcVesselConfig *cfg) {
    memset(v, 0, sizeof(*v));
    two_stroke_init(&v->plant, cfg->plant);
    engine_ecs_init(&v->ecs);
}

bool oc_vessel_rx(OcVesselSim *v, const OcSignals *sig, const J1939Frame *f) {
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
    }
    return true;
}

double oc_vessel_heavy_factor(const OcVesselConfig *cfg, const OcSignals *sig) {
    return (sig->prop_heavy_factor > 0.0) ? sig->prop_heavy_factor : propeller_heavy_curve_factor(cfg->propeller);
}

void oc_vessel_step(OcVesselSim *v, const OcVesselConfig *cfg, const OcSignals *sig, uint32_t step_ms) {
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
    engine_ecs_step(&v->ecs, cfg->ecs, &in, step_ms, &v->cmd);
    if (sig->fault_lube_oil_pumps) {
        v->cmd.lube_oil_pumps = false;
    }

    /* The propeller loads the shaft; the plant answers. */
    v->load_torque_nm =
        propeller_torque_nm(cfg->propeller, v->plant.rpm, oc_vessel_heavy_factor(cfg, sig), sig->prop_emergence);
    v->cmd.load_torque_nm = v->load_torque_nm;
    two_stroke_step(&v->plant, cfg->plant, &v->cmd, (double)step_ms / 1000.0);
}

void oc_vessel_status_frame(const OcVesselSim *v, const OcVesselConfig *cfg, J1939Frame *f) {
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
    oc_encode_me_status(&s, cfg->engine_address, f);
}
