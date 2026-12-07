/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file load.c
 * @brief The load port: one switch per call over the kinds of load. See load.h.
 */

#include <opencrank/runtime/load.h>

#include <string.h>

#include "load_external.h"

void oc_load_init_pump(OcLoad *l, const HydraulicPumpParams *p, size_t engine) {
    memset(l, 0, sizeof(*l));
    l->kind = OC_LOAD_PUMP;
    l->engine = engine;
    l->u.pump.params = p;
    hydraulic_pump_init(&l->u.pump.state, p);
}

void oc_load_init_propeller(OcLoad *l, const PropellerParams *p, size_t engine) {
    memset(l, 0, sizeof(*l));
    l->kind = OC_LOAD_PROPELLER;
    l->engine = engine;
    l->u.propeller.params = p;
}

void oc_load_init_elec(OcLoad *l, const ElecParams *p) {
    memset(l, 0, sizeof(*l));
    l->kind = OC_LOAD_ELEC;
    l->engine = 0U;
    l->u.elec.params = p;
    elec_init(&l->u.elec.state);
}

void oc_load_init_crane(OcLoad *l, const CraneParams *p, const HydraulicPumpParams *pump, size_t engine) {
    memset(l, 0, sizeof(*l));
    l->kind = OC_LOAD_CRANE;
    l->engine = engine;
    l->u.crane.params = p;
    l->u.crane.pump = pump;
    crane_init(&l->u.crane.state, p, pump);
}

void oc_load_init_external(OcLoad *l, const CraneParams *p, const HydraulicPumpParams *pump, size_t engine) {
    memset(l, 0, sizeof(*l));
    l->kind = OC_LOAD_EXTERNAL;
    l->engine = engine;
    oc_load_external_init(&l->u.external, p, pump);
}

void oc_load_external_attach(OcLoad *l, OcExternalExchange exchange, void *ctx) {
    if (l->kind == OC_LOAD_EXTERNAL) {
        l->u.external.exchange = exchange;
        l->u.external.ctx = ctx;
    }
}

bool oc_load_external_failed(const OcLoad *l) {
    return (l->kind == OC_LOAD_EXTERNAL) && l->u.external.failed;
}

const OcLoadCrane *oc_load_crane(const OcLoad *l) {
    if (l->kind == OC_LOAD_CRANE) {
        return &l->u.crane;
    }
    if (l->kind == OC_LOAD_EXTERNAL) {
        return &l->u.external.crane;
    }
    return NULL;
}

void oc_load_pump_command(OcLoad *l, double command_pct) {
    if (l->kind == OC_LOAD_PUMP) {
        l->u.pump.command_pct = command_pct;
    } else if (l->kind == OC_LOAD_CRANE) {
        l->u.crane.command_pct = command_pct;
    } else if (l->kind == OC_LOAD_EXTERNAL) {
        l->u.external.crane.command_pct = command_pct;
    } else {
        /* no pump */
    }
}

void oc_load_crane_spools(OcLoad *l, const double spool[CRANE_AXES]) {
    OcLoadCrane *c = (l->kind == OC_LOAD_CRANE) ? &l->u.crane
                     : ((l->kind == OC_LOAD_EXTERNAL) ? &l->u.external.crane : NULL);
    if (c != NULL) {
        for (size_t i = 0U; i < (size_t)CRANE_AXES; i++) {
            c->spool[i] = spool[i];
        }
    }
}

void oc_load_elec_breaker(OcLoad *l, size_t i, bool close) {
    if (l->kind == OC_LOAD_ELEC) {
        elec_order_breaker(&l->u.elec.state, l->u.elec.params, i, close);
    }
}

void oc_load_elec_shed(OcLoad *l, bool shed) {
    if (l->kind == OC_LOAD_ELEC) {
        elec_order_shed(&l->u.elec.state, shed);
    }
}

/* The propeller's heavy-running factor: prop.heavy_factor, or its heavy curve's when that is 0. */
static double heavy_factor(const PropellerParams *p, const OcSignals *sig) {
    return (sig->prop_heavy_factor > 0.0) ? sig->prop_heavy_factor : propeller_heavy_curve_factor(p);
}

/* The switchboard's own controls (elec.genN.close, elec.shed): an order on
 * each change, as a hand on the switchboard would give it. The PMS's orders
 * arrive through oc_load_elec_breaker() instead. */
static void elec_local_orders(OcLoadElec *e, const OcSignals *sig, size_t n) {
    for (size_t i = 0U; i < n && i < ELEC_MAX_GENERATORS; i++) {
        if (sig->elec_close[i] != e->close_signal[i]) {
            e->close_signal[i] = sig->elec_close[i];
            elec_order_breaker(&e->state, e->params, i, sig->elec_close[i]);
        }
    }
    if (sig->elec_shed != e->shed_signal) {
        e->shed_signal = sig->elec_shed;
        elec_order_shed(&e->state, sig->elec_shed);
    }
}

/* The scenario's pose (crane.pose.*): set on each change, as a start; the boom first, then the rope, with
 * the scenario's falls (the rope's end stops depend on them). */
static void crane_pose(OcLoadCrane *c, const OcSignals *sig) {
    static const CraneAxis ORDER[CRANE_AXES] = { CRANE_LUFF, CRANE_TELE, CRANE_SLEW, CRANE_HOIST };
    c->state.reeving = (sig->crane_reeving > 1.0) ? sig->crane_reeving : 1.0;
    for (size_t k = 0U; k < (size_t)CRANE_AXES; k++) {
        const CraneAxis a = ORDER[k];
        if (sig->crane_pose[a] != c->pose_signal[a]) {
            c->pose_signal[a] = sig->crane_pose[a];
            crane_set_pose(&c->state, c->params, a, sig->crane_pose[a]);
        }
    }
}

void oc_load_step(OcLoad *l, const OcLoadView *v, uint32_t dt_ms, double torque[OC_SIG_MAX_ENGINES]) {
    const double dt = (double)dt_ms / 1000.0;
    switch (l->kind) {
    case OC_LOAD_PUMP:
        torque[l->engine] = hydraulic_pump_step(&l->u.pump.state, l->u.pump.params, l->u.pump.command_pct,
                                                v->sig->hoist_load_bar, v->rpm[l->engine], dt);
        break;
    case OC_LOAD_PROPELLER: {
        const PropellerParams *p = l->u.propeller.params;
        torque[l->engine] = propeller_torque_nm(p, v->rpm[l->engine], heavy_factor(p, v->sig), v->sig->prop_emergence);
        break;
    }
    case OC_LOAD_ELEC: {
        OcLoadElec *e = &l->u.elec;
        elec_local_orders(e, v->sig, v->n_engines);
        ElecInputs in;
        memset(&in, 0, sizeof(in));
        in.n = (v->n_engines > ELEC_MAX_GENERATORS) ? ELEC_MAX_GENERATORS : v->n_engines;
        for (size_t i = 0U; i < in.n; i++) {
            in.rpm[i] = v->rpm[i];
        }
        in.essential_kw = v->sig->elec_essential_kw;
        in.nonessential_kw = v->sig->elec_nonessential_kw;
        elec_step(&e->state, e->params, &in, dt_ms);
        for (size_t i = 0U; i < in.n; i++) {
            torque[i] = e->state.torque_nm[i];
        }
        break;
    }
    case OC_LOAD_CRANE: {
        OcLoadCrane *c = &l->u.crane;
        crane_pose(c, v->sig);
        const CraneInputs in = { v->sig->crane_hook_t, v->sig->crane_reeving };
        torque[l->engine] = crane_step(&c->state, c->params, c->pump, &in, c->spool, c->command_pct,
                                       v->rpm[l->engine], dt);
        break;
    }
    case OC_LOAD_EXTERNAL:
        torque[l->engine] = oc_load_external_step(&l->u.external, v->sig, v->rpm[l->engine], dt);
        break;
    default:
        break;
    }
}
