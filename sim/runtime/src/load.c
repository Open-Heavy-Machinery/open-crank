/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file load.c
 * @brief The load port: one switch per call over the kinds of load. See load.h.
 */

#include <opencrank/runtime/load.h>

#include <string.h>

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

void oc_load_pump_command(OcLoad *l, double command_pct) {
    if (l->kind == OC_LOAD_PUMP) {
        l->u.pump.command_pct = command_pct;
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
    default:
        break;
    }
}
