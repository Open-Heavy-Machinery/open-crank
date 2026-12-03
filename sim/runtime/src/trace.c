/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file trace.c
 * @brief CSV trace of a run. See trace.h.
 */

#include <opencrank/runtime/trace.h>

const char *oc_ecu_state_name(EngineEcuState s) {
    switch (s) {
    case ECU_STATE_OFF:
        return "OFF";
    case ECU_STATE_STOPPED:
        return "STOPPED";
    case ECU_STATE_CRANKING:
        return "CRANKING";
    case ECU_STATE_RUNNING:
        return "RUNNING";
    default:
        return "?";
    }
}

static const OtkTraceColumn COLUMNS[] = {
    { "t_s", OTK_COL_REAL, 3 },
    { "key_on", OTK_COL_INT, 0 },
    { "start", OTK_COL_INT, 0 },
    { "hoist_demand_pct", OTK_COL_REAL, 1 },
    { "hoist_load_bar", OTK_COL_REAL, 1 },
    { "rpm", OTK_COL_REAL, 2 },
    { "fuel_pct", OTK_COL_REAL, 2 },
    { "boost_frac", OTK_COL_REAL, 4 },
    { "starter", OTK_COL_INT, 0 },
    { "indicated_nm", OTK_COL_REAL, 1 },
    { "brake_nm", OTK_COL_REAL, 1 },
    { "load_nm", OTK_COL_REAL, 1 },
    { "ecu_state", OTK_COL_TEXT, 0 },
    { "ecu_speed_source", OTK_COL_TEXT, 0 },
    { "ecu_target_rpm", OTK_COL_REAL, 1 },
    { "ecu_tripped", OTK_COL_INT, 0 },
    { "controlling_sa", OTK_COL_UINT, 0 },
    { "pump_cmd_pct", OTK_COL_REAL, 1 },
    { "pump_disp_pct", OTK_COL_REAL, 1 },
    { "pump_bar", OTK_COL_REAL, 1 },
    { "coolant_c", OTK_COL_REAL, 2 },
    { "oil_kpa", OTK_COL_REAL, 1 },
    { "mc_state", OTK_COL_TEXT, 0 },
    { "mc_fault", OTK_COL_TEXT, 0 },
    { "mc_target_rpm", OTK_COL_REAL, 1 },
    { "mc_request_rpm", OTK_COL_REAL, 1 },
};

#define N_COLUMNS (sizeof(COLUMNS) / sizeof(COLUMNS[0]))

/* Engine B's, and the controller's bound engine address, after every other
 * column (two-engine machines, v0.5). */
static const OtkTraceColumn ENGINE2_COLUMNS[] = {
    { "engine2.rpm", OTK_COL_REAL, 2 },
    { "engine2.fuel_pct", OTK_COL_REAL, 2 },
    { "engine2.ecu_state", OTK_COL_TEXT, 0 },
    { "engine2.sa", OTK_COL_UINT, 0 },
    { "engine2.coolant_c", OTK_COL_REAL, 2 },
    { "engine2.oil_kpa", OTK_COL_REAL, 1 },
    { "mc_engine_sa", OTK_COL_UINT, 0 },
};
#define N_ENGINE2 (sizeof(ENGINE2_COLUMNS) / sizeof(ENGINE2_COLUMNS[0]))

bool oc_trace_open(OtkTrace *t, FILE *fp) {
    return otk_trace_init(t, fp, COLUMNS, N_COLUMNS);
}

bool oc_trace_open_machine(OtkTrace *t, FILE *fp, const OcBenchConfig *cfg) {
    if (cfg->n_engines < 2U) {
        return oc_trace_open(t, fp);
    }
    static OtkTraceColumn all[N_COLUMNS + N_ENGINE2];
    for (size_t i = 0U; i < N_COLUMNS; i++) {
        all[i] = COLUMNS[i];
    }
    for (size_t i = 0U; i < N_ENGINE2; i++) {
        all[N_COLUMNS + i] = ENGINE2_COLUMNS[i];
    }
    return otk_trace_init(t, fp, all, N_COLUMNS + N_ENGINE2);
}

void oc_trace_row(OtkTrace *t, const OcBench *b, const McCtx *mc) {
    const PlantState *p = &b->engine[0].plant;
    const EngineEcu *e = &b->engine[0].ecu;
    otk_trace_real(t, oc_bench_time_s(b));
    otk_trace_int(t, (int)b->sig.key_on);
    otk_trace_int(t, (int)b->sig.start);
    otk_trace_real(t, b->sig.hoist_demand_pct);
    otk_trace_real(t, b->sig.hoist_load_bar);
    otk_trace_real(t, p->rpm);
    otk_trace_real(t, p->fuel_pct);
    otk_trace_real(t, p->boost_frac);
    otk_trace_int(t, (int)e->starter_engaged);
    otk_trace_real(t, p->indicated_torque_nm);
    otk_trace_real(t, p->brake_torque_nm);
    otk_trace_real(t, b->load_torque_nm);
    otk_trace_text(t, oc_ecu_state_name(e->state));
    otk_trace_text(t, (e->source == ECU_SPEED_SOURCE_REQUEST) ? "REQUEST" : "LOW_IDLE");
    otk_trace_real(t, e->target_rpm);
    otk_trace_int(t, (int)e->overspeed_tripped);
    otk_trace_uint(t, e->controlling_address);
    otk_trace_real(t, b->pump_cmd_applied_pct);
    otk_trace_real(t, 100.0 * b->pump.displacement_frac);
    otk_trace_real(t, b->pump.pressure_bar);
    otk_trace_real(t, p->coolant_temp_c);
    otk_trace_real(t, p->oil_pressure_kpa);
    if (mc != NULL) {
        otk_trace_text(t, mc_state_name(mc->state));
        otk_trace_text(t, mc_fault_name(mc->fault));
        otk_trace_real(t, (double)mc->target_rpm);
        otk_trace_real(t, (double)mc->requested_rpm);
    } else {
        otk_trace_empty(t);
        otk_trace_empty(t);
        otk_trace_empty(t);
        otk_trace_empty(t);
    }
    if (b->n_engines >= 2U) {
        const OcBenchEngineSim *e2 = &b->engine[1];
        otk_trace_real(t, e2->plant.rpm);
        otk_trace_real(t, e2->plant.fuel_pct);
        otk_trace_text(t, oc_ecu_state_name(e2->ecu.state));
        const uint8_t sa = oc_bench_engine_address(b, 1U);
        if (sa == J1939_ADDR_NULL) {
            otk_trace_empty(t); /* holds no address: key off, or lost its claim */
        } else {
            otk_trace_uint(t, sa);
        }
        otk_trace_real(t, e2->plant.coolant_temp_c);
        otk_trace_real(t, e2->plant.oil_pressure_kpa);
        if (mc != NULL && mc->engine_sa != J1939_ADDR_NULL) {
            otk_trace_uint(t, mc->engine_sa);
        } else {
            otk_trace_empty(t); /* the controller has no engine: unbound, or in another process */
        }
    }
    (void)otk_trace_end_row(t);
}
