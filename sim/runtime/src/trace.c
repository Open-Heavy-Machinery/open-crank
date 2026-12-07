/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file trace.c
 * @brief CSV trace of a run. See trace.h.
 */

#include <opencrank/runtime/trace.h>

#include <math.h>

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

/* Engines C and D's (v0.7), after engine B's and mc_engine_sa, so that a
 * two-engine trace keeps its columns. The same six as engine B's. */
#define N_ENGINE_N 6U
static const OtkTraceColumn ENGINE_N_COLUMNS[OC_BENCH_MAX_ENGINES - 2U][N_ENGINE_N] = {
    {
        { "engine3.rpm", OTK_COL_REAL, 2 },
        { "engine3.fuel_pct", OTK_COL_REAL, 2 },
        { "engine3.ecu_state", OTK_COL_TEXT, 0 },
        { "engine3.sa", OTK_COL_UINT, 0 },
        { "engine3.coolant_c", OTK_COL_REAL, 2 },
        { "engine3.oil_kpa", OTK_COL_REAL, 1 },
    },
    {
        { "engine4.rpm", OTK_COL_REAL, 2 },
        { "engine4.fuel_pct", OTK_COL_REAL, 2 },
        { "engine4.ecu_state", OTK_COL_TEXT, 0 },
        { "engine4.sa", OTK_COL_UINT, 0 },
        { "engine4.coolant_c", OTK_COL_REAL, 2 },
        { "engine4.oil_kpa", OTK_COL_REAL, 1 },
    },
};

/* The electrical plant's (v0.7, the machine power), after every engine's: the
 * bus, then three columns per generator. */
static const OtkTraceColumn ELEC_COLUMNS[] = {
    { "bus_hz", OTK_COL_REAL, 3 },
    { "load_kw", OTK_COL_REAL, 1 },
    { "blackout", OTK_COL_INT, 0 },
    { "overload", OTK_COL_INT, 0 },
    { "shed", OTK_COL_INT, 0 },
};
#define N_ELEC (sizeof(ELEC_COLUMNS) / sizeof(ELEC_COLUMNS[0]))

/* The crane's (v0.9, the machine crane), after every engine's: its pose, the
 * hook, the pump and the load moment's utilisation (opencrank/crane.h). */
static const OtkTraceColumn CRANE_COLUMNS[] = {
    { "crane.slew_deg", OTK_COL_REAL, 3 },
    { "crane.luff_deg", OTK_COL_REAL, 3 },
    { "crane.boom_m", OTK_COL_REAL, 3 },
    { "crane.rope_m", OTK_COL_REAL, 3 },
    { "crane.reeving", OTK_COL_REAL, 0 },
    { "crane.radius_m", OTK_COL_REAL, 3 },
    { "crane.hook_m", OTK_COL_REAL, 3 },
    { "crane.pump_bar", OTK_COL_REAL, 1 },
    { "crane.flow_lpm", OTK_COL_REAL, 1 },
    { "crane.lmb_pct", OTK_COL_REAL, 1 },
};
#define N_CRANE (sizeof(CRANE_COLUMNS) / sizeof(CRANE_COLUMNS[0]))

/* The external crane's (v1.1, crane_mj), after the crane's: the sway (the hook's offset from the boom's head)
 * and each actuator's force, as the peer gave them (OC_LOAD_EXTERNAL). crane.hook_m is the peer's hook. */
static const OtkTraceColumn EXTERNAL_COLUMNS[] = {
    { "crane.hook_dx_m", OTK_COL_REAL, 3 },
    { "crane.hook_dy_m", OTK_COL_REAL, 3 },
    { "crane.f_hoist_kn", OTK_COL_REAL, 2 },
    { "crane.m_luff_knm", OTK_COL_REAL, 1 },
    { "crane.f_tele_kn", OTK_COL_REAL, 2 },
    { "crane.m_slew_knm", OTK_COL_REAL, 2 },
};
#define N_EXTERNAL (sizeof(EXTERNAL_COLUMNS) / sizeof(EXTERNAL_COLUMNS[0]))
#define N_GEN 3U
static const OtkTraceColumn GEN_COLUMNS[ELEC_MAX_GENERATORS][N_GEN] = {
    { { "gen1.kw", OTK_COL_REAL, 1 }, { "gen1.breaker", OTK_COL_TEXT, 0 }, { "gen1.event", OTK_COL_TEXT, 0 } },
    { { "gen2.kw", OTK_COL_REAL, 1 }, { "gen2.breaker", OTK_COL_TEXT, 0 }, { "gen2.event", OTK_COL_TEXT, 0 } },
    { { "gen3.kw", OTK_COL_REAL, 1 }, { "gen3.breaker", OTK_COL_TEXT, 0 }, { "gen3.event", OTK_COL_TEXT, 0 } },
    { { "gen4.kw", OTK_COL_REAL, 1 }, { "gen4.breaker", OTK_COL_TEXT, 0 }, { "gen4.event", OTK_COL_TEXT, 0 } },
};

/* The PMS's (v0.7 step 4, a machine with a switchboard on the bus), last:
 * its alarm, the online sets' trim and its shed, then two columns per set. */
static const OtkTraceColumn PMS_COLUMNS[] = {
    { "pms_alarm", OTK_COL_TEXT, 0 },
    { "pms_trim_rpm", OTK_COL_REAL, 2 },
    { "pms_shed", OTK_COL_INT, 0 },
};
#define N_PMS (sizeof(PMS_COLUMNS) / sizeof(PMS_COLUMNS[0]))
#define N_PMS_SET 2U
static const OtkTraceColumn PMS_SET_COLUMNS[PMS_MAX_SETS][N_PMS_SET] = {
    { { "set1.state", OTK_COL_TEXT, 0 }, { "set1.request_rpm", OTK_COL_REAL, 2 } },
    { { "set2.state", OTK_COL_TEXT, 0 }, { "set2.request_rpm", OTK_COL_REAL, 2 } },
    { { "set3.state", OTK_COL_TEXT, 0 }, { "set3.request_rpm", OTK_COL_REAL, 2 } },
    { { "set4.state", OTK_COL_TEXT, 0 }, { "set4.request_rpm", OTK_COL_REAL, 2 } },
};

const char *oc_pms_set_state_name(PmsSetState s) {
    switch (s) {
    case PMS_SET_OFF:
        return "OFF";
    case PMS_SET_STARTING:
        return "STARTING";
    case PMS_SET_READY:
        return "READY";
    case PMS_SET_CLOSING:
        return "CLOSING";
    case PMS_SET_ONLINE:
        return "ONLINE";
    case PMS_SET_UNLOADING:
        return "UNLOADING";
    case PMS_SET_FAILED:
        return "FAILED";
    default:
        return "?";
    }
}

const char *oc_pms_alarm_name(PmsAlarm a) {
    switch (a) {
    case PMS_ALARM_NONE:
        return "NONE";
    case PMS_ALARM_SWITCHBOARD_LOST:
        return "SWITCHBOARD_LOST";
    case PMS_ALARM_SET_NOT_CONTROLLED:
        return "SET_NOT_CONTROLLED";
    case PMS_ALARM_SET_STATUS_LOST:
        return "SET_STATUS_LOST";
    case PMS_ALARM_SET_FAILED:
        return "SET_FAILED";
    default:
        return "?";
    }
}

const char *oc_elec_breaker_name(ElecBreaker s) {
    switch (s) {
    case ELEC_BREAKER_OPEN:
        return "OPEN";
    case ELEC_BREAKER_CLOSING:
        return "CLOSING";
    case ELEC_BREAKER_CLOSED:
        return "CLOSED";
    default:
        return "?";
    }
}

const char *oc_elec_event_name(ElecEvent e) {
    switch (e) {
    case ELEC_EVENT_NONE:
        return "NONE";
    case ELEC_EVENT_REFUSED:
        return "REFUSED";
    case ELEC_EVENT_REVERSE_POWER:
        return "REVERSE_POWER";
    case ELEC_EVENT_POLE_SLIP:
        return "POLE_SLIP";
    case ELEC_EVENT_OVERLOAD:
        return "OVERLOAD";
    default:
        return "?";
    }
}

const char *oc_me_state_name(OcMeState s) {
    switch (s) {
    case OC_ME_STATE_OFF:
        return "OFF";
    case OC_ME_STATE_READY:
        return "READY";
    case OC_ME_STATE_STARTING:
        return "STARTING";
    case OC_ME_STATE_RUNNING:
        return "RUNNING";
    case OC_ME_STATE_STOPPING:
        return "STOPPING";
    case OC_ME_STATE_SHUTDOWN:
        return "SHUTDOWN";
    default:
        return "?";
    }
}

const char *oc_pc_state_name(PcState s) {
    switch (s) {
    case PC_STATE_STANDBY:
        return "STANDBY";
    case PC_STATE_CONTROL:
        return "CONTROL";
    case PC_STATE_FAULT:
        return "FAULT";
    default:
        return "?";
    }
}

const char *oc_pc_fault_name(PcFault f) {
    switch (f) {
    case PC_FAULT_NONE:
        return "NONE";
    case PC_FAULT_ENGINE_STATUS_LOST:
        return "ENGINE_STATUS_LOST";
    case PC_FAULT_ENGINE_SHUTDOWN:
        return "ENGINE_SHUTDOWN";
    case PC_FAULT_LEVER_LOST:
        return "LEVER_LOST";
    default:
        return "?";
    }
}

static const OtkTraceColumn VESSEL_COLUMNS[] = {
    { "t_s", OTK_COL_REAL, 3 },
    { "key_on", OTK_COL_INT, 0 },
    { "lever_rpm", OTK_COL_REAL, 2 },
    { "rpm", OTK_COL_REAL, 3 },
    { "fuel_index_pct", OTK_COL_REAL, 2 },
    { "air_frac", OTK_COL_REAL, 4 },
    { "boost_frac", OTK_COL_REAL, 4 },
    { "receiver_bar", OTK_COL_REAL, 3 },
    { "start_air", OTK_COL_INT, 0 },
    { "blowers", OTK_COL_INT, 0 },
    { "indicated_nm", OTK_COL_REAL, 0 },
    { "brake_nm", OTK_COL_REAL, 0 },
    { "load_nm", OTK_COL_REAL, 0 },
    { "ecs_state", OTK_COL_TEXT, 0 },
    { "ecs_direction", OTK_COL_INT, 0 },
    { "ecs_order_rpm", OTK_COL_REAL, 2 },
    { "ecs_setpoint_rpm", OTK_COL_REAL, 2 },
    { "shutdown_cause", OTK_COL_INT, 0 },
    { "slowdown", OTK_COL_INT, 0 },
    { "remote_lost", OTK_COL_INT, 0 },
    { "local_control", OTK_COL_INT, 0 },
    { "start_blocked", OTK_COL_INT, 0 },
    { "coolant_c", OTK_COL_REAL, 2 },
    { "oil_kpa", OTK_COL_REAL, 1 },
    { "pc_state", OTK_COL_TEXT, 0 },
    { "pc_fault", OTK_COL_TEXT, 0 },
    { "pc_order_rpm", OTK_COL_REAL, 2 },
};
#define N_VESSEL (sizeof(VESSEL_COLUMNS) / sizeof(VESSEL_COLUMNS[0]))

void oc_trace_row_vessel(OtkTrace *t, const OcBench *b, const PcCtx *pc) {
    const TwoStrokeState *p = &b->engine[0].two.plant;
    const EngineEcs *e = &b->engine[0].two.ecs;
    otk_trace_real(t, oc_bench_time_s(b));
    otk_trace_int(t, (int)b->sig.key_on);
    otk_trace_real(t, b->sig.lever_rpm);
    otk_trace_real(t, p->rpm);
    otk_trace_real(t, p->fuel_index_pct);
    otk_trace_real(t, p->air_frac);
    otk_trace_real(t, p->boost_frac);
    otk_trace_real(t, p->receiver_bar);
    otk_trace_int(t, (int)b->engine[0].two.cmd.start_air);
    otk_trace_int(t, (int)b->engine[0].two.cmd.blowers);
    otk_trace_real(t, p->indicated_torque_nm);
    otk_trace_real(t, p->brake_torque_nm);
    otk_trace_real(t, b->engine[0].two.load_torque_nm);
    otk_trace_text(t, oc_me_state_name(e->state));
    otk_trace_int(t, e->direction);
    otk_trace_real(t, e->order_rpm);
    otk_trace_real(t, e->setpoint_rpm);
    otk_trace_int(t, (int)e->shutdown_cause);
    otk_trace_int(t, (int)e->slowdown);
    otk_trace_int(t, (int)e->remote_lost);
    otk_trace_int(t, (int)e->local_control);
    otk_trace_int(t, (int)e->start_blocked);
    otk_trace_real(t, p->coolant_temp_c);
    otk_trace_real(t, p->oil_pressure_kpa);
    if (pc != NULL) {
        otk_trace_text(t, oc_pc_state_name(pc->state));
        otk_trace_text(t, oc_pc_fault_name(pc->fault));
        otk_trace_real(t, (double)pc->order_rpm);
    } else {
        otk_trace_empty(t);
        otk_trace_empty(t);
        otk_trace_empty(t);
    }
    (void)otk_trace_end_row(t);
}

bool oc_trace_open(OtkTrace *t, FILE *fp) {
    return otk_trace_init(t, fp, COLUMNS, N_COLUMNS);
}

bool oc_trace_open_machine(OtkTrace *t, FILE *fp, const OcBenchConfig *cfg) {
    if (oc_bench_machine_kind(cfg) == OC_ENGINE_TWO_STROKE) {
        return otk_trace_init(t, fp, VESSEL_COLUMNS, N_VESSEL);
    }
    if (cfg->n_engines < 2U) {
        return oc_trace_open(t, fp);
    }
    static OtkTraceColumn all[N_COLUMNS + N_ENGINE2 + ((OC_BENCH_MAX_ENGINES - 2U) * N_ENGINE_N) + N_ELEC +
                              (ELEC_MAX_GENERATORS * N_GEN) + N_PMS + (PMS_MAX_SETS * N_PMS_SET) + N_CRANE +
                              N_EXTERNAL];
    size_t n = 0U;
    for (size_t i = 0U; i < N_COLUMNS; i++) {
        all[n++] = COLUMNS[i];
    }
    for (size_t i = 0U; i < N_ENGINE2; i++) {
        all[n++] = ENGINE2_COLUMNS[i];
    }
    const size_t engines = (cfg->n_engines > OC_BENCH_MAX_ENGINES) ? OC_BENCH_MAX_ENGINES : cfg->n_engines;
    for (size_t k = 2U; k < engines; k++) {
        for (size_t i = 0U; i < N_ENGINE_N; i++) {
            all[n++] = ENGINE_N_COLUMNS[k - 2U][i];
        }
    }
    if (cfg->elec != NULL) {
        for (size_t i = 0U; i < N_ELEC; i++) {
            all[n++] = ELEC_COLUMNS[i];
        }
        for (size_t k = 0U; k < engines; k++) {
            for (size_t i = 0U; i < N_GEN; i++) {
                all[n++] = GEN_COLUMNS[k][i];
            }
        }
    }
    if (cfg->crane != NULL) {
        for (size_t i = 0U; i < N_CRANE; i++) {
            all[n++] = CRANE_COLUMNS[i];
        }
    }
    if (cfg->crane != NULL && cfg->crane_external) {
        for (size_t i = 0U; i < N_EXTERNAL; i++) {
            all[n++] = EXTERNAL_COLUMNS[i];
        }
    }
    if (cfg->switchboard != NULL) {
        for (size_t i = 0U; i < N_PMS; i++) {
            all[n++] = PMS_COLUMNS[i];
        }
        for (size_t k = 0U; k < engines && k < PMS_MAX_SETS; k++) {
            for (size_t i = 0U; i < N_PMS_SET; i++) {
                all[n++] = PMS_SET_COLUMNS[k][i];
            }
        }
    }
    return otk_trace_init(t, fp, all, n);
}

/* The six columns of engine i after engine A (engineN.rpm … engineN.oil_kpa). */
static void engine_columns(OtkTrace *t, const OcBench *b, size_t i) {
    const OcFourStrokeSim *e = &b->engine[i].four;
    otk_trace_real(t, e->plant.rpm);
    otk_trace_real(t, e->plant.fuel_pct);
    otk_trace_text(t, oc_ecu_state_name(e->ecu.state));
    const uint8_t sa = oc_bench_engine_address(b, i);
    if (sa == J1939_ADDR_NULL) {
        otk_trace_empty(t); /* holds no address: key off, or lost its claim */
    } else {
        otk_trace_uint(t, sa);
    }
    otk_trace_real(t, e->plant.coolant_temp_c);
    otk_trace_real(t, e->plant.oil_pressure_kpa);
}

static void four_stroke_row(OtkTrace *t, const OcBench *b, const McCtx *mc, const PmsCtx *pms);

void oc_trace_row(OtkTrace *t, const OcBench *b, const McCtx *mc) {
    if (oc_bench_machine_kind(b->cfg) == OC_ENGINE_TWO_STROKE) {
        oc_trace_row_vessel(t, b, NULL);
        return;
    }
    four_stroke_row(t, b, (b->cfg->switchboard != NULL) ? NULL : mc, NULL); /* power: its controller is the PMS */
}

void oc_trace_row_power(OtkTrace *t, const OcBench *b, const PmsCtx *pms) {
    four_stroke_row(t, b, NULL, pms);
}

static void four_stroke_row(OtkTrace *t, const OcBench *b, const McCtx *mc, const PmsCtx *pms) {
    const PlantState *p = &b->engine[0].four.plant;
    const EngineEcu *e = &b->engine[0].four.ecu;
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
    const HydraulicPumpState *pump = oc_bench_pump(b);
    otk_trace_real(t, (pump != NULL) ? 100.0 * pump->displacement_frac : 0.0);
    otk_trace_real(t, (pump != NULL) ? pump->pressure_bar : 0.0);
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
        engine_columns(t, b, 1U);
        if (mc != NULL && mc->engine_sa != J1939_ADDR_NULL) {
            otk_trace_uint(t, mc->engine_sa);
        } else {
            otk_trace_empty(t); /* the controller has no engine: unbound, or in another process */
        }
    }
    for (size_t i = 2U; i < b->n_engines; i++) {
        engine_columns(t, b, i);
    }
    const ElecState *el = oc_bench_elec(b);
    if (el != NULL) {
        otk_trace_real(t, el->bus_hz);
        otk_trace_real(t, el->load_kw);
        otk_trace_int(t, (int)el->blackout);
        otk_trace_int(t, (int)el->overload);
        otk_trace_int(t, (int)el->shed);
        for (size_t i = 0U; i < b->n_engines; i++) {
            otk_trace_real(t, el->gen_kw[i]);
            otk_trace_text(t, oc_elec_breaker_name(el->breaker[i]));
            otk_trace_text(t, oc_elec_event_name(el->event[i]));
        }
    }
    const OcLoadCrane *crane = oc_bench_crane(b);
    if (crane != NULL) {
        const CraneParams *cp = crane->params;
        const CraneState *cs = &crane->state;
        double slew = fmod(cs->slew_rad * 180.0 / 3.14159265358979323846, 360.0);
        if (slew < 0.0) {
            slew += 360.0;
        }
        otk_trace_real(t, slew);
        otk_trace_real(t, cs->luff_rad * 180.0 / 3.14159265358979323846);
        otk_trace_real(t, cs->boom_m);
        otk_trace_real(t, cs->rope_m);
        otk_trace_real(t, cs->reeving);
        otk_trace_real(t, crane_radius_m(cp, cs->luff_rad, cs->boom_m));
        const OcLoadExternal *ext = oc_bench_external(b);
        otk_trace_real(t, (ext != NULL) ? ext->hook_z_m : crane_hook_height_m(cp, cs));
        otk_trace_real(t, cs->pump.pressure_bar);
        otk_trace_real(t, cs->pump.flow_lpm);
        otk_trace_real(t, crane_utilisation_pct(cp, cs));
        if (ext != NULL) {
            otk_trace_real(t, ext->hook_dx_m);
            otk_trace_real(t, ext->hook_dy_m);
            otk_trace_real(t, ext->force[CRANE_HOIST] / 1000.0);
            otk_trace_real(t, ext->force[CRANE_LUFF] / 1000.0);
            otk_trace_real(t, ext->force[CRANE_TELE] / 1000.0);
            otk_trace_real(t, ext->force[CRANE_SLEW] / 1000.0);
        }
    }
    if (b->cfg->switchboard != NULL) {
        if (pms != NULL) {
            otk_trace_text(t, oc_pms_alarm_name(pms->alarm));
            otk_trace_real(t, (double)pms->trim_rpm);
            otk_trace_int(t, (int)pms->shed_by_pms);
        } else {
            otk_trace_empty(t);
            otk_trace_empty(t);
            otk_trace_empty(t);
        }
        for (size_t i = 0U; i < b->n_engines && i < PMS_MAX_SETS; i++) {
            if (pms != NULL) {
                otk_trace_text(t, oc_pms_set_state_name(pms->set[i].state));
                otk_trace_real(t, (double)pms->set[i].request_rpm);
            } else {
                otk_trace_empty(t);
                otk_trace_empty(t);
            }
        }
    }
    (void)otk_trace_end_row(t);
}
