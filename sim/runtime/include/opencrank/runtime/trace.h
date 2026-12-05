/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file trace.h
 * @brief CSV trace of a run: one row per bench step, written through
 *        open-tick's trace writer with open-crank's columns. Controller
 *        columns are empty when the controller runs in another process.
 */

#ifndef OPEN_CRANK_RUNTIME_TRACE_H
#define OPEN_CRANK_RUNTIME_TRACE_H

#include <stdbool.h>
#include <stdio.h>

#include <opencrank/machine_ctrl.h>
#include <opencrank/propulsion_ctrl.h>
#include <opencrank/pms_ctrl.h>
#include <opencrank/runtime/bench.h>
#include <opentick/trace.h>

/** @brief Registers open-crank's columns for a one-engine machine and writes the header. */
bool oc_trace_open(OtkTrace *t, FILE *fp);

/**
 * @brief oc_trace_open() for @p cfg: a machine with two engines adds engine
 *        B's columns (engine2.rpm, engine2.fuel_pct, engine2.ecu_state,
 *        engine2.sa, engine2.coolant_c, engine2.oil_kpa) and mc_engine_sa,
 *        the address of the controller's engine (empty while it has none),
 *        after the others. A third and a fourth engine (v0.7) add the same
 *        six columns each, prefixed engine3. and engine4., after those.
 *        A machine with an electrical plant (v0.7, the machine power) then
 *        adds bus_hz, load_kw, blackout, overload and shed, and for each
 *        generator genN.kw, genN.breaker and genN.event; with a switchboard
 *        on the bus, the PMS's columns last (v0.7 step 4): pms_alarm,
 *        pms_trim_rpm, pms_shed, and for each set setN.state and
 *        setN.request_rpm. Its machine controller columns (mc_*) are empty:
 *        its controller is the PMS.
 */
bool oc_trace_open_machine(OtkTrace *t, FILE *fp, const OcBenchConfig *cfg);

/*
 * The machine vessel (v0.6) has columns of its own (oc_trace_open_machine()
 * chooses them): t_s, key_on, lever_rpm, rpm, fuel_index_pct, air_frac,
 * boost_frac, receiver_bar, start_air, blowers, indicated_nm, brake_nm,
 * load_nm, ecs_state, ecs_direction, ecs_order_rpm, ecs_setpoint_rpm,
 * shutdown_cause, slowdown, remote_lost, local_control, start_blocked,
 * coolant_c, oil_kpa, then the propulsion controller's pc_state, pc_fault and
 * pc_order_rpm (empty when it runs in another process).
 */

/** @brief A vessel's row; @p pc may be NULL. */
void oc_trace_row_vessel(OtkTrace *t, const OcBench *b, const PcCtx *pc);

/** @brief A row of a machine with a switchboard on the bus; @p pms may be NULL (it runs in another process). */
void oc_trace_row_power(OtkTrace *t, const OcBench *b, const PmsCtx *pms);

/** @param mc may be NULL. Writes engine B's columns (and C's and D's) when the bench has them, and a vessel's row (with no controller) for the vessel. */
void oc_trace_row(OtkTrace *t, const OcBench *b, const McCtx *mc);

const char *oc_ecu_state_name(EngineEcuState s);

/** @brief OPEN, CLOSING or CLOSED. */
const char *oc_elec_breaker_name(ElecBreaker s);

/** @brief NONE, REFUSED, REVERSE_POWER or POLE_SLIP. */
const char *oc_elec_event_name(ElecEvent e);

/** @brief Names for the vessel's columns. */
const char *oc_me_state_name(OcMeState s);
const char *oc_pc_state_name(PcState s);
const char *oc_pc_fault_name(PcFault f);
const char *oc_pms_set_state_name(PmsSetState s);
const char *oc_pms_alarm_name(PmsAlarm a);

#endif /* OPEN_CRANK_RUNTIME_TRACE_H */
