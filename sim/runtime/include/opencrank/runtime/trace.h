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
#include <opencrank/runtime/bench.h>
#include <opentick/trace.h>

/** @brief Registers open-crank's columns for a one-engine machine and writes the header. */
bool oc_trace_open(OtkTrace *t, FILE *fp);

/**
 * @brief oc_trace_open() for @p cfg: a machine with two engines adds engine
 *        B's columns (engine2.rpm, engine2.fuel_pct, engine2.ecu_state,
 *        engine2.sa, engine2.coolant_c, engine2.oil_kpa) and mc_engine_sa,
 *        the address of the controller's engine (empty while it has none),
 *        after the others.
 */
bool oc_trace_open_machine(OtkTrace *t, FILE *fp, const OcBenchConfig *cfg);

/** @param mc may be NULL. Writes engine B's columns when the bench has two engines. */
void oc_trace_row(OtkTrace *t, const OcBench *b, const McCtx *mc);

const char *oc_ecu_state_name(EngineEcuState s);

#endif /* OPEN_CRANK_RUNTIME_TRACE_H */
