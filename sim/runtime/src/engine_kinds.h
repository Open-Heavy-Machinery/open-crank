/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine_kinds.h
 * @brief Private to sim/runtime: each kind of engine's half of the plant
 *        interface (engine.h), which engine.c dispatches to.
 */

#ifndef OPEN_CRANK_RUNTIME_ENGINE_KINDS_H
#define OPEN_CRANK_RUNTIME_ENGINE_KINDS_H

#include <opencrank/runtime/engine.h>

/** @brief An engine's frame enters its link at @p t_ms; one the link loses at once goes to @p log. */
void oc_engine_send(OtkLink *link, const char *link_name, const J1939Frame *f, uint32_t t_ms, OtkFrameLog *log);

/* The four-stroke engine with its J1939 ECU (engine_four_stroke.c). */
void oc_four_stroke_init(OcFourStrokeSim *e, const OcBenchEngine *cfg, size_t index, const struct OcBenchConfig *machine);
bool oc_four_stroke_rx(OcFourStrokeSim *e, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted);
void oc_four_stroke_hear(OcFourStrokeSim *e, const J1939Frame *f);
void oc_four_stroke_control(OcFourStrokeSim *e, const OcSignals *sig, uint32_t step_ms);
void oc_four_stroke_physics(OcFourStrokeSim *e, double load_nm, double dt);
void oc_four_stroke_transmit(OcFourStrokeSim *e, OtkLink *link, const char *link_name, const OcSignals *sig,
                             uint32_t t_ms, OtkFrameLog *log);
bool oc_four_stroke_holds_address(const OcFourStrokeSim *e);

/* The two-stroke engine with its control system (engine_two_stroke.c). */
void oc_two_stroke_init(OcTwoStrokeSim *v, const OcVesselConfig *cfg);
bool oc_two_stroke_rx(OcTwoStrokeSim *v, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted);
void oc_two_stroke_control(OcTwoStrokeSim *v, const OcSignals *sig, uint32_t step_ms);
void oc_two_stroke_physics(OcTwoStrokeSim *v, double load_nm, double dt);
/** @brief Its OC_ME_STATUS in @p f if one is due at @p t_ms (powered, transmitting, on its period). */
bool oc_two_stroke_status_due(const OcTwoStrokeSim *v, const OcSignals *sig, uint32_t t_ms, J1939Frame *f);

#endif /* OPEN_CRANK_RUNTIME_ENGINE_KINDS_H */
