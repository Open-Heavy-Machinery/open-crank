/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine.c
 * @brief The plant interface: one switch per call over the kinds of engine.
 *        See engine.h.
 */

#include "engine_kinds.h"

#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/runtime/bench.h>

/* Each engine's link, as the frame log names it: the signal prefix of fault.link.<name>.*. */
static const char *const LINK_NAMES[OC_BENCH_MAX_ENGINES] = { "engine", "engine2", "engine3", "engine4" };

void oc_engine_init_four_stroke(OcEngine *e, const OcBenchEngine *cfg, size_t index, const OcBenchConfig *machine) {
    memset(e, 0, sizeof(*e));
    e->kind = OC_ENGINE_FOUR_STROKE;
    e->link_name = LINK_NAMES[(index < OC_BENCH_MAX_ENGINES) ? index : (OC_BENCH_MAX_ENGINES - 1U)];
    e->drives_pump = cfg->drives_pump;
    e->propeller = NULL;
    oc_four_stroke_init(&e->four, cfg, index, machine);
}

void oc_engine_init_two_stroke(OcEngine *e, const OcVesselConfig *cfg) {
    memset(e, 0, sizeof(*e));
    e->kind = OC_ENGINE_TWO_STROKE;
    e->link_name = "engine";
    e->drives_pump = false;
    e->propeller = cfg->propeller;
    oc_two_stroke_init(&e->two, cfg);
}

void oc_engine_send(OtkLink *link, const char *link_name, const J1939Frame *f, uint32_t t_ms, OtkFrameLog *log) {
    OtkCanFrame o;
    oc_frame_to_otk(f, &o);
    OtkLinkInfo info;
    const OtkNs now = otk_ns_from_ms(t_ms);
    if (!otk_link_push_ex(link, &o, now, &info) && log != NULL) {
        /* lost, counted by the link: it never reaches the bus */
        const OtkFrameRow row = { now, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, link_name, &o,
                                  otk_frame_fault_from_link(&info) };
        (void)otk_framelog_frame(log, &row); /* an error is sticky: the runner reports it */
    }
}

bool oc_engine_rx(OcEngine *e, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        return oc_four_stroke_rx(&e->four, sig, f, accepted);
    case OC_ENGINE_TWO_STROKE:
        return oc_two_stroke_rx(&e->two, sig, f, accepted);
    }
    return false;
}

void oc_engine_hear(OcEngine *e, const J1939Frame *f) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        oc_four_stroke_hear(&e->four, f);
        break;
    case OC_ENGINE_TWO_STROKE:
        break; /* no J1939-81 on the vessel: one engine, nothing to claim */
    }
}

void oc_engine_control(OcEngine *e, const OcSignals *sig, uint32_t step_ms) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        oc_four_stroke_control(&e->four, sig, step_ms);
        break;
    case OC_ENGINE_TWO_STROKE:
        oc_two_stroke_control(&e->two, sig, step_ms);
        break;
    }
}

double oc_engine_rpm(const OcEngine *e) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        return e->four.plant.rpm;
    case OC_ENGINE_TWO_STROKE:
        return e->two.plant.rpm;
    }
    return 0.0;
}

void oc_engine_physics(OcEngine *e, double load_nm, double dt) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        oc_four_stroke_physics(&e->four, load_nm, dt);
        break;
    case OC_ENGINE_TWO_STROKE:
        oc_two_stroke_physics(&e->two, load_nm, dt);
        break;
    }
}

void oc_engine_transmit(OcEngine *e, const OcSignals *sig, uint32_t t_ms, OtkFrameLog *log) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        oc_four_stroke_transmit(&e->four, &e->link, e->link_name, sig, t_ms, log);
        break;
    case OC_ENGINE_TWO_STROKE: {
        J1939Frame f;
        if (oc_two_stroke_status_due(&e->two, sig, t_ms, &f)) {
            oc_engine_send(&e->link, e->link_name, &f, t_ms, log);
        }
        break;
    }
    }
}

const char *oc_engine_name(const OcEngine *e) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        return e->four.cfg->plant->name;
    case OC_ENGINE_TWO_STROKE:
        return e->two.cfg->plant->name;
    }
    return "?";
}

uint8_t oc_engine_address(const OcEngine *e) {
    switch (e->kind) {
    case OC_ENGINE_FOUR_STROKE:
        return oc_four_stroke_holds_address(&e->four) ? e->four.ecu_params.source_address : J1939_ADDR_NULL;
    case OC_ENGINE_TWO_STROKE:
        return e->two.cfg->engine_address;
    }
    return J1939_ADDR_NULL;
}
