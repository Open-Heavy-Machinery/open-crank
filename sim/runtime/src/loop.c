/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file loop.c
 * @brief Closed loop in one process. See loop.h.
 */

#include <opencrank/runtime/loop.h>

#include <string.h>

#include <opencrank/can_otk.h>

void oc_loop_init(OcLoop *l, const OcBenchConfig *cfg, const McParams *mc, const OcScenario *scenario) {
    memset(l, 0, sizeof(*l));
    oc_bench_init(&l->bench, cfg);
    oc_bench_set_scenario(&l->bench, scenario);
    mc_init(&l->mc, mc);
    if (oc_bench_machine_kind(cfg) == OC_ENGINE_TWO_STROKE) {
        pc_init(&l->pc, &PC_DEFAULT_PARAMS);
    }
    otk_can_queue_init(&l->to_mc, OC_LOOP_QUEUE);
    otk_can_queue_init(&l->to_bench, OC_LOOP_QUEUE);
    /* The machine power (v0.7) has no device under test in memory yet: its PMS
     * comes with step 4 (portable/pms_ctrl). Until then the scenario drives the
     * breakers (elec.genN.close) and the engines hold their fallback speed. */
    l->mc_period_ms = (cfg->elec != NULL) ? 0U : 10U;
}

void oc_loop_set_frame_log(OcLoop *l, OtkFrameLog *log) {
    l->frames = log;
    oc_bench_set_frame_log(&l->bench, log);
}

static void log_row(const OcLoop *l, OtkNs t, OtkNs t_bus, OtkFrameDir dir, const char *link,
                    const OtkCanFrame *f, OtkFrameFault fault) {
    if (l->frames != NULL) {
        const OtkFrameRow row = { t, t_bus, dir, link, f, fault };
        (void)otk_framelog_frame(l->frames, &row); /* an error is sticky: the runner reports it */
    }
}

void oc_loop_step(OcLoop *l) {
    /* Controller -> bench: frames sent during the previous step. */
    J1939Frame f;
    const OtkNs sent = (l->frames != NULL) ? otk_ns_from_ms(l->mc_sent_ms) : OTK_FRAMELOG_NO_TIME;
    for (size_t i = 0; i < otk_can_queue_count(&l->to_bench); i++) {
        if (oc_frame_from_otk(otk_can_queue_at(&l->to_bench, i), &f)) {
            oc_bench_rx_at(&l->bench, &f, sent);
        }
    }
    otk_can_queue_clear(&l->to_bench);

    /* The machine moves on and reports. */
    J1939Frame tx[OC_LOOP_QUEUE];
    OcBenchTxInfo txi[OC_LOOP_QUEUE];
    const size_t n = oc_bench_step_ex(&l->bench, tx, txi, OC_LOOP_QUEUE);
    for (size_t i = 0; i < n; i++) {
        OtkCanFrame o;
        oc_frame_to_otk(&tx[i], &o);
        const size_t at = otk_can_queue_count(&l->to_mc);
        if (otk_can_queue_push(&l->to_mc, &o)) {
            l->to_mc_info[at] = txi[i];
        } else {
            l->queue_overflows++;
            log_row(l, txi[i].t, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, NULL, &o, OTK_FRAME_OVERFLOW);
        }
    }

    /* The controller runs on its own period: the propulsion controller for a
     * two-stroke engine, the machine controller for the four-strokes. */
    const uint32_t now = l->bench.t_ms;
    const bool propulsion = oc_bench_machine_kind(l->bench.cfg) == OC_ENGINE_TWO_STROKE;
    if (l->mc_period_ms != 0U && (now % l->mc_period_ms) == 0U) {
        for (size_t i = 0; i < otk_can_queue_count(&l->to_mc); i++) {
            const OcBenchTxInfo *in = &l->to_mc_info[i];
            log_row(l, in->t, otk_ns_from_ms(now), OTK_FRAME_TO_DUT, in->link, otk_can_queue_at(&l->to_mc, i),
                    in->fault);
            if (oc_frame_from_otk(otk_can_queue_at(&l->to_mc, i), &f)) {
                if (propulsion) {
                    pc_handle_frame(&l->pc, &f, now);
                } else {
                    mc_handle_frame(&l->mc, &f, now);
                }
            }
        }
        otk_can_queue_clear(&l->to_mc);
        J1939Frame out[OC_LOOP_QUEUE];
        const size_t n_out = propulsion ? pc_step(&l->pc, now, out, OC_LOOP_QUEUE) : mc_step(&l->mc, now, out, OC_LOOP_QUEUE);
        for (size_t i = 0; i < n_out; i++) {
            OtkCanFrame o;
            oc_frame_to_otk(&out[i], &o);
            if (!otk_can_queue_push(&l->to_bench, &o)) {
                l->queue_overflows++;
                log_row(l, otk_ns_from_ms(now), otk_ns_from_ms(now), OTK_FRAME_FROM_DUT, NULL, &o, OTK_FRAME_OVERFLOW);
            }
        }
        l->mc_sent_ms = now;
    } else if (l->mc_period_ms == 0U) {
        /* No controller: the frames reach the bus and nobody reads them. */
        for (size_t i = 0; i < otk_can_queue_count(&l->to_mc); i++) {
            const OcBenchTxInfo *in = &l->to_mc_info[i];
            log_row(l, in->t, otk_ns_from_ms(now), OTK_FRAME_TO_DUT, in->link, otk_can_queue_at(&l->to_mc, i),
                    in->fault);
        }
        otk_can_queue_clear(&l->to_mc);
    }
}
