/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file run_main.c
 * @brief open-crank-run: run a scenario closed loop, headless and free-running.
 *
 * Bench and reference machine controller in one process over an in-memory
 * bus: no CAN interface, no root, no wall clock. A 25 s scenario takes a few
 * milliseconds. Same code path as the closed-loop tests.
 *
 *     open-crank-run scenarios/hoist_step.csv --trace hoist.csv [--frames hoist.frames.csv]
 *
 * On the machine vessel (v0.6) the controller is the reference propulsion
 * controller, and the trace has the vessel's columns (trace.h).
 *
 * With --frames, every frame of the in-memory bus goes into an open-tick frame
 * log (open-tick docs/frame-log-format.md), written by the same run as the
 * trace. The frames are those of open-crank-accept-loop for the same scenario:
 * only the header's source differs.
 *
 * On crane_mj (v1.1) the crane's mechanics are a peer's: --peer "<command>"
 * starts it on open-tick's co-simulation link (peer.h). A peer that fails ends
 * the run with the error named and exit status 6.
 */

#include <stdio.h>
#include <string.h>

#include <opencrank/runtime/loop.h>
#include <opencrank/runtime/trace.h>
#include <opentick/framelog.h>

#ifdef OC_HAVE_COSIM
#include "peer.h"
static OcPeer g_peer; /* holds the link's buffers: keep it off the stack */
#endif

/* The co-simulation failed (peer.h's OC_EXIT_COSIM, also where the link is not built). */
#define OC_EXIT_COSIM_RUN 6

static OcScenario g_scenario;
static OcLoop g_loop;

static void usage(void) {
    fprintf(stderr,
            "usage: open-crank-run <scenario.csv> [--machine <name>] [--peer <command>] [--trace <out.csv>] [--frames <out.csv>] [--quiet]\n"
            "  --machine the machine to simulate (default single): %s\n"
            "  --peer    crane_mj only (v1.1): the command that starts the crane's mechanics (sh -c)\n"
            "  --trace   writes one row per bench step\n"
            "  --frames  writes every frame of the in-memory bus (open-tick docs/frame-log-format.md)\n"
            "  Runs the scenario until its `end` event with the machine's reference controller: the machine\n"
            "  controller (0x27), the propulsion controller on vessel, the PMS on power.\n",
            oc_bench_machine_names());
}

static void print_status(const OcLoop *l) {
    const OcBench *b = &l->bench;
    if (oc_bench_machine_kind(b->cfg) == OC_ENGINE_TWO_STROKE) {
        const OcTwoStrokeSim *v = &b->engine[0].two;
        printf("[%6.2fs] rpm %7.2f | fuel index %5.1f %% | load %9.0f Nm | ECS %-8s | PC %-7s %s\n",
               oc_bench_time_s(b), v->plant.rpm, v->plant.fuel_index_pct, v->load_torque_nm,
               oc_me_state_name(v->ecs.state), oc_pc_state_name(l->pc.state),
               (l->pc.state == PC_STATE_FAULT) ? oc_pc_fault_name(l->pc.fault) : "");
        return;
    }
    const ElecState *e = oc_bench_elec(b);
    if (e != NULL) {
        /* The machine power (v0.7): the bus, the sets, and the PMS's view of them. */
        printf("[%6.2fs] bus %6.3f Hz | load %7.1f kW | sets", oc_bench_time_s(b), e->bus_hz, e->load_kw);
        for (size_t i = 0U; i < b->n_engines; i++) {
            printf(" %6.1f kW %-7s %-9s", e->gen_kw[i], oc_elec_breaker_name(e->breaker[i]),
                   oc_pms_set_state_name(l->pms.set[i].state));
        }
        printf("%s%s%s\n", e->blackout ? " | BLACKOUT" : "", e->shed ? " | SHED" : "",
               (l->pms.alarm != PMS_ALARM_NONE) ? oc_pms_alarm_name(l->pms.alarm) : "");
        return;
    }
    printf("[%6.2fs] rpm %7.1f | fuel %5.1f %% | load %6.1f Nm | ECU %-8s%s | MC %-11s %s\n",
           oc_bench_time_s(b), b->engine[0].four.plant.rpm, b->engine[0].four.plant.fuel_pct, b->load_torque_nm, oc_ecu_state_name(b->engine[0].four.ecu.state),
           b->engine[0].four.ecu.overspeed_tripped ? " TRIPPED" : "", mc_state_name(l->mc.state),
           (l->mc.state == MC_STATE_FAULT) ? mc_fault_name(l->mc.fault) : "");
}

int main(int argc, char **argv) {
    const char *scenario_path = NULL;
    const char *trace_path = NULL;
    const char *frames_path = NULL;
    int quiet = 0;
    const char *machine = "single";
    const char *peer = NULL;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--machine") == 0 && i + 1 < argc) {
            machine = argv[++i];
        } else if (strcmp(argv[i], "--peer") == 0 && i + 1 < argc) {
            peer = argv[++i];
        } else if (strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames_path = argv[++i];
        } else if (strcmp(argv[i], "--quiet") == 0) {
            quiet = 1;
        } else if (argv[i][0] != '-' && scenario_path == NULL) {
            scenario_path = argv[i];
        } else {
            usage();
            return 2;
        }
    }
    if (scenario_path == NULL) {
        usage();
        return 2;
    }

    const OcBenchConfig *machine_cfg = oc_bench_machine(machine);
    if (machine_cfg == NULL) {
        fprintf(stderr, "open-crank-run: no machine '%s' (known: %s)\n", machine, oc_bench_machine_names());
        return 2;
    }
#ifdef OC_HAVE_COSIM
    const char *peer_err = oc_peer_check(machine_cfg, peer);
    if (peer_err != NULL) {
        fprintf(stderr, "open-crank-run: %s: %s\n", machine, peer_err);
        return 2;
    }
#else
    if (peer != NULL || machine_cfg->crane_external) {
        fprintf(stderr, "open-crank-run: --peer and crane_mj need Linux (open-tick's co-simulation link)\n");
        return 2;
    }
#endif
    char err[600];
    if (!oc_scenario_load(scenario_path, &g_scenario, err, sizeof(err))) {
        fprintf(stderr, "open-crank-run: %s\n", err);
        return 1;
    }
    if (!g_scenario.has_end) {
        fprintf(stderr, "open-crank-run: %s has no `end` event; add one such as '30.0,end,0'\n", scenario_path);
        return 1;
    }

    FILE *trace = NULL;
    OtkTrace tr;
    if (trace_path != NULL) {
        trace = fopen(trace_path, "w");
        if (trace == NULL) {
            perror("open-crank-run: cannot open trace file");
            return 1;
        }
        if (!oc_trace_open_machine(&tr, trace, machine_cfg)) {
            fprintf(stderr, "open-crank-run: trace: %s\n", otk_trace_error(&tr));
            return 1;
        }
    }

    oc_loop_init(&g_loop, machine_cfg, oc_loop_mc_params(machine_cfg), &g_scenario);
#ifdef OC_HAVE_COSIM
    if (peer != NULL && !oc_peer_start(&g_peer, &g_loop.bench, peer)) {
        fprintf(stderr, "open-crank-run: %s\n", oc_peer_message(&g_peer));
        return OC_EXIT_COSIM;
    }
#endif

    FILE *frames_fp = NULL;
    OtkFrameLog frames;
    if (frames_path != NULL) {
        /* In memory both times are simulated: exact, so the error bound is 0. */
        const OtkFrameLogConfig cfg = { otk_ns_from_ms(g_loop.bench.cfg->step_ms), OTK_BUS_CLOCK_SIM, true, 0U,
                                        "open-crank-run" };
        frames_fp = fopen(frames_path, "w");
        if (frames_fp == NULL || !otk_framelog_init(&frames, frames_fp, &cfg)) {
            fprintf(stderr, "open-crank-run: cannot write %s\n", frames_path);
            return 1;
        }
        oc_loop_set_frame_log(&g_loop, &frames);
    }
    if (!quiet) {
        printf("open-crank-run: %s, %s, until %.1f s\n", scenario_path, oc_bench_name(&g_loop.bench),
               otk_ns_to_s(g_scenario.end));
    }
    while (!oc_bench_scenario_done(&g_loop.bench)) {
        oc_loop_step(&g_loop);
        if (oc_bench_external_failed(&g_loop.bench)) {
            break; /* the peer failed: named below, with no row for this step */
        }
        if (trace != NULL) {
            if (g_loop.dut == OC_LOOP_DUT_PC) {
                oc_trace_row_vessel(&tr, &g_loop.bench, &g_loop.pc);
            } else if (g_loop.dut == OC_LOOP_DUT_PMS) {
                oc_trace_row_power(&tr, &g_loop.bench, &g_loop.pms);
            } else {
                oc_trace_row(&tr, &g_loop.bench, &g_loop.mc);
            }
        }
        if (!quiet && g_loop.bench.t_ms % 1000U == 0U) {
            print_status(&g_loop);
        }
    }
    if (quiet) {
        print_status(&g_loop);
    }
    bool peer_ok = true;
#ifdef OC_HAVE_COSIM
    peer_ok = oc_peer_finish(&g_peer, "open-crank-run");
#endif

    if (trace != NULL && !otk_trace_ok(&tr)) {
        fprintf(stderr, "open-crank-run: trace: %s\n", otk_trace_error(&tr));
    }
    if (trace != NULL && (fclose(trace) != 0 || !otk_trace_ok(&tr))) {
        perror("open-crank-run: writing trace");
        return 1;
    }
    if (frames_fp != NULL) {
        const bool frames_ok = otk_framelog_ok(&frames);
        if (!frames_ok) {
            fprintf(stderr, "open-crank-run: frame log: %s\n", otk_framelog_error(&frames));
        }
        if (fclose(frames_fp) != 0 || !frames_ok) {
            return 1;
        }
    }
    return (peer_ok && !oc_bench_external_failed(&g_loop.bench)) ? 0 : OC_EXIT_COSIM_RUN;
}
