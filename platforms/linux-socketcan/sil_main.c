/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file sil_main.c
 * @brief open-crank-sil: the simulated machine (plant, engine ECU, hoist
 *        pump, operator panel) on a SocketCAN bus, paced by the wall clock.
 *
 *     open-crank-sil vcan0 scenarios/hoist_step.csv [--trace sil.csv] [--frames sil.frames.csv]
 *
 * The device under test (open-crank-mc, or your own controller) runs as a
 * separate process or board on the same bus. When the scenario reaches its
 * `end` event the machine keeps running with the last values until Ctrl+C,
 * or, with --stop-at-end, stops there.
 *
 * v1.1: on crane_mj, --peer "<command>" starts the crane's mechanics on
 * open-tick's co-simulation link (peer.h), one exchange inside each paced
 * step; a peer that fails stops the run with exit status 6. --lateness <file>
 * writes how late each step woke up (the pacer's measure, one row per step),
 * for a paced run to state its timing.
 *
 * v1.2, free operation: on a machine with a crane, --cab <address> leaves
 * OC_CRANE_LEVERS and OC_OPERATOR to a cab at that address: the bench sends
 * neither.
 */

#define _POSIX_C_SOURCE 200809L

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/trace.h>

#include <opencrank/can_otk.h>
#include <opentick/host/pacer.h>
#include <opentick/host/socketcan.h>

#include "../host/peer.h"
#include "frames_sock.h"

static OcPeer g_peer; /* holds the link's buffers: keep it off the stack */

static volatile sig_atomic_t g_running = 1;
static OcScenario g_scenario;

static void handle_sigint(int sig) {
    (void)sig;
    g_running = 0;
}

static void usage(void) {
    fprintf(stderr, "usage: open-crank-sil <can-interface> <scenario.csv> [--machine <name>] [--peer <command>] [--trace <out.csv>] [--frames <out.csv>]\n"
                    "                     [--lateness <out.csv>] [--stop-at-end] [--cab <address>]\n"
                    "  --machine  the machine to simulate (default single): %s\n"
                    "  --peer     crane_mj only (v1.1): the command that starts the crane's mechanics (sh -c)\n"
                    "  --lateness writes how late each step woke up: step,late_us\n"
                    "  --stop-at-end  stops at the scenario's end instead of holding the last values\n"
                    "  --cab      crane and crane_mj (v1.2): a cab at this address sends the levers and OC_OPERATOR, not the bench\n"
                    "  example: open-crank-sil vcan0 scenarios/hoist_step.csv\n",
            oc_bench_machine_names());
}

int main(int argc, char **argv) {
    const char *ifname = NULL;
    const char *scenario_path = NULL;
    const char *trace_path = NULL;
    const char *frames_path = NULL;
    const char *machine = "single";
    const char *peer = NULL;
    const char *lateness_path = NULL;
    bool stop_at_end = false;
    bool has_cab = false;
    unsigned long cab = 0UL;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--machine") == 0 && i + 1 < argc) {
            machine = argv[++i];
        } else if (strcmp(argv[i], "--peer") == 0 && i + 1 < argc) {
            peer = argv[++i];
        } else if (strcmp(argv[i], "--lateness") == 0 && i + 1 < argc) {
            lateness_path = argv[++i];
        } else if (strcmp(argv[i], "--cab") == 0 && i + 1 < argc) {
            char *end = NULL;
            const char *arg = argv[++i];
            cab = strtoul(arg, &end, 0);
            if (end == arg || *end != '\0' || cab > 0xFDUL) {
                fprintf(stderr, "open-crank-sil: bad address '%s' (0x00..0xFD)\n", arg);
                return 2;
            }
            has_cab = true;
        } else if (strcmp(argv[i], "--stop-at-end") == 0) {
            stop_at_end = true;
        } else if (strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames_path = argv[++i];
        } else if (argv[i][0] != '-' && ifname == NULL) {
            ifname = argv[i];
        } else if (argv[i][0] != '-' && scenario_path == NULL) {
            scenario_path = argv[i];
        } else {
            usage();
            return 2;
        }
    }
    if (ifname == NULL || scenario_path == NULL) {
        usage();
        return 2;
    }

    const OcBenchConfig *machine_cfg = oc_bench_machine(machine);
    if (machine_cfg == NULL) {
        fprintf(stderr, "open-crank-sil: no machine '%s' (known: %s)\n", machine, oc_bench_machine_names());
        return 2;
    }
    const char *peer_err = oc_peer_check(machine_cfg, peer);
    if (peer_err != NULL) {
        fprintf(stderr, "open-crank-sil: %s: %s\n", machine, peer_err);
        return 2;
    }
    const char *cab_err = has_cab ? oc_bench_cab_check(machine_cfg, (uint8_t)cab) : NULL;
    if (cab_err != NULL) {
        fprintf(stderr, "open-crank-sil: %s: --cab 0x%02lX: %s\n", machine, cab, cab_err);
        return 2;
    }
    FILE *lateness = NULL;
    if (lateness_path != NULL) {
        lateness = fopen(lateness_path, "w");
        if (lateness == NULL) {
            perror("open-crank-sil: cannot open the lateness file");
            return 1;
        }
        fprintf(lateness, "step,late_us\n");
    }
    char err[600];
    if (!oc_scenario_load(scenario_path, &g_scenario, err, sizeof(err))) {
        fprintf(stderr, "open-crank-sil: %s\n", err);
        return 1;
    }

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    OtkSocketCan sock;
    if (!otk_socketcan_open(&sock, ifname)) {
        perror("open-crank-sil: cannot open CAN interface. Try: sudo modprobe vcan && "
               "sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0");
        return 1;
    }

    FILE *trace = NULL;
    OtkTrace tr;
    if (trace_path != NULL) {
        trace = fopen(trace_path, "w");
        if (trace == NULL) {
            perror("open-crank-sil: cannot open trace file");
            otk_socketcan_close(&sock);
            return 1;
        }
        if (!oc_trace_open_machine(&tr, trace, machine_cfg)) {
            fprintf(stderr, "open-crank-sil: trace: %s\n", otk_trace_error(&tr));
            otk_socketcan_close(&sock);
            return 1;
        }
    }

    OcBench bench;
    oc_bench_init(&bench, machine_cfg);
    oc_bench_set_scenario(&bench, &g_scenario);
    if (has_cab) {
        oc_bench_set_cab(&bench); /* v1.2: the cab sends the levers and OC_OPERATOR */
    }
    static OcFramesSock frames; /* large: keep it off the stack */
    const bool log_frames = frames_path != NULL;
    if (log_frames) {
        if (!oc_frames_sock_open(&frames, frames_path, &sock, otk_ns_from_ms(bench.cfg->step_ms), "open-crank-sil")) {
            if (trace != NULL) {
                fclose(trace);
            }
            otk_socketcan_close(&sock);
            return 1;
        }
        oc_bench_set_frame_log(&bench, &frames.log);
    }

    if (peer != NULL && !oc_peer_start(&g_peer, &bench, peer)) {
        fprintf(stderr, "open-crank-sil: %s\n", oc_peer_message(&g_peer));
        otk_socketcan_close(&sock);
        return OC_EXIT_COSIM;
    }

    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(bench.cfg->step_ms));
    if (log_frames) {
        oc_frames_sock_anchor(&frames); /* t = 0 */
    }

    printf("open-crank-sil: [%s] on %s, scenario %s (Ctrl+C to stop)\n", oc_bench_name(&bench), ifname,
           scenario_path);

    int end_reported = 0;
    while (g_running) {
        OtkCanFrame in;
        OtkSocketCanRxInfo rx = { false, false, 0U };
        while ((log_frames ? otk_socketcan_recv_ex(&sock, &in, &rx) : otk_socketcan_recv(&sock, &in)) > 0) {
            if (rx.own) {
                oc_frames_sock_own(&frames, &in, &rx); /* one of ours, back with its kernel time */
                continue;
            }
            J1939Frame f;
            if (oc_frame_from_otk(&in, &f)) {
                oc_bench_rx_at(&bench, &f, log_frames ? oc_frames_sock_rx_time(&frames, &rx) : OTK_FRAMELOG_NO_TIME);
            }
        }

        J1939Frame tx[OC_BENCH_TX_MAX];
        OcBenchTxInfo txi[OC_BENCH_TX_MAX];
        const size_t n = oc_bench_step_ex(&bench, tx, txi, sizeof(tx) / sizeof(tx[0]));
        if (oc_bench_external_failed(&bench)) {
            break; /* the peer failed: named below */
        }
        for (size_t i = 0; i < n; i++) {
            OtkCanFrame out;
            oc_frame_to_otk(&tx[i], &out);
            const bool sent = otk_socketcan_send(&sock, &out);
            if (log_frames) {
                oc_frames_sock_sent(&frames, &out, &txi[i], sent);
            }
        }
        if (trace != NULL) {
            oc_trace_row(&tr, &bench, NULL);
        }

        if (bench.t_ms % 500U == 0U && oc_bench_machine_kind(bench.cfg) == OC_ENGINE_TWO_STROKE) {
            printf("[%7.2fs] rpm %7.2f | fuel index %5.1f %% | ECS %-8s | lever %7.2f\n", oc_bench_time_s(&bench),
                   bench.engine[0].two.plant.rpm, bench.engine[0].two.plant.fuel_index_pct, oc_me_state_name(bench.engine[0].two.ecs.state),
                   bench.sig.lever_rpm);
            fflush(stdout);
        } else if (bench.t_ms % 500U == 0U) {
            printf("[%7.2fs] rpm %7.1f | fuel %5.1f %% | load %6.1f Nm | ECU %-8s | speed set by 0x%02X | pump %5.1f %%\n",
                   oc_bench_time_s(&bench), bench.engine[0].four.plant.rpm, bench.engine[0].four.plant.fuel_pct, bench.load_torque_nm,
                   oc_ecu_state_name(bench.engine[0].four.ecu.state), (unsigned)bench.engine[0].four.ecu.controlling_address,
                   bench.pump_cmd_applied_pct);
            fflush(stdout);
        }
        if (!end_reported && oc_bench_scenario_done(&bench)) {
            if (stop_at_end) {
                printf("open-crank-sil: scenario ended at %.1f s\n", oc_bench_time_s(&bench));
                break;
            }
            printf("open-crank-sil: scenario ended at %.1f s; holding the last values (Ctrl+C to stop)\n",
                   oc_bench_time_s(&bench));
            end_reported = 1;
        }
        otk_pacer_wait(&pacer);
        if (lateness != NULL) {
            fprintf(lateness, "%u,%.1f\n", (unsigned)(bench.t_ms / bench.cfg->step_ms), (double)pacer.last_late / 1000.0);
        }
    }

    printf("open-crank-sil: stopped (%u late steps, the latest %.3f ms)\n", (unsigned)pacer.overruns,
           (double)pacer.max_late / 1e6);
    if (trace != NULL) {
        fclose(trace);
    }
    int rc = 0;
    if (lateness != NULL && fclose(lateness) != 0) {
        rc = 1;
    }
    if (!oc_peer_finish(&g_peer, "open-crank-sil") || oc_bench_external_failed(&bench)) {
        rc = OC_EXIT_COSIM;
    }
    if (log_frames && !oc_frames_sock_close(&frames, "open-crank-sil")) {
        rc = 1;
    }
    otk_socketcan_close(&sock);
    return rc;
}
