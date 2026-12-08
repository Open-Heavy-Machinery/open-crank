/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file accept_main.c
 * @brief open-crank-accept: the simulated machine on a SocketCAN bus, as
 *        open-crank-sil, graded by the acceptance oracle from the frames
 *        the device under test sends. See docs/acceptance.md.
 *
 *     open-crank-accept vcan0 scenarios/hoist_step.csv [--criteria <file>] [--dut <address>] [--trace <out.csv>]
 *                       [--verdicts <out.csv>]
 *
 * On a machine with a switchboard (power) the oracle also reads the frames
 * the bench sends, as the PMS receives them (the switchboard's state).
 * Every received frame goes to the oracle first and then to the bench, so
 * the oracle sees what the device under test sends even when fault
 * injection (fault.mc_tx_lost) keeps it from the engine. The oracle
 * evaluates once per step, after the received frames. The run ends when the
 * scenario reaches `end`.
 *
 * v1.1: on crane_mj, --peer "<command>" starts the crane's mechanics on
 * open-tick's co-simulation link (peer.h), one exchange inside each paced
 * step; --lateness <file> writes how late each step woke up.
 *
 * v1.2, free operation: on a machine with a crane, --cab <address> leaves
 * OC_CRANE_LEVERS and OC_OPERATOR to a cab at that address (the bench sends
 * neither) and the oracle reads the levers from it. Ctrl+C then ends the run
 * with a verdict: every window is graded up to the last step that ran.
 *
 * Exit codes: 0 pass, 1 fail, 2 usage, format, I/O, Ctrl+C (without --cab), a full link or a failed peer, 3 invalid
 * (late steps: the timing of the run cannot be trusted).
 */

#define _POSIX_C_SOURCE 200809L

#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opencrank/accept.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/trace.h>

#include <opencrank/can_otk.h>
#include <opentick/host/pacer.h>
#include <opentick/host/socketcan.h>
#include <opentick/oracle.h>

#include "../host/peer.h"
#include "frames_sock.h"

static OcPeer g_peer; /* holds the link's buffers: keep it off the stack */

#define EXIT_PASS 0
#define EXIT_FAIL 1
#define EXIT_ERROR 2
#define EXIT_INVALID 3

static volatile sig_atomic_t g_running = 1;
static OcScenario g_scenario;
static OtkOracle g_oracle;

static void handle_sigint(int sig) {
    (void)sig;
    g_running = 0;
}

static void usage(void) {
    fprintf(stderr,
            "usage: open-crank-accept <can-interface> <scenario.csv> [--machine <name>] [--engine <address>]"
            " [--criteria <file>] [--dut <address>]"
            " [--trace <out.csv>] [--verdicts <out.csv>] [--frames <out.csv>] [--peer <command>] [--lateness <out.csv>]"
            " [--cab <address>]\n"
            "  --criteria  defaults to the scenario's path with .csv replaced by .accept.csv\n"
            "  --verdicts  writes the oracle's verdicts, one row per criterion (open-tick docs/verdict-format.md)\n"
            "  --frames    writes every frame of the bus, with kernel times (open-tick docs/frame-log-format.md)\n"
            "  --dut       source address of the device under test, default 0x%02X\n"
            "  --machine   the machine to simulate (default single): %s\n"
            "  --engine    the address of the engine whose TSC1 counts (default 0x00)\n"
            "  --peer      crane_mj only (v1.1): the command that starts the crane's mechanics (sh -c)\n"
            "  --lateness  writes how late each step woke up: step,late_us\n"
            "  --cab       crane and crane_mj (v1.2): a cab at this address sends the levers and OC_OPERATOR, not the\n"
            "              bench; Ctrl+C ends the run with its verdicts, graded up to there\n"
            "  example: open-crank-accept vcan0 scenarios/hoist_step.csv\n",
            (unsigned)OC_ACCEPT_DUT_DEFAULT, oc_bench_machine_names());
}

static int parse_address(const char *s, uint8_t *out) {
    char *end = NULL;
    const unsigned long v = strtoul(s, &end, 0);
    if (end == s || *end != '\0' || v > 0xFDUL) {
        return 0;
    }
    *out = (uint8_t)v;
    return 1;
}

int main(int argc, char **argv) {
    const char *ifname = NULL;
    const char *scenario_path = NULL;
    const char *criteria_path = NULL;
    const char *trace_path = NULL;
    const char *frames_path = NULL;
    const char *verdicts_path = NULL;
    uint8_t dut = OC_ACCEPT_DUT_DEFAULT;
    uint8_t engine = 0x00U;
    const char *machine = "single";
    const char *peer = NULL;
    const char *lateness_path = NULL;
    bool has_cab = false;
    uint8_t cab = 0U;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--cab") == 0 && i + 1 < argc) {
            if (!parse_address(argv[++i], &cab)) {
                fprintf(stderr, "open-crank-accept: bad address '%s' (0x00..0xFD)\n", argv[i]);
                return EXIT_ERROR;
            }
            has_cab = true;
        } else if (strcmp(argv[i], "--peer") == 0 && i + 1 < argc) {
            peer = argv[++i];
        } else if (strcmp(argv[i], "--lateness") == 0 && i + 1 < argc) {
            lateness_path = argv[++i];
        } else if (strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames_path = argv[++i];
        } else if (strcmp(argv[i], "--criteria") == 0 && i + 1 < argc) {
            criteria_path = argv[++i];
        } else if (strcmp(argv[i], "--verdicts") == 0 && i + 1 < argc) {
            verdicts_path = argv[++i];
        } else if (strcmp(argv[i], "--machine") == 0 && i + 1 < argc) {
            machine = argv[++i];
        } else if (strcmp(argv[i], "--engine") == 0 && i + 1 < argc) {
            if (!parse_address(argv[++i], &engine)) {
                fprintf(stderr, "open-crank-accept: bad address '%s' (0x00..0xFD)\n", argv[i]);
                return EXIT_ERROR;
            }
        } else if (strcmp(argv[i], "--dut") == 0 && i + 1 < argc) {
            if (!parse_address(argv[++i], &dut)) {
                fprintf(stderr, "open-crank-accept: bad address '%s' (0x00..0xFD)\n", argv[i]);
                return EXIT_ERROR;
            }
        } else if (argv[i][0] != '-' && ifname == NULL) {
            ifname = argv[i];
        } else if (argv[i][0] != '-' && scenario_path == NULL) {
            scenario_path = argv[i];
        } else {
            usage();
            return EXIT_ERROR;
        }
    }
    if (ifname == NULL || scenario_path == NULL) {
        usage();
        return EXIT_ERROR;
    }

    char default_criteria[4096];
    if (criteria_path == NULL) {
        const size_t n = strlen(scenario_path);
        if (n < 4U || strcmp(&scenario_path[n - 4U], ".csv") != 0 || n + 8U > sizeof(default_criteria)) {
            fprintf(stderr, "open-crank-accept: the scenario's name does not end in .csv; give --criteria\n");
            return EXIT_ERROR;
        }
        (void)snprintf(default_criteria, sizeof(default_criteria), "%.*s.accept.csv", (int)(n - 4U), scenario_path);
        criteria_path = default_criteria;
    }

    char err[600];
    if (!oc_scenario_load(scenario_path, &g_scenario, err, sizeof(err))) {
        fprintf(stderr, "open-crank-accept: %s: %s\n", scenario_path, err);
        return EXIT_ERROR;
    }
    if (!g_scenario.has_end) {
        fprintf(stderr, "open-crank-accept: %s has no end event; the run would never finish\n", scenario_path);
        return EXIT_ERROR;
    }

    OcBench bench;
    const OcBenchConfig *machine_cfg = oc_bench_machine(machine);
    if (machine_cfg == NULL) {
        fprintf(stderr, "open-crank-accept: no machine '%s' (known: %s)\n", machine, oc_bench_machine_names());
        return EXIT_ERROR;
    }
    const char *peer_err = oc_peer_check(machine_cfg, peer);
    if (peer_err != NULL) {
        fprintf(stderr, "open-crank-accept: %s: %s\n", machine, peer_err);
        return EXIT_ERROR;
    }
    if (has_cab) {
        const char *cab_err = oc_bench_cab_check(machine_cfg, cab);
        if (cab_err == NULL && cab == dut) {
            cab_err = "the cab cannot be at the device under test's address";
        }
        if (cab_err != NULL) {
            fprintf(stderr, "open-crank-accept: %s: --cab 0x%02X: %s\n", machine, (unsigned)cab, cab_err);
            return EXIT_ERROR;
        }
    }
    oc_bench_init(&bench, machine_cfg);
    oc_bench_set_scenario(&bench, &g_scenario);
    if (has_cab) {
        oc_bench_set_cab(&bench); /* v1.2: the cab sends the levers and OC_OPERATOR */
    }

    OcAccept accept;
    OtkOracleTable table;
    const bool power = machine_cfg->switchboard != NULL;
    const bool crane = machine_cfg->crane != NULL;
    const bool reads_rx = power || crane; /* the oracle also reads what the DUT receives */
    if (power) {
        uint8_t sets[OC_ACCEPT_MAX_SETS] = { 0U };
        const size_t n_sets = (machine_cfg->n_engines < OC_ACCEPT_MAX_SETS) ? machine_cfg->n_engines : OC_ACCEPT_MAX_SETS;
        for (size_t i = 0U; i < n_sets; i++) {
            sets[i] = machine_cfg->engines[i].address;
        }
        oc_accept_init_power(&accept, dut, machine_cfg->switchboard->address, sets, n_sets, &table);
    } else if (crane) { /* v0.9: the crane's own table */
        oc_accept_init_crane(&accept, dut, machine_cfg->engines[0].address, OC_ADDR_BENCH, machine_cfg->crane, &table);
        if (has_cab) {
            oc_accept_crane_levers_from(&accept, cab);
        }
    } else {
        oc_accept_init_engine(&accept, dut, engine, &table);
    }
    if (!otk_oracle_load(&g_oracle, criteria_path, &table, &g_scenario, &OC_SIGNAL_TABLE,
                         otk_ns_from_ms(bench.cfg->step_ms), err, sizeof(err))) {
        fprintf(stderr, "open-crank-accept: %s: %s\n", criteria_path, err);
        return EXIT_ERROR;
    }

    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    OtkSocketCan sock;
    if (!otk_socketcan_open(&sock, ifname)) {
        perror("open-crank-accept: cannot open CAN interface. Try: sudo modprobe vcan && "
               "sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0");
        return EXIT_ERROR;
    }

    FILE *trace = NULL;
    OtkTrace tr;
    if (trace_path != NULL) {
        trace = fopen(trace_path, "w");
        if (trace == NULL) {
            perror("open-crank-accept: cannot open trace file");
            otk_socketcan_close(&sock);
            return EXIT_ERROR;
        }
        if (!oc_trace_open_machine(&tr, trace, machine_cfg)) {
            fprintf(stderr, "open-crank-accept: trace: %s\n", otk_trace_error(&tr));
            fclose(trace);
            otk_socketcan_close(&sock);
            return EXIT_ERROR;
        }
    }

    static OcFramesSock frames; /* large: keep it off the stack */
    const bool log_frames = frames_path != NULL;
    if (log_frames) {
        if (!oc_frames_sock_open(&frames, frames_path, &sock, otk_ns_from_ms(bench.cfg->step_ms), "open-crank-accept")) {
            if (trace != NULL) {
                fclose(trace);
            }
            otk_socketcan_close(&sock);
            return EXIT_ERROR;
        }
        oc_bench_set_frame_log(&bench, &frames.log);
    }

    printf("open-crank-accept: [%s] on %s, scenario %s, criteria %s, device under test 0x%02X\n",
           oc_bench_name(&bench), ifname, scenario_path, criteria_path, (unsigned)dut);
    if (has_cab) {
        printf("open-crank-accept: the cab at 0x%02X sends the levers and OC_OPERATOR; Ctrl+C ends the run with its"
               " verdicts\n", (unsigned)cab);
    }
    fflush(stdout);

    FILE *lateness = NULL;
    if (lateness_path != NULL) {
        lateness = fopen(lateness_path, "w");
        if (lateness == NULL) {
            perror("open-crank-accept: cannot open the lateness file");
            return EXIT_ERROR;
        }
        fprintf(lateness, "step,late_us\n");
    }
    if (peer != NULL && !oc_peer_start(&g_peer, &bench, peer)) {
        fprintf(stderr, "open-crank-accept: %s; no verdict\n", oc_peer_message(&g_peer));
        otk_socketcan_close(&sock);
        return EXIT_ERROR;
    }

    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(bench.cfg->step_ms));
    if (log_frames) {
        oc_frames_sock_anchor(&frames); /* t = 0 */
    }
    uint32_t dut_frames = 0U;
    OtkNs graded = 0U; /* the last step the oracle evaluated */
    while (g_running) {
        OtkCanFrame in;
        OtkSocketCanRxInfo rx = { false, false, 0U };
        while ((log_frames ? otk_socketcan_recv_ex(&sock, &in, &rx) : otk_socketcan_recv(&sock, &in)) > 0) {
            if (rx.own) {
                oc_frames_sock_own(&frames, &in, &rx); /* one of ours, back with its kernel time */
                continue;
            }
            otk_oracle_frame(&g_oracle, &in, otk_ns_from_ms(bench.t_ms));
            J1939Frame f;
            if (oc_frame_from_otk(&in, &f)) {
                if (j1939_id_source(f.id) == dut) {
                    dut_frames++;
                }
                oc_bench_rx_at(&bench, &f, log_frames ? oc_frames_sock_rx_time(&frames, &rx) : OTK_FRAMELOG_NO_TIME);
            }
        }
        otk_oracle_step(&g_oracle, otk_ns_from_ms(bench.t_ms));
        graded = otk_ns_from_ms(bench.t_ms);
        if (oc_bench_scenario_done(&bench)) {
            break;
        }

        J1939Frame tx[OC_BENCH_TX_MAX];
        OcBenchTxInfo txi[OC_BENCH_TX_MAX];
        const size_t n = oc_bench_step_ex(&bench, tx, txi, sizeof(tx) / sizeof(tx[0]));
        if (oc_bench_external_failed(&bench)) {
            break; /* the peer failed: no verdict, named below */
        }
        for (size_t i = 0; i < n; i++) {
            OtkCanFrame out;
            oc_frame_to_otk(&tx[i], &out);
            const bool sent = otk_socketcan_send(&sock, &out);
            if (log_frames) {
                oc_frames_sock_sent(&frames, &out, &txi[i], sent);
            }
            if (reads_rx && sent) {
                /* the switchboard's or the crane's frames, as the DUT receives them (open-crank-accept-loop's dut_rx) */
                otk_oracle_frame(&g_oracle, &out, otk_ns_from_ms(bench.t_ms));
            }
        }
        if (trace != NULL) {
            oc_trace_row(&tr, &bench, NULL); /* power: the PMS's columns empty, it runs in another process */
        }
        otk_pacer_wait(&pacer);
        if (lateness != NULL) {
            fprintf(lateness, "%u,%.1f\n", (unsigned)(bench.t_ms / bench.cfg->step_ms), (double)pacer.last_late / 1000.0);
        }
    }
    const bool peer_ok = oc_peer_finish(&g_peer, "open-crank-accept") && !oc_bench_external_failed(&bench);
    if (lateness != NULL && fclose(lateness) != 0) {
        fprintf(stderr, "open-crank-accept: cannot write %s\n", lateness_path);
        return EXIT_ERROR;
    }

    if (trace != NULL) {
        fclose(trace);
    }
    if (log_frames) {
        if (!oc_frames_sock_close(&frames, "open-crank-accept")) {
            otk_socketcan_close(&sock);
            return EXIT_ERROR;
        }
    }
    otk_socketcan_close(&sock);

    if (!peer_ok) {
        fprintf(stderr, "open-crank-accept: the crane's peer failed at %.2f s; no verdict\n", oc_bench_time_s(&bench));
        return EXIT_ERROR;
    }
    if (!g_running && !has_cab) {
        fprintf(stderr, "open-crank-accept: interrupted at %.2f s; no verdict\n", oc_bench_time_s(&bench));
        return EXIT_ERROR;
    }
    if (!g_running) { /* v1.2: free operation ends when the operator stops it */
        oc_accept_stop(&g_oracle, graded);
        printf("open-crank-accept: stopped by Ctrl+C at %.2f s; every window graded up to there\n",
               (double)graded / 1e9);
    }

    if (oc_bench_link_overflows(&bench) != 0U) {
        fprintf(stderr, "open-crank-accept: %u frames lost because a link was full; no verdict\n",
                (unsigned)oc_bench_link_overflows(&bench));
        return EXIT_ERROR;
    }
    const bool pass = otk_oracle_report(&g_oracle, stdout);
    const size_t total = otk_oracle_count(&g_oracle);
    const size_t failed = otk_oracle_failures(&g_oracle);
    const unsigned late = (unsigned)pacer.overruns;
    if (verdicts_path != NULL) {
        FILE *vf = fopen(verdicts_path, "w");
        const bool written = vf != NULL && otk_oracle_write_verdicts(&g_oracle, vf);
        if (vf == NULL || fclose(vf) != 0 || !written) {
            fprintf(stderr, "open-crank-accept: cannot write %s\n", verdicts_path);
            return EXIT_ERROR;
        }
    }

    if (dut_frames == 0U) {
        printf("open-crank-accept: no frames from 0x%02X were seen; is the device under test on the bus?\n",
               (unsigned)dut);
    }
    if (otk_oracle_failed(&g_oracle, "S2") || otk_oracle_failed(&g_oracle, "S1")) {
        printf("If the device under test is a board, reset it before each run.\n");
    }
    if (late > 0U) {
        printf("open-crank-accept: INVALID: %u late steps; the timing of this run cannot be trusted\n", late);
        return EXIT_INVALID;
    }
    if (pass) {
        printf("open-crank-accept: PASS (%zu of %zu criteria), 0 late steps\n", total, total);
        return EXIT_PASS;
    }
    printf("open-crank-accept: FAIL (%zu of %zu criteria failed), %u late steps\n", failed, total, late);
    return EXIT_FAIL;
}
