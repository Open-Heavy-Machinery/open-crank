/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file accept_loop_main.c
 * @brief open-crank-accept-loop: the acceptance suite on the in-memory loop.
 *
 * Grades the reference machine controller (MC_DEFAULT_PARAMS, device under
 * test 0x27), or a mutant built from it, with the same oracle and criteria as
 * open-crank-accept, but in the closed loop of sim/runtime/loop.c: no bus, no
 * wall clock, as fast as the CPU allows. See docs/acceptance.md.
 *
 *     open-crank-accept-loop scenarios/hoist_step.csv [--criteria <file>] [--verdicts <out.csv>]
 *                            [--frames <out.csv>]
 *
 * The frames in the loop's to_bench queue are those the controller sent in
 * the previous step; oc_loop_step() hands them to the bench at the start of
 * the step, so the oracle sees them with the same bench time as in the
 * socket runner. On a machine with a switchboard (power) the oracle also
 * reads what the controller received in that step (the loop's dut_rx), first:
 * the switchboard's state is graded as the PMS saw it.
 *
 * On crane_mj (v1.1) --peer "<command>" starts the crane's mechanics on
 * open-tick's co-simulation link (peer.h); a peer that fails gives no verdict.
 *
 * Exit codes: 0 pass, 1 fail, 2 usage, format, I/O, a full link or a failed peer (no verdict).
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opencrank/accept.h>
#include <opencrank/runtime/loop.h>
#include <opentick/oracle.h>

#ifdef OC_HAVE_COSIM
#include "peer.h"
static OcPeer g_peer; /* holds the link's buffers: keep it off the stack */
#endif

#define EXIT_PASS 0
#define EXIT_FAIL 1
#define EXIT_ERROR 2

static OcScenario g_scenario;
static OtkOracle g_oracle;
static OcLoop g_loop;

static void usage(void) {
    fprintf(stderr,
            "usage: open-crank-accept-loop <scenario.csv> [--machine <name>] [--peer <command>] [--engine <address>] [--criteria <file>] [--verdicts <out.csv>] [--frames <out.csv>]\n"
            "  --criteria  defaults to the scenario's path with .csv replaced by .accept.csv\n"
            "  --verdicts  writes the oracle's verdicts, one row per criterion (open-tick docs/verdict-format.md)\n"
            "  --frames    writes every frame of the in-memory bus (open-tick docs/frame-log-format.md)\n"
            "  --machine   the machine to simulate (default single): %s\n"
            "  --peer      crane_mj only (v1.1): the command that starts the crane's mechanics (sh -c)\n"
            "  --engine    the address of the engine whose TSC1 counts (default 0x00)\n"
            "  Grades the machine's reference controller (0x%02X: the machine controller, the propulsion\n"
            "  controller on vessel, the PMS on power) in the in-memory loop.\n",
            oc_bench_machine_names(), (unsigned)OC_ACCEPT_DUT_DEFAULT);
}

/* An address 0..0xFD, decimal or 0x-prefixed. */
static bool parse_address(const char *s, uint8_t *out) {
    char *end = NULL;
    const unsigned long v = strtoul(s, &end, 0);
    if (end == s || *end != '\0' || v > 0xFDUL) {
        return false;
    }
    *out = (uint8_t)v;
    return true;
}

int main(int argc, char **argv) {
    const char *machine = "single";
    const char *peer = NULL;
    uint8_t engine = 0x00U;
    const char *scenario_path = NULL;
    const char *criteria_path = NULL;
    const char *verdicts_path = NULL;
    const char *frames_path = NULL;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--machine") == 0 && i + 1 < argc) {
            machine = argv[++i];
        } else if (strcmp(argv[i], "--peer") == 0 && i + 1 < argc) {
            peer = argv[++i];
        } else if (strcmp(argv[i], "--engine") == 0 && i + 1 < argc) {
            if (!parse_address(argv[++i], &engine)) {
                fprintf(stderr, "open-crank-accept-loop: --engine takes an address 0..0xFD, not '%s'\n", argv[i]);
                return EXIT_ERROR;
            }
        } else if (strcmp(argv[i], "--criteria") == 0 && i + 1 < argc) {
            criteria_path = argv[++i];
        } else if (strcmp(argv[i], "--verdicts") == 0 && i + 1 < argc) {
            verdicts_path = argv[++i];
        } else if (strcmp(argv[i], "--frames") == 0 && i + 1 < argc) {
            frames_path = argv[++i];
        } else if (argv[i][0] != '-' && scenario_path == NULL) {
            scenario_path = argv[i];
        } else {
            usage();
            return EXIT_ERROR;
        }
    }
    if (scenario_path == NULL) {
        usage();
        return EXIT_ERROR;
    }

    char default_criteria[4096];
    if (criteria_path == NULL) {
        const size_t n = strlen(scenario_path);
        if (n < 4U || strcmp(&scenario_path[n - 4U], ".csv") != 0 || n + 8U > sizeof(default_criteria)) {
            fprintf(stderr, "open-crank-accept-loop: the scenario's name does not end in .csv; give --criteria\n");
            return EXIT_ERROR;
        }
        (void)snprintf(default_criteria, sizeof(default_criteria), "%.*s.accept.csv", (int)(n - 4U), scenario_path);
        criteria_path = default_criteria;
    }

    char err[600];
    if (!oc_scenario_load(scenario_path, &g_scenario, err, sizeof(err))) {
        fprintf(stderr, "open-crank-accept-loop: %s: %s\n", scenario_path, err);
        return EXIT_ERROR;
    }
    if (!g_scenario.has_end) {
        fprintf(stderr, "open-crank-accept-loop: %s has no end event; the run would never finish\n", scenario_path);
        return EXIT_ERROR;
    }

    const OcBenchConfig *machine_cfg = oc_bench_machine(machine);
    if (machine_cfg == NULL) {
        fprintf(stderr, "open-crank-accept-loop: no machine '%s' (known: %s)\n", machine, oc_bench_machine_names());
        return EXIT_ERROR;
    }
#ifdef OC_HAVE_COSIM
    const char *peer_err = oc_peer_check(machine_cfg, peer);
    if (peer_err != NULL) {
        fprintf(stderr, "open-crank-accept-loop: %s: %s\n", machine, peer_err);
        return EXIT_ERROR;
    }
#else
    if (peer != NULL || machine_cfg->crane_external) {
        fprintf(stderr, "open-crank-accept-loop: --peer and crane_mj need Linux (open-tick's co-simulation link)\n");
        return EXIT_ERROR;
    }
#endif
    oc_loop_init(&g_loop, machine_cfg, oc_loop_mc_params(machine_cfg), &g_scenario);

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
        oc_accept_init_power(&accept, MC_DEFAULT_PARAMS.source_address, machine_cfg->switchboard->address, sets, n_sets,
                             &table);
    } else if (crane) { /* v0.9: the crane's own table */
        oc_accept_init_crane(&accept, MC_DEFAULT_PARAMS.source_address, machine_cfg->engines[0].address, OC_ADDR_BENCH,
                             machine_cfg->crane, &table);
    } else {
        oc_accept_init_engine(&accept, MC_DEFAULT_PARAMS.source_address, engine, &table);
    }
    if (!otk_oracle_load(&g_oracle, criteria_path, &table, &g_scenario, &OC_SIGNAL_TABLE,
                         otk_ns_from_ms(g_loop.bench.cfg->step_ms), err, sizeof(err))) {
        fprintf(stderr, "open-crank-accept-loop: %s: %s\n", criteria_path, err);
        return EXIT_ERROR;
    }

    FILE *frames_fp = NULL;
    OtkFrameLog frames;
    if (frames_path != NULL) {
        /* In memory both times are simulated: exact, so the error bound is 0. */
        const OtkFrameLogConfig cfg = { otk_ns_from_ms(g_loop.bench.cfg->step_ms), OTK_BUS_CLOCK_SIM, true, 0U,
                                        "open-crank-accept-loop" };
        frames_fp = fopen(frames_path, "w");
        if (frames_fp == NULL || !otk_framelog_init(&frames, frames_fp, &cfg)) {
            fprintf(stderr, "open-crank-accept-loop: cannot write %s\n", frames_path);
            return EXIT_ERROR;
        }
        oc_loop_set_frame_log(&g_loop, &frames);
    }

    printf("open-crank-accept-loop: [%s] in memory, scenario %s, criteria %s, reference controller 0x%02X\n",
           oc_bench_name(&g_loop.bench), scenario_path, criteria_path, (unsigned)MC_DEFAULT_PARAMS.source_address);
#ifdef OC_HAVE_COSIM
    if (peer != NULL && !oc_peer_start(&g_peer, &g_loop.bench, peer)) {
        fprintf(stderr, "open-crank-accept-loop: %s; no verdict\n", oc_peer_message(&g_peer));
        return EXIT_ERROR;
    }
#endif

    for (;;) {
        for (size_t i = 0; reads_rx && i < otk_can_queue_count(&g_loop.dut_rx); i++) {
            otk_oracle_frame(&g_oracle, otk_can_queue_at(&g_loop.dut_rx, i), otk_ns_from_ms(g_loop.bench.t_ms));
        }
        for (size_t i = 0; i < otk_can_queue_count(&g_loop.to_bench); i++) {
            otk_oracle_frame(&g_oracle, otk_can_queue_at(&g_loop.to_bench, i), otk_ns_from_ms(g_loop.bench.t_ms));
        }
        otk_oracle_step(&g_oracle, otk_ns_from_ms(g_loop.bench.t_ms));
        if (oc_bench_scenario_done(&g_loop.bench)) {
            break;
        }
        oc_loop_step(&g_loop);
        if (oc_bench_external_failed(&g_loop.bench)) {
            break; /* the peer failed: no verdict, named below */
        }
    }
    bool peer_ok = true;
#ifdef OC_HAVE_COSIM
    peer_ok = oc_peer_finish(&g_peer, "open-crank-accept-loop");
#endif
    if (!peer_ok || oc_bench_external_failed(&g_loop.bench)) {
        fprintf(stderr, "open-crank-accept-loop: the crane's peer failed; no verdict\n");
        return EXIT_ERROR;
    }

    if (frames_fp != NULL) {
        const bool frames_ok = otk_framelog_ok(&frames);
        if (!frames_ok) {
            fprintf(stderr, "open-crank-accept-loop: frame log: %s\n", otk_framelog_error(&frames));
        }
        if (fclose(frames_fp) != 0 || !frames_ok) {
            return EXIT_ERROR;
        }
    }
    if (oc_bench_link_overflows(&g_loop.bench) != 0U) {
        fprintf(stderr, "open-crank-accept-loop: %u frames lost because a link was full; no verdict\n",
                (unsigned)oc_bench_link_overflows(&g_loop.bench));
        return EXIT_ERROR;
    }
    const bool pass = otk_oracle_report(&g_oracle, stdout);
    if (verdicts_path != NULL) {
        FILE *vf = fopen(verdicts_path, "w");
        const bool written = vf != NULL && otk_oracle_write_verdicts(&g_oracle, vf);
        if (vf == NULL || fclose(vf) != 0 || !written) {
            fprintf(stderr, "open-crank-accept-loop: cannot write %s\n", verdicts_path);
            return EXIT_ERROR;
        }
    }
    const size_t total = otk_oracle_count(&g_oracle);
    if (pass) {
        printf("open-crank-accept-loop: PASS (%zu of %zu criteria)\n", total, total);
        return EXIT_PASS;
    }
    printf("open-crank-accept-loop: FAIL (%zu of %zu criteria failed)\n", otk_oracle_failures(&g_oracle), total);
    return EXIT_FAIL;
}
