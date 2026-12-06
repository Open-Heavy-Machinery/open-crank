/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file l2_run_main.c
 * @brief open-crank-l2-run: a Level 2 scenario in memory (sim/l2/l2_loop.h):
 *        the Level 2 plant and the simulated machine controller against the
 *        reference engine-ECU logic, through a model of the bridge's edges and
 *        captures. Headless, free-running, deterministic.
 *
 *     open-crank-l2-run scenarios/l2/hold_1500.csv [--trace t.csv] [--criteria c.csv]
 *                       [--verdicts v.csv] [--jitter j.csv] [--quiet]
 *
 * With --criteria (or a <scenario>.accept.csv next to the scenario) the run is
 * graded by open-tick's oracle on the Level 2 observables (l2_accept.h).
 * --jitter writes the jitter budget of the run (docs/acceptance.md).
 *
 * --can <iface> (v0.8, Linux): the machine controller is another process on
 * that CAN interface (open-crank-mc), not the one in memory; the ECU stays in
 * memory. The loop sends the operator's frames and the ECU's EEC1 and takes
 * the controller's TSC1 and OC_PUMP_CMD from the bus (l2_loop.h, the external
 * controller). The run is paced by the wall clock every 10 ms, ten 1 ms steps
 * at a time: the loop puts frames on the bus and the controller runs only at
 * 10 ms boundaries, so nothing between them waits on the bus. The controller
 * keeps its own clock, not synchronised to the plant's. A run in which the
 * controller sent nothing, or a frame could not be sent, has no verdict.
 *
 * Exit 0 pass (or no criteria), 1 a criterion failed, 2 an error, 3 invalid
 * (--can: late steps, the timing of the run cannot be trusted).
 */

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <opencrank/l2/l2_accept.h>
#include <opencrank/l2/l2_loop.h>
#include <opencrank/runtime/bench.h>
#include <opentick/oracle.h>
#include <opentick/trace.h>
#ifdef OC_HAVE_SOCKETCAN
#include <opencrank/can_otk.h>
#include <opentick/host/pacer.h>
#include <opentick/host/socketcan.h>
#endif

enum { EXIT_PASS = 0, EXIT_FAIL = 1, EXIT_ERROR = 2, EXIT_INVALID = 3 };

#define SOI_KEEP 200000U

static OcScenario g_scenario;
static OcL2Loop g_loop;
static OtkOracle g_oracle;
static double g_soi[SOI_KEEP];

static const OtkTraceColumn COLS[] = {
    { "t_s", OTK_COL_REAL, 3 },
    { "start", OTK_COL_INT, 0 },
    { "target_rpm", OTK_COL_REAL, 1 },
    { "hoist_demand_pct", OTK_COL_REAL, 1 },
    { "hoist_load_bar", OTK_COL_REAL, 1 },
    { "angle_deg", OTK_COL_REAL, 3 },
    { "plant_rpm", OTK_COL_REAL, 2 },
    { "fuel_pct", OTK_COL_REAL, 2 },
    { "load_nm", OTK_COL_REAL, 1 },
    { "ecu_sync", OTK_COL_TEXT, 0 },
    { "ecu_rpm", OTK_COL_REAL, 2 },
    { "ecu_state", OTK_COL_TEXT, 0 },
    { "ecu_target_rpm", OTK_COL_REAL, 1 },
    { "ecu_fuel_pct", OTK_COL_REAL, 2 },
    { "ecu_tripped", OTK_COL_INT, 0 },
    { "sync_losses", OTK_COL_UINT, 0 },
    { "injections", OTK_COL_UINT, 0 },
    { "misplaced", OTK_COL_UINT, 0 },
    { "misfires", OTK_COL_UINT, 0 },
    { "soi_err_deg", OTK_COL_REAL, 4 },
    { "width_us", OTK_COL_REAL, 1 },
    { "pump_cmd_pct", OTK_COL_REAL, 1 },
    { "mc_state", OTK_COL_TEXT, 0 },
    { "mc_target_rpm", OTK_COL_REAL, 1 },
};

static const char *sync_name(EcuSync s) {
    static const char *const names[] = { "NONE", "SEEKING", "CRANK", "FULL" };
    return ((unsigned)s < 4U) ? names[s] : "?";
}

static const char *gov_name(EcuGovState s) {
    static const char *const names[] = { "STOPPED", "CRANKING", "RUNNING" };
    return ((unsigned)s < 3U) ? names[s] : "?";
}

static void trace_row(OtkTrace *t, const OcL2Loop *l) {
    const OcL2Plant *p = &l->plant;
    otk_trace_real(t, oc_l2_loop_time_s(l));
    otk_trace_int(t, l->sig.start ? 1 : 0);
    otk_trace_real(t, l->sig.target_rpm);
    otk_trace_real(t, l->sig.hoist_demand_pct);
    otk_trace_real(t, l->sig.hoist_load_bar);
    otk_trace_real(t, oc_l2_acc_deg(p->acc));
    otk_trace_real(t, p->plant.rpm);
    otk_trace_real(t, p->plant.fuel_pct);
    otk_trace_real(t, l->load_torque_nm);
    otk_trace_text(t, sync_name(l->wheel.st.sync));
    otk_trace_real(t, (double)l->wheel.st.rpm);
    otk_trace_text(t, gov_name(l->ecu.state));
    otk_trace_real(t, (double)l->ecu.target_rpm);
    otk_trace_real(t, (double)l->ecu.fuel_pct);
    otk_trace_int(t, l->ecu.overspeed_tripped ? 1 : 0);
    otk_trace_uint(t, l->wheel.st.sync_losses);
    otk_trace_uint(t, p->injections);
    otk_trace_uint(t, p->misplaced);
    otk_trace_uint(t, p->misfires);
    if (l->last.valid) {
        otk_trace_real(t, l->last.soi_err_deg);
        otk_trace_real(t, l->last.width_us);
    } else {
        otk_trace_empty(t);
        otk_trace_empty(t);
    }
    otk_trace_real(t, l->pump_cmd_pct);
    if (l->external_mc) { /* another process: its state is on the bus, not here */
        otk_trace_empty(t);
        otk_trace_empty(t);
    } else {
        otk_trace_text(t, mc_state_name(l->mc.state));
        otk_trace_real(t, (double)l->mc.target_rpm);
    }
    (void)otk_trace_end_row(t);
}

static int cmp_double(const void *a, const void *b) {
    const double x = *(const double *)a;
    const double y = *(const double *)b;
    return (x > y) - (x < y);
}

static void budget_row(FILE *fp, const char *q, const char *declared, double measured, const char *unit,
                       double limit) {
    fprintf(fp, "%s,%s,%.6f,%s,", q, declared, measured, unit);
    if (limit >= 0.0) {
        fprintf(fp, "%s", measured <= limit ? "yes" : "no");
    }
    fprintf(fp, "\n");
}

/* The jitter budget of decision 14: start of injection and width, declared and measured. */
static bool write_jitter(const char *path, const char *scenario, const OcL2Loop *l) {
    FILE *fp = fopen(path, "w");
    if (fp == NULL) {
        return false;
    }
    const size_t n = l->soi_n;
    for (size_t i = 0; i < n; i++) {
        g_soi[i] = fabs(g_soi[i]);
    }
    qsort(g_soi, n, sizeof(g_soi[0]), cmp_double);
    const double p50 = n ? g_soi[(n - 1U) / 2U] : 0.0;
    const double p99 = n ? g_soi[(size_t)ceil(0.99 * (double)n) - 1U] : 0.0;
    const double max = n ? g_soi[n - 1U] : 0.0;
    fprintf(fp, "# oc-l2-jitter 1; source=open-crank-l2-run; scenario=%s; hsi_bias_ppm=%.0f; delay_steps=%u\n",
            scenario, l->cfg->hsi_bias * 1e6, (unsigned)l->cfg->capture_delay_steps);
    fprintf(fp, "quantity,declared,measured,unit,within\n");
    fprintf(fp, "injections,,%zu,count,\n", n);
    budget_row(fp, "soi_err_p50_deg", "", p50, "deg", -1.0);
    budget_row(fp, "soi_err_p99_deg", "0.1", p99, "deg", 0.1);
    budget_row(fp, "soi_err_max_deg", "0.5", max, "deg", 0.5);
    budget_row(fp, "width_err_max_us", "", l->width_err_max_us, "us", -1.0);
    budget_row(fp, "width_err_max_rel", "", l->width_rel_err_max, "", -1.0);
    budget_row(fp, "width_err_over_0.3pct_us", "1", l->width_measured ? l->width_excess_max_us : 0.0, "us", 1.0);
    return fclose(fp) == 0;
}

static void usage(void) {
    fprintf(stderr, "usage: open-crank-l2-run <scenario.csv> [--machine <name>] [--trace <out.csv>] [--criteria <file>] "
                    "[--verdicts <out.csv>] [--jitter <out.csv>] [--can <iface>] [--quiet]\n"
                    "  --machine  default single. Level 2 runs engine A, d936la6, with its Level 2 numbers; a\n"
                    "             second engine runs as Level 1 does (v0.9, e.g. crane). A machine with more\n"
                    "             engines, or whose engine A has no level2 section, is refused\n"
                    "  --can      the machine controller is another process on this CAN interface (Linux)\n");
}

/* Level 2 runs engine A on the reference harness: it must have Level 2 numbers, and they must be the ones
 * the in-memory Level 2 loop uses. Since v0.9 a second engine runs beside it as Level 1 runs it (the
 * harness has one engine). 0 if it may run (its configuration in @p cfg), else prints why and returns 2. */
static int level2_machine_ok(const char *name, OcL2LoopConfig *cfg, EcuParams *ecu) {
    const OcBenchConfig *m = oc_bench_machine(name);
    if (m == NULL) {
        fprintf(stderr, "open-crank-l2-run: no machine '%s' (known: %s)\n", name, oc_bench_machine_names());
        return 2;
    }
    if (m->vessel != NULL) {
        fprintf(stderr, "open-crank-l2-run: machine '%s': its engine %s has no level2 section (Level 1 only, v0.6)\n",
                name, m->vessel->plant->name);
        return 2;
    }
    if (m->engines[0].level2 == NULL) {
        fprintf(stderr, "open-crank-l2-run: machine '%s': engine A, %s, has no level2 section (SIL only)\n", name,
                m->engines[0].plant->name);
        return 2;
    }
    if (m->n_engines > 2U) {
        fprintf(stderr, "open-crank-l2-run: machine '%s' has %u engines; Level 2 runs engine A and at most one more "
                        "(the harness has one engine)\n",
                name, (unsigned)m->n_engines);
        return 2;
    }
    if (!oc_l2_loop_config_machine(cfg, ecu, m)) {
        fprintf(stderr, "open-crank-l2-run: machine '%s': Level 2's loop is d936la6's, with a pump\n", name);
        return 2;
    }
    return 0;
}

int main(int argc, char **argv) {
    const char *scenario_path = NULL;
    const char *trace_path = NULL;
    const char *criteria_path = NULL;
    const char *verdicts_path = NULL;
    const char *jitter_path = NULL;
    const char *can_if = NULL;
    int quiet = 0;
    static OcL2LoopConfig cfg;
    static EcuParams ecu_params;
    cfg = OC_L2_LOOP_D936LA6;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--machine") == 0 && i + 1 < argc) {
            const int rc = level2_machine_ok(argv[++i], &cfg, &ecu_params);
            if (rc != 0) {
                return rc;
            }
        } else if (strcmp(argv[i], "--trace") == 0 && i + 1 < argc) {
            trace_path = argv[++i];
        } else if (strcmp(argv[i], "--criteria") == 0 && i + 1 < argc) {
            criteria_path = argv[++i];
        } else if (strcmp(argv[i], "--verdicts") == 0 && i + 1 < argc) {
            verdicts_path = argv[++i];
        } else if (strcmp(argv[i], "--jitter") == 0 && i + 1 < argc) {
            jitter_path = argv[++i];
        } else if (strcmp(argv[i], "--can") == 0 && i + 1 < argc) {
            can_if = argv[++i];
        } else if (strcmp(argv[i], "--quiet") == 0) {
            quiet = 1;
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
#ifndef OC_HAVE_SOCKETCAN
    if (can_if != NULL) {
        fprintf(stderr, "open-crank-l2-run: --can needs Linux SocketCAN; this build has none\n");
        return EXIT_ERROR;
    }
#endif
    char err[600];
    if (!oc_scenario_load(scenario_path, &g_scenario, err, sizeof(err))) {
        fprintf(stderr, "open-crank-l2-run: %s: %s\n", scenario_path, err);
        return EXIT_ERROR;
    }
    if (!g_scenario.has_end) {
        fprintf(stderr, "open-crank-l2-run: %s has no `end` event\n", scenario_path);
        return EXIT_ERROR;
    }
    char default_criteria[600];
    if (criteria_path == NULL) {
        const size_t n = strlen(scenario_path);
        if (n > 4U && strcmp(scenario_path + n - 4U, ".csv") == 0) {
            (void)snprintf(default_criteria, sizeof(default_criteria), "%.*s.accept.csv", (int)(n - 4U),
                           scenario_path);
            FILE *probe = fopen(default_criteria, "r");
            if (probe != NULL) {
                fclose(probe);
                criteria_path = default_criteria;
            }
        }
    }

    oc_l2_loop_init_modes(&g_loop, &cfg, &g_scenario, false, can_if != NULL);
    oc_l2_loop_keep_errors(&g_loop, g_soi, SOI_KEEP);

    OtkOracleTable table;
    static OcL2Accept accept;
    oc_l2_accept_init(&table, &accept, g_loop.cfg->ecu->source_address, g_loop.cfg->mc->source_address);
    if (criteria_path != NULL &&
        !otk_oracle_load(&g_oracle, criteria_path, &table, &g_scenario, &OC_SIGNAL_TABLE,
                         otk_ns_from_ms(1U), err, sizeof(err))) {
        fprintf(stderr, "open-crank-l2-run: %s: %s\n", criteria_path, err);
        return EXIT_ERROR;
    }

    FILE *trace = NULL;
    OtkTrace tr;
    if (trace_path != NULL) {
        trace = fopen(trace_path, "w");
        if (trace == NULL || !otk_trace_init(&tr, trace, COLS, sizeof(COLS) / sizeof(COLS[0]))) {
            fprintf(stderr, "open-crank-l2-run: cannot write %s\n", trace_path);
            return EXIT_ERROR;
        }
    }

#ifdef OC_HAVE_SOCKETCAN
    OtkSocketCan sock;
    if (can_if != NULL && !otk_socketcan_open(&sock, can_if)) {
        perror("open-crank-l2-run: cannot open the CAN interface");
        return EXIT_ERROR;
    }
    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(10U));
    uint32_t send_failed = 0U;
#endif
    if (!quiet) {
        printf("open-crank-l2-run: %s, %s, until %.1f s%s%s%s%s\n", scenario_path, g_loop.cfg->plant->name,
               otk_ns_to_s(g_scenario.end), criteria_path ? ", criteria " : "", criteria_path ? criteria_path : "",
               can_if ? ", the controller on " : "", can_if ? can_if : "");
        fflush(stdout);
    }
    for (;;) {
#ifdef OC_HAVE_SOCKETCAN
        if (can_if != NULL && (g_loop.t_ms % 10U) == 0U) {
            if (g_loop.t_ms != 0U) {
                otk_pacer_wait(&pacer); /* ten steps a tick; the bus is touched only here */
            }
            OtkCanFrame in;
            while (otk_socketcan_recv(&sock, &in) > 0) {
                if (criteria_path != NULL) {
                    otk_oracle_frame(&g_oracle, &in, otk_ns_from_ms(g_loop.t_ms));
                }
                oc_l2_loop_rx(&g_loop, &in);
            }
        }
#endif
        if (criteria_path != NULL) {
            OtkCanFrame obs[8];
            const size_t n = oc_l2_observation_frames(&g_loop, obs, 8U);
            for (size_t i = 0; i < n; i++) {
                otk_oracle_frame(&g_oracle, &obs[i], otk_ns_from_ms(g_loop.t_ms));
            }
            otk_oracle_step(&g_oracle, otk_ns_from_ms(g_loop.t_ms));
        }
        if (oc_l2_loop_done(&g_loop)) {
            break;
        }
        OtkCanFrame tx[OC_L2_MONITOR];
        const size_t n_tx = oc_l2_loop_step(&g_loop, tx, OC_L2_MONITOR);
        if (criteria_path != NULL) {
            for (size_t i = 0; i < n_tx; i++) {
                otk_oracle_frame(&g_oracle, &tx[i], otk_ns_from_ms(g_loop.t_ms));
            }
            OtkCanFrame mon[OC_L2_MONITOR]; /* the controller's frames that stayed inside the loop */
            const size_t n_mon = oc_l2_loop_monitor(&g_loop, mon, OC_L2_MONITOR);
            for (size_t i = 0; i < n_mon; i++) {
                otk_oracle_frame(&g_oracle, &mon[i], otk_ns_from_ms(g_loop.t_ms));
            }
        }
#ifdef OC_HAVE_SOCKETCAN
        for (size_t i = 0; can_if != NULL && i < n_tx; i++) {
            if (!otk_socketcan_send(&sock, &tx[i])) {
                send_failed++; /* F-95: a full transmit queue loses the frame silently */
            }
        }
#endif
        if (trace != NULL && (g_loop.t_ms % 10U) == 0U) {
            trace_row(&tr, &g_loop);
        }
        if (!quiet && (g_loop.t_ms % 1000U) == 0U) {
            printf("[%6.2fs] rpm %7.1f | ECU %-7s %7.1f rpm %-8s fuel %5.1f %% | inj %u misplaced %u | MC %s\n",
                   oc_l2_loop_time_s(&g_loop), g_loop.plant.plant.rpm, sync_name(g_loop.wheel.st.sync),
                   (double)g_loop.wheel.st.rpm, gov_name(g_loop.ecu.state), (double)g_loop.ecu.fuel_pct,
                   (unsigned)g_loop.plant.injections, (unsigned)g_loop.plant.misplaced,
                   g_loop.external_mc ? "external" : mc_state_name(g_loop.mc.state));
            fflush(stdout);
        }
    }
#ifdef OC_HAVE_SOCKETCAN
    if (can_if != NULL) {
        otk_socketcan_close(&sock);
        if (g_loop.mc_frames == 0U) {
            fprintf(stderr, "open-crank-l2-run: no frames from the controller (0x%02X) on %s; is open-crank-mc "
                            "running on it? No verdict\n",
                    (unsigned)g_loop.cfg->mc->source_address, can_if);
            return EXIT_ERROR;
        }
        if (send_failed != 0U) {
            fprintf(stderr, "open-crank-l2-run: %u frames could not be sent on %s (its transmit queue); no verdict\n",
                    (unsigned)send_failed, can_if);
            return EXIT_ERROR;
        }
        printf("open-crank-l2-run: %u frames from the controller 0x%02X on %s, %u late steps (max %.2f ms late)\n",
               (unsigned)g_loop.mc_frames, (unsigned)g_loop.cfg->mc->source_address, can_if,
               (unsigned)pacer.overruns, (double)pacer.max_late / 1e6);
    }
#endif

    if (trace != NULL && (fclose(trace) != 0 || !otk_trace_ok(&tr))) {
        fprintf(stderr, "open-crank-l2-run: trace: %s\n", otk_trace_error(&tr));
        return EXIT_ERROR;
    }
    if (g_loop.captures_lost != 0U || g_loop.plant.late_captures != 0U) {
        fprintf(stderr, "open-crank-l2-run: %u captures lost in flight, %u late: the run is broken\n",
                (unsigned)g_loop.captures_lost, (unsigned)g_loop.plant.late_captures);
        return EXIT_ERROR;
    }
    if (jitter_path != NULL && !write_jitter(jitter_path, scenario_path, &g_loop)) {
        fprintf(stderr, "open-crank-l2-run: cannot write %s\n", jitter_path);
        return EXIT_ERROR;
    }
    printf("open-crank-l2-run: %.1f s, %u injections, %u misplaced, %u sync losses, first injection after %.2f rev\n",
           oc_l2_loop_time_s(&g_loop), (unsigned)g_loop.plant.injections, (unsigned)g_loop.plant.misplaced,
           (unsigned)g_loop.wheel.st.sync_losses, g_loop.first_injection_rev);
    if (criteria_path == NULL) {
        return EXIT_PASS;
    }
    const bool pass = otk_oracle_report(&g_oracle, stdout);
    if (verdicts_path != NULL) {
        FILE *vf = fopen(verdicts_path, "w");
        const bool written = vf != NULL && otk_oracle_write_verdicts(&g_oracle, vf);
        if (vf == NULL || fclose(vf) != 0 || !written) {
            fprintf(stderr, "open-crank-l2-run: cannot write %s\n", verdicts_path);
            return EXIT_ERROR;
        }
    }
    const size_t total = otk_oracle_count(&g_oracle);
#ifdef OC_HAVE_SOCKETCAN
    if (can_if != NULL && pacer.overruns > 0U) {
        printf("open-crank-l2-run: INVALID: %u late steps; the timing of this run cannot be trusted\n",
               (unsigned)pacer.overruns);
        return EXIT_INVALID;
    }
#endif
    if (pass) {
        printf("open-crank-l2-run: PASS (%zu of %zu criteria)\n", total, total);
        return EXIT_PASS;
    }
    printf("open-crank-l2-run: FAIL (%zu of %zu criteria failed)\n", otk_oracle_failures(&g_oracle), total);
    return EXIT_FAIL;
}
