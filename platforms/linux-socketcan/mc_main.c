/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file mc_main.c
 * @brief open-crank-mc: the reference machine controller on a SocketCAN bus.
 *
 * Thin glue: every received frame goes to the portable controller core,
 * every 10 ms the core runs and its frames go out. The operator's target
 * speed and hoist lever arrive on the bus (OC_OPERATOR), like on a real
 * machine with a CAN joystick.
 *
 * Usage: open-crank-mc [interface] [--claim] [--crane] | [--propulsion | --pms]
 *   --claim       J1939-81 (v0.5): claim 0x27 and follow the engine by NAME, as
 *                 the two-engine machines (twin, mixed, ...) expect. Without it
 *                 the controller commands 0x00, as the machine single expects.
 *   --crane       the machine crane (v0.9): the crane's levers (OC_CRANE_LEVERS)
 *                 and sensors (OC_CRANE_SENSORS) instead of OC_OPERATOR's hoist
 *                 lever, its load moment limiter, and OC_CRANE_VALVES. The crane
 *                 claims its address too: give it with --claim.
 *   --propulsion  the reference propulsion controller (v0.6) instead, for the
 *                 machine vessel: it follows OC_ME_BRIDGE and sends OC_ME_TELEGRAPH.
 *   --pms         the reference power management system (v0.7) instead, for the
 *                 machine power: it reads the switchboard (OC_EP_STATUS, OC_EP_GEN)
 *                 and the sets' EEC1, and sends TSC1 to each set and OC_EP_BREAKER.
 */

#define _POSIX_C_SOURCE 200809L

#include <signal.h>
#include <stdio.h>
#include <string.h>

#include <opencrank/machine_ctrl.h>
#include <opencrank/pms_ctrl.h>
#include <opencrank/propulsion_ctrl.h>

#include <opencrank/can_otk.h>
#include <opentick/host/pacer.h>
#include <opentick/host/socketcan.h>

#define MC_PERIOD_MS 10U

static volatile sig_atomic_t g_running = 1;

static void handle_sigint(int sig) {
    (void)sig;
    g_running = 0;
}

/* The propulsion controller's loop (--propulsion, the machine vessel). */
static int run_propulsion(OtkSocketCan *sock, const char *ifname) {
    static PcCtx pc;
    pc_init(&pc, &PC_DEFAULT_PARAMS);
    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(MC_PERIOD_MS));
    printf("open-crank-mc: propulsion controller 0x%02X on %s (Ctrl+C to stop)\n",
           (unsigned)PC_DEFAULT_PARAMS.source_address, ifname);
    uint32_t now_ms = 0U;
    PcState last_state = pc.state;
    while (g_running) {
        OtkCanFrame in;
        while (otk_socketcan_recv(sock, &in) > 0) {
            J1939Frame f;
            if (oc_frame_from_otk(&in, &f)) {
                pc_handle_frame(&pc, &f, now_ms);
            }
        }
        J1939Frame out[2];
        const size_t n = pc_step(&pc, now_ms, out, sizeof(out) / sizeof(out[0]));
        for (size_t i = 0; i < n; i++) {
            OtkCanFrame o;
            oc_frame_to_otk(&out[i], &o);
            (void)otk_socketcan_send(sock, &o);
        }
        if (pc.state != last_state) {
            printf("\n[%7.2fs] state %d -> %d (fault %d)\n", (double)now_ms / 1000.0, (int)last_state, (int)pc.state,
                   (int)pc.fault);
            last_state = pc.state;
        }
        if (now_ms % 500U == 0U) {
            printf("\r[%7.2fs] lever %7.2f | order %7.2f | engine %7.2f rpm   ", (double)now_ms / 1000.0,
                   (double)pc.lever_rpm, (double)pc.order_rpm, (double)pc.status.speed_rpm);
            fflush(stdout);
        }
        now_ms += MC_PERIOD_MS;
        otk_pacer_wait(&pacer);
    }
    printf("\nopen-crank-mc: stopped (%u late periods)\n", (unsigned)pacer.overruns);
    otk_socketcan_close(sock);
    return 0;
}

/* The PMS's loop (--pms, the machine power). */
static int run_pms(OtkSocketCan *sock, const char *ifname) {
    static PmsCtx pms;
    pms_init(&pms, &PMS_DEFAULT_PARAMS);
    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(MC_PERIOD_MS));
    printf("open-crank-mc: power management system 0x%02X on %s (Ctrl+C to stop)\n",
           (unsigned)PMS_DEFAULT_PARAMS.source_address, ifname);
    uint32_t now_ms = 0U;
    while (g_running) {
        OtkCanFrame in;
        while (otk_socketcan_recv(sock, &in) > 0) {
            J1939Frame f;
            if (oc_frame_from_otk(&in, &f)) {
                pms_handle_frame(&pms, &f, now_ms);
            }
        }
        J1939Frame out[PMS_MAX_FRAMES];
        const size_t n = pms_step(&pms, now_ms, out, sizeof(out) / sizeof(out[0]));
        for (size_t i = 0; i < n; i++) {
            OtkCanFrame o;
            oc_frame_to_otk(&out[i], &o);
            (void)otk_socketcan_send(sock, &o);
        }
        if (now_ms % 1000U == 0U) {
            printf("[%7.2fs] bus %6.3f Hz | load %7.1f kW | sets", (double)now_ms / 1000.0, (double)pms.status.bus_hz,
                   (double)pms.status.load_kw);
            for (uint32_t i = 0U; i < PMS_DEFAULT_PARAMS.n_sets; i++) {
                printf(" %d", (int)pms.set[i].state);
            }
            printf(" | alarm %d\n", (int)pms.alarm);
            fflush(stdout);
        }
        now_ms += MC_PERIOD_MS;
        otk_pacer_wait(&pacer);
    }
    printf("open-crank-mc: stopped (%u late periods)\n", (unsigned)pacer.overruns);
    otk_socketcan_close(sock);
    return 0;
}

int main(int argc, char **argv) {
    const char *ifname = "vcan0";
    static McParams params;
    params = MC_DEFAULT_PARAMS;
    int propulsion = 0;
    int pms = 0;
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], "--claim") == 0) {
            params.address_claiming = true;
        } else if (strcmp(argv[i], "--crane") == 0) {
            params.crane = true;
        } else if (strcmp(argv[i], "--propulsion") == 0) {
            propulsion = 1;
        } else if (strcmp(argv[i], "--pms") == 0) {
            pms = 1;
        } else if (argv[i][0] == '-') {
            fprintf(stderr, "usage: open-crank-mc [interface] [--claim] [--crane] | [--propulsion | --pms]\n");
            return 2;
        } else {
            ifname = argv[i];
        }
    }
    signal(SIGINT, handle_sigint);
    signal(SIGTERM, handle_sigint);

    OtkSocketCan sock;
    if (!otk_socketcan_open(&sock, ifname)) {
        perror("open-crank-mc: cannot open CAN interface");
        return 1;
    }
    if (propulsion) {
        return run_propulsion(&sock, ifname);
    }
    if (pms) {
        return run_pms(&sock, ifname);
    }

    McCtx mc;
    mc_init(&mc, &params);
    OtkPacer pacer;
    otk_pacer_init(&pacer, otk_ns_from_ms(MC_PERIOD_MS));

    printf("open-crank-mc: machine controller 0x%02X on %s%s%s (Ctrl+C to stop)\n",
           (unsigned)params.source_address, ifname, params.address_claiming ? ", claiming its address" : "",
           params.crane ? ", crane" : "");

    uint32_t now_ms = 0U;
    McState last_state = mc.state;
    while (g_running) {
        OtkCanFrame in;
        while (otk_socketcan_recv(&sock, &in) > 0) {
            J1939Frame f;
            if (oc_frame_from_otk(&in, &f)) {
                mc_handle_frame(&mc, &f, now_ms);
            }
        }

        J1939Frame out[MC_STEP_MAX_FRAMES];
        const size_t n = mc_step(&mc, now_ms, out, sizeof(out) / sizeof(out[0]));
        for (size_t i = 0; i < n; i++) {
            OtkCanFrame o;
            oc_frame_to_otk(&out[i], &o);
            (void)otk_socketcan_send(&sock, &o);
        }

        if (mc.state != last_state) {
            printf("\n[%7.2fs] %s -> %s%s%s\n", (double)now_ms / 1000.0, mc_state_name(last_state),
                   mc_state_name(mc.state), (mc.state == MC_STATE_FAULT) ? ": " : "",
                   (mc.state == MC_STATE_FAULT) ? mc_fault_name(mc.fault) : "");
            last_state = mc.state;
        }
        if (now_ms % 500U == 0U) {
            printf("\r[%7.2fs] %-11s engine %7.1f rpm | target %6.1f | request %6.1f | pump %5.1f %%   ",
                   (double)now_ms / 1000.0, mc_state_name(mc.state), (double)mc.engine_rpm,
                   (double)mc.target_rpm, (double)mc.requested_rpm, (double)mc.pump_cmd_pct);
            fflush(stdout);
        }

        now_ms += MC_PERIOD_MS;
        otk_pacer_wait(&pacer);
    }

    printf("\nopen-crank-mc: stopped (%u late periods)\n", (unsigned)pacer.overruns);
    otk_socketcan_close(&sock);
    return 0;
}
