/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file bench.c
 * @brief The simulated machine as seen from the CAN bus. See bench.h.
 */

#include <opencrank/runtime/bench.h>

#include <math.h>
#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/runtime/crane_bus.h>
#include <opencrank/loads/propeller.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>

/* Bench test frame, from the bench (0xFC), PGN 0xFF2D, sent every step while
 * test.dut_hang is 1. Only a hang-test build of the board firmware reacts to
 * it (platforms/stm32g4/demo/main.c, OC_WDG_HANG_TEST): it stops kicking its
 * watchdog. Every other device under test ignores it. */
#define OC_TEST_HANG_ID 0x18FF2DFCUL

/* Each engine's link seed: engine A's is OC_BENCH_LINK_ENGINE_SEED, engine B's 3
 * (v0.5), engines C and D's 4 and 5 (v0.7). One seed per link, so that a fault
 * on one link draws its own random numbers. */
static const uint32_t ENGINE_LINK_SEED[OC_BENCH_MAX_ENGINES] = { OC_BENCH_LINK_ENGINE_SEED, 3U, 4U, 5U };

_Static_assert(OC_BENCH_MAX_ENGINES == OC_SIG_MAX_ENGINES, "one set of signals per engine");

void oc_bench_init(OcBench *b, const OcBenchConfig *cfg) {
    memset(b, 0, sizeof(*b));
    b->cfg = cfg;
    if (cfg->vessel != NULL) {
        b->n_engines = 1U; /* the vessel's one engine, a two-stroke */
        oc_engine_init_two_stroke(&b->engine[0], cfg->vessel);
    } else {
        b->n_engines = (cfg->n_engines > OC_BENCH_MAX_ENGINES) ? OC_BENCH_MAX_ENGINES : cfg->n_engines;
        for (size_t i = 0U; i < b->n_engines; i++) {
            oc_engine_init_four_stroke(&b->engine[i], &cfg->engines[i], i, cfg);
        }
    }
    /* The machine's loads, in the order they have always been stepped: the
     * pump, then each engine's propeller; the electrical plant (v0.7). */
    if (cfg->pump != NULL) {
        size_t pump_engine = 0U;
        for (size_t i = 0U; i < b->n_engines; i++) {
            if (b->engine[i].drives_pump) {
                pump_engine = i;
                break;
            }
        }
        if (cfg->crane != NULL && cfg->crane_external) {
            /* v1.1: its hydraulics here, its mechanics a peer's (oc_bench_attach_external()) */
            oc_load_init_external(&b->loads[b->n_loads++], cfg->crane, cfg->pump, pump_engine);
        } else if (cfg->crane != NULL) {
            oc_load_init_crane(&b->loads[b->n_loads++], cfg->crane, cfg->pump, pump_engine); /* v0.9: its pump */
        } else {
            oc_load_init_pump(&b->loads[b->n_loads++], cfg->pump, pump_engine);
        }
    }
    for (size_t i = 0U; i < b->n_engines; i++) {
        if (b->engine[i].propeller != NULL) {
            oc_load_init_propeller(&b->loads[b->n_loads++], b->engine[i].propeller, i);
        }
    }
    if (cfg->elec != NULL) {
        oc_load_init_elec(&b->loads[b->n_loads++], cfg->elec);
    }
    if (cfg->elec != NULL && cfg->switchboard != NULL) {
        oc_switchboard_init(&b->switchboard, cfg->switchboard);
    }
    otk_link_init(&b->mc_link, OTK_CAN_QUEUE_MAX, OC_BENCH_LINK_MC_SEED);
    for (size_t i = 0U; i < b->n_engines; i++) {
        otk_link_init(&b->engine[i].link, OTK_CAN_QUEUE_MAX, ENGINE_LINK_SEED[i]);
    }
}

static void apply_signal(void *ctx, OtkSignalId signal, double value) {
    oc_signals_set((OcSignals *)ctx, (OcSignalId)signal, value);
}

void oc_bench_set_scenario(OcBench *b, const OcScenario *s) {
    otk_player_init(&b->player, s, apply_signal, &b->sig);
}

const char *oc_bench_cab_check(const OcBenchConfig *cfg, uint8_t cab) {
    if (cfg->crane == NULL) {
        return "--cab is for a machine with a crane (crane, crane_mj)";
    }
    if (cab == OC_ADDR_BENCH) {
        return "the cab cannot be at the bench's address, 0xFC";
    }
    for (size_t i = 0U; i < cfg->n_engines; i++) {
        if (cab == cfg->engines[i].address) {
            return "the cab cannot be at an engine's address";
        }
    }
    return NULL;
}

void oc_bench_set_cab(OcBench *b) {
    b->cab = true;
}

void oc_bench_set_frame_log(OcBench *b, OtkFrameLog *log) {
    b->frames = log;
    b->mc_in_flight_n = 0U;
}

static void log_row(const OcBench *b, OtkNs t, OtkNs t_bus, OtkFrameDir dir, const char *link,
                    const OtkCanFrame *f, OtkFrameFault fault) {
    if (b->frames != NULL) {
        const OtkFrameRow row = { t, t_bus, dir, link, f, fault };
        (void)otk_framelog_frame(b->frames, &row); /* an error is sticky: the runner reports it */
    }
}

/* The bus time of a frame leaving the mc link: same-id frames never overtake
 * each other, so the first entry with its push time and identifier is it. */
static OtkNs take_in_flight(OcBench *b, OtkNs pushed, uint32_t id) {
    for (size_t i = 0U; i < b->mc_in_flight_n; i++) {
        if (b->mc_in_flight[i].pushed == pushed && b->mc_in_flight[i].id == id) {
            const OtkNs t_bus = b->mc_in_flight[i].t_bus;
            memmove(&b->mc_in_flight[i], &b->mc_in_flight[i + 1U],
                    (b->mc_in_flight_n - i - 1U) * sizeof(b->mc_in_flight[0]));
            b->mc_in_flight_n--;
            return t_bus;
        }
    }
    return OTK_FRAMELOG_NO_TIME;
}

bool oc_bench_scenario_done(const OcBench *b) {
    return otk_player_done(&b->player, otk_ns_from_ms(b->t_ms));
}

/* The signals the engines see: sig, and with a switchboard the sets' panels on top (v0.7 step 4). */
static const OcSignals *engine_signals(const OcBench *b) {
    return (b->switchboard.cfg != NULL) ? &b->engine_sig : &b->sig;
}

static void refresh_engine_signals(OcBench *b) {
    if (b->switchboard.cfg != NULL) {
        b->engine_sig = b->sig;
        oc_switchboard_panel_apply(&b->switchboard, b->n_engines, &b->engine_sig);
    }
}

/* Each set's panel, once per step: a held start ends when the engine runs or after its ECU's longest crank. */
static void panel_step(OcBench *b) {
    if (b->switchboard.cfg != NULL) {
        double rpm[OC_BENCH_MAX_ENGINES] = { 0.0 };
        double running[OC_BENCH_MAX_ENGINES] = { 0.0 };
        uint32_t limit[OC_BENCH_MAX_ENGINES] = { 0U };
        for (size_t i = 0U; i < b->n_engines; i++) {
            const EngineEcuParams *ecu = &b->engine[i].four.ecu_params; /* a switchboard's sets are four-strokes */
            rpm[i] = oc_engine_rpm(&b->engine[i]);
            running[i] = ecu->running_rpm;
            limit[i] = (uint32_t)(ecu->max_crank_s * 1000.0);
        }
        oc_switchboard_panel_step(&b->switchboard, b->n_engines, rpm, running, limit, b->cfg->step_ms);
        refresh_engine_signals(b);
    }
}

static void apply_due_events(OcBench *b) {
    otk_player_advance(&b->player, otk_ns_from_ms(b->t_ms));
    refresh_engine_signals(b);
    otk_link_set_faults(&b->mc_link, &b->sig.link_mc);
    for (size_t i = 0U; i < b->n_engines; i++) {
        otk_link_set_faults(&b->engine[i].link, (i == 0U) ? &b->sig.link_engine : &b->sig.engine[i].link);
    }
    if (b->switchboard.cfg != NULL) {
        otk_link_set_faults(&b->switchboard.link, &b->sig.link_switchboard);
    }
}

uint32_t oc_bench_link_overflows(const OcBench *b) {
    uint32_t n = b->mc_link.overflows;
    for (size_t i = 0U; i < b->n_engines; i++) {
        n += b->engine[i].link.overflows;
    }
    if (b->switchboard.cfg != NULL) {
        n += b->switchboard.link.overflows;
    }
    return n;
}

const char *oc_bench_name(const OcBench *b) {
    return oc_engine_name(&b->engine[0]);
}

OcEngineKind oc_bench_machine_kind(const OcBenchConfig *cfg) {
    return (cfg->vessel != NULL) ? OC_ENGINE_TWO_STROKE : OC_ENGINE_FOUR_STROKE;
}

double oc_bench_time_s(const OcBench *b) {
    return (double)b->t_ms / 1000.0;
}

uint8_t oc_bench_engine_address(const OcBench *b, size_t i) {
    if (i >= b->n_engines) {
        return J1939_ADDR_NULL;
    }
    return oc_engine_address(&b->engine[i]);
}

/* Network management (J1939-81) every engine hears but @p from, whoever sent it. */
static void hear(OcBench *b, const J1939Frame *f, const OcEngine *from) {
    for (size_t i = 0U; i < b->n_engines; i++) {
        if (&b->engine[i] != from) {
            oc_engine_hear(&b->engine[i], f);
        }
    }
}

/* The electrical plant behind the load port, or NULL. */
static OcLoad *elec_load(OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (b->loads[k].kind == OC_LOAD_ELEC) {
            return &b->loads[k];
        }
    }
    return NULL;
}

/* OC_CRANE_VALVES (v0.9): the spool commands, each 0 if not available. */
static bool crane_valves_rx(OcBench *b, const J1939Frame *f) {
    OcCraneValves v;
    if (!oc_decode_crane_valves(f, &v)) {
        return false;
    }
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        b->crane_spool_pct[i] = v.valid[i] ? (double)v.spool_pct[i] : 0.0;
    }
    b->crane_valves_seen = true;
    b->crane_valves_ms = b->t_ms;
    return true;
}

/* The crane's levers and sensors (v0.9), as the bench sends them. */
static size_t crane_transmit(const OcBench *b, J1939Frame *tx, OcBenchTxInfo *txi, size_t n, size_t cap,
                             const OcBenchTxInfo *direct);

/* A frame from the device under test, as the machine receives it. */
static void apply_rx(OcBench *b, const J1939Frame *f) {
    /* An engine's order (TSC1, OC_ME_TELEGRAPH) is read by the engines only. */
    bool order = false;
    for (size_t i = 0U; i < b->n_engines; i++) {
        if (oc_engine_rx(&b->engine[i], engine_signals(b), f, &b->rx_frames)) {
            order = true;
        }
    }
    OcPumpCmd pump;
    if (order) {
        /* taken, or refused, by the engines */
    } else if (b->switchboard.cfg != NULL && oc_switchboard_rx(&b->switchboard, elec_load(b), b->n_engines, f)) {
        refresh_engine_signals(b); /* the PMS's order to the switchboard, taken or refused; a set order acts now */
    } else if (b->cfg->pump != NULL && oc_decode_pump_cmd(f, &pump)) {
        b->pump_cmd_pct = pump.displacement_valid ? (double)pump.displacement_pct : 0.0;
        b->pump_cmd_seen = true;
        b->pump_cmd_ms = b->t_ms;
        b->rx_frames++;
    } else if (b->cfg->crane != NULL && crane_valves_rx(b, f)) {
        b->rx_frames++; /* the crane's spools (v0.9) */
    } else {
        hear(b, f, NULL); /* J1939-81 from the device under test, or not for the machine */
    }
}

/* Applies the frames of the mc link that are due now. */
static void deliver_mc(OcBench *b) {
    const OtkNs now = otk_ns_from_ms(b->t_ms);
    OtkCanFrame o;
    OtkLinkInfo info;
    J1939Frame f;
    while (otk_link_pop_ex(&b->mc_link, now, &o, &info)) {
        if (b->frames != NULL) {
            const OtkNs t_bus = take_in_flight(b, info.pushed, o.id);
            log_row(b, now, t_bus, OTK_FRAME_FROM_DUT, "mc", &o, otk_frame_fault_from_link(&info));
        }
        if (info.lost != OTK_LINK_LOST_NONE) {
            continue; /* due while the bus is off: lost, counted by the link */
        }
        if (oc_frame_from_otk(&o, &f)) {
            apply_rx(b, &f);
        }
    }
}

void oc_bench_rx(OcBench *b, const J1939Frame *f) {
    oc_bench_rx_at(b, f, OTK_FRAMELOG_NO_TIME);
}

void oc_bench_rx_at(OcBench *b, const J1939Frame *f, OtkNs t_bus) {
    const OtkNs now = otk_ns_from_ms(b->t_ms);
    OtkCanFrame o;
    oc_frame_to_otk(f, &o);
    if (b->sig.fault_mc_tx_lost) {
        b->rx_dropped++;
        /* fault.mc_tx_lost is the bench's own drop, before any link */
        log_row(b, now, t_bus, OTK_FRAME_FROM_DUT, NULL, &o, OTK_FRAME_DROP);
        return;
    }
    OtkLinkInfo info;
    if (otk_link_push_ex(&b->mc_link, &o, now, &info)) {
        if (b->frames != NULL && b->mc_in_flight_n < OTK_CAN_QUEUE_MAX) {
            const OcBenchInFlight in = { now, o.id, t_bus };
            b->mc_in_flight[b->mc_in_flight_n++] = in;
        }
    } else {
        log_row(b, now, t_bus, OTK_FRAME_FROM_DUT, "mc", &o, otk_frame_fault_from_link(&info)); /* counted by the link */
    }
    deliver_mc(b);
}

static bool due(uint32_t t_ms, uint32_t period_ms) {
    return period_ms != 0U && (t_ms % period_ms) == 0U;
}

static size_t push(J1939Frame *tx, OcBenchTxInfo *info, size_t n, size_t cap, const J1939Frame *f,
                   const OcBenchTxInfo *what) {
    if (n < cap) {
        tx[n] = *f;
        if (info != NULL) {
            info[n] = *what;
        }
        return n + 1U;
    }
    return n;
}

static size_t transmit(OcBench *b, J1939Frame *tx, OcBenchTxInfo *txi, size_t cap) {
    const OcBenchConfig *cfg = b->cfg;
    const uint32_t t = b->t_ms;
    size_t n = 0U;
    J1939Frame f;

    for (size_t i = 0U; i < b->n_engines; i++) {
        oc_engine_transmit(&b->engine[i], engine_signals(b), t, b->frames);
    }

    /* What each engine's link delivers now: with no fault, the frames just sent.
     * Every other engine hears the network management among them. */
    for (size_t i = 0U; i < b->n_engines; i++) {
        OcEngine *e = &b->engine[i];
        OtkCanFrame o;
        OtkLinkInfo info;
        while (otk_link_pop_ex(&e->link, otk_ns_from_ms(t), &o, &info)) {
            if (info.lost != OTK_LINK_LOST_NONE) {
                log_row(b, info.pushed, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, e->link_name, &o,
                        otk_frame_fault_from_link(&info));
                continue; /* due while the bus is off: lost, counted by the link */
            }
            if (oc_frame_from_otk(&o, &f)) {
                const OcBenchTxInfo what = { info.pushed, e->link_name, otk_frame_fault_from_link(&info) };
                n = push(tx, txi, n, cap, &f, &what);
                if (cfg->address_claiming) {
                    hear(b, &f, e);
                }
            }
        }
    }
    /* The switchboard (v0.7 step 3), through its own link. */
    if (b->switchboard.cfg != NULL) {
        OcSwitchboard *sb = &b->switchboard;
        oc_switchboard_transmit(sb, elec_load(b), b->n_engines, cfg->step_ms, &b->sig, t, b->frames);
        OtkCanFrame o;
        OtkLinkInfo info;
        while (otk_link_pop_ex(&sb->link, otk_ns_from_ms(t), &o, &info)) {
            if (info.lost != OTK_LINK_LOST_NONE) {
                log_row(b, info.pushed, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, "switchboard", &o,
                        otk_frame_fault_from_link(&info));
                continue; /* due while the bus is off: lost, counted by the link */
            }
            if (oc_frame_from_otk(&o, &f)) {
                const OcBenchTxInfo what = { info.pushed, "switchboard", otk_frame_fault_from_link(&info) };
                n = push(tx, txi, n, cap, &f, &what);
            }
        }
    }
    const OcBenchTxInfo direct = { otk_ns_from_ms(t), NULL, OTK_FRAME_OK }; /* no link */

    /* The operator panel, unless a cab is (v1.2). */
    if (!b->cab && due(t, cfg->operator_period_ms)) {
        const OcOperator op = {
            .target_speed_valid = b->sig.target_rpm > 0.0,
            .target_speed_rpm = (float)b->sig.target_rpm,
            .hoist_demand_valid = true,
            .hoist_demand_pct = (float)b->sig.hoist_demand_pct,
            .fault_reset_pressed = b->sig.fault_reset,
        };
        oc_encode_operator(&op, OC_ADDR_BENCH, &f);
        n = push(tx, txi, n, cap, &f, &direct);
    }

    if (cfg->crane != NULL) {
        n = crane_transmit(b, tx, txi, n, cap, &direct);
    }

    /* The vessel's bridge: its lever. */
    if (cfg->vessel != NULL && due(t, cfg->vessel->bridge_period_ms)) {
        const OcMeBridge lever = {
            .lever_valid = true,
            .lever_rpm = (float)b->sig.lever_rpm,
            .reset_pressed = b->sig.bridge_reset,
        };
        oc_encode_me_bridge(&lever, OC_ADDR_BENCH, &f);
        n = push(tx, txi, n, cap, &f, &direct);
    }

    /* Another node claims the controller's address (test.mc_address_claim), once. */
    if (b->sig.test_mc_address_claim && !b->test_claim_was_on) {
        j1939_encode_address_claimed(OC_BENCH_TEST_CLAIM_NAME, OC_BENCH_TEST_CLAIM_ADDRESS, &f);
        n = push(tx, txi, n, cap, &f, &direct);
    }
    b->test_claim_was_on = b->sig.test_mc_address_claim;

    /* The watchdog test frame (test.dut_hang). */
    if (b->sig.test_dut_hang) {
        f.id = OC_TEST_HANG_ID;
        f.dlc = 8U;
        for (size_t i = 0U; i < 8U; i++) {
            f.data[i] = 0xFFU;
        }
        n = push(tx, txi, n, cap, &f, &direct);
    }
    return n;
}

/* Each engine's load torque for this step, through the load port (load.h):
 * the hoist pump on the engine that drives it, answering the machine
 * controller's command (zero once it is stale), a propeller on its shaft,
 * the electrical plant on every engine; then fault.overrun_torque_nm driving
 * engine A. */
static void machine_loads(OcBench *b, double load[OC_BENCH_MAX_ENGINES]) {
    const OcBenchConfig *cfg = b->cfg;
    OcLoadView view;
    memset(&view, 0, sizeof(view));
    view.n_engines = b->n_engines;
    view.sig = &b->sig;
    for (size_t i = 0U; i < OC_BENCH_MAX_ENGINES; i++) {
        load[i] = 0.0;
        view.rpm[i] = (i < b->n_engines) ? oc_engine_rpm(&b->engine[i]) : 0.0;
    }
    if (cfg->pump != NULL) {
        const bool cmd_fresh = b->pump_cmd_seen && (uint32_t)(b->t_ms - b->pump_cmd_ms) <= cfg->pump_cmd_timeout_ms;
        b->pump_cmd_applied_pct = cmd_fresh ? b->pump_cmd_pct : 0.0;
    }
    double spool[CRANE_AXES] = { 0.0, 0.0, 0.0, 0.0 };
    if (cfg->crane != NULL && b->crane_valves_seen &&
        (uint32_t)(b->t_ms - b->crane_valves_ms) <= cfg->pump_cmd_timeout_ms) {
        for (size_t i = 0U; i < (size_t)CRANE_AXES; i++) {
            spool[i] = b->crane_spool_pct[i] / 100.0;
        }
    }
    for (size_t k = 0U; k < b->n_loads; k++) {
        oc_load_pump_command(&b->loads[k], b->pump_cmd_applied_pct);
        oc_load_crane_spools(&b->loads[k], spool);
        oc_load_step(&b->loads[k], &view, cfg->step_ms, load);
    }
    load[0] = load[0] - b->sig.fault_overrun_torque_nm;
    b->load_torque_nm = load[0];
}

const HydraulicPumpState *oc_bench_pump(const OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (b->loads[k].kind == OC_LOAD_PUMP) {
            return &b->loads[k].u.pump.state;
        }
        const OcLoadCrane *c = oc_load_crane(&b->loads[k]);
        if (c != NULL) {
            return &c->state.pump;
        }
    }
    return NULL;
}

static size_t crane_transmit(const OcBench *b, J1939Frame *tx, OcBenchTxInfo *txi, size_t n, size_t cap,
                             const OcBenchTxInfo *direct) {
    const OcBenchConfig *cfg = b->cfg;
    const OcLoadCrane *c = oc_bench_crane(b);
    J1939Frame f;
    size_t k = n;
    if (!b->cab && due(b->t_ms, cfg->operator_period_ms)) { /* the levers, unless a cab sends them (v1.2) */
        OcCraneLevers lv;
        for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
            lv.valid[i] = true;
            lv.lever_pct[i] = (float)b->sig.crane_lever[i];
        }
        oc_encode_crane_levers(&lv, OC_ADDR_BENCH, &f);
        k = push(tx, txi, k, cap, &f, direct);
    }
    if (c != NULL && due(b->t_ms, c->params->sensors_period_ms)) {
        oc_crane_sensors_of(c, &f);
        k = push(tx, txi, k, cap, &f, direct);
    }
    return k;
}

const OcLoadCrane *oc_bench_crane(const OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        const OcLoadCrane *c = oc_load_crane(&b->loads[k]);
        if (c != NULL) {
            return c;
        }
    }
    return NULL;
}

const OcLoadExternal *oc_bench_external(const OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (b->loads[k].kind == OC_LOAD_EXTERNAL) {
            return &b->loads[k].u.external;
        }
    }
    return NULL;
}

void oc_bench_attach_external(OcBench *b, OcExternalExchange exchange, void *ctx) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        oc_load_external_attach(&b->loads[k], exchange, ctx);
    }
}

bool oc_bench_external_failed(const OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (oc_load_external_failed(&b->loads[k])) {
            return true;
        }
    }
    return false;
}

const ElecState *oc_bench_elec(const OcBench *b) {
    for (size_t k = 0U; k < b->n_loads; k++) {
        if (b->loads[k].kind == OC_LOAD_ELEC) {
            return &b->loads[k].u.elec.state;
        }
    }
    return NULL;
}

const OcSwitchboard *oc_bench_switchboard(const OcBench *b) {
    return (b->switchboard.cfg != NULL) ? &b->switchboard : NULL;
}

size_t oc_bench_step(OcBench *b, J1939Frame *tx, size_t cap) {
    return oc_bench_step_ex(b, tx, NULL, cap);
}

size_t oc_bench_step_ex(OcBench *b, J1939Frame *tx, OcBenchTxInfo *info, size_t cap) {
    const OcBenchConfig *cfg = b->cfg;
    const double dt = (double)cfg->step_ms / 1000.0;

    /* 0. Scenario events due at the start of this step, then the controller's
     *    frames that the mc link delivers now (delayed ones). */
    apply_due_events(b);
    deliver_mc(b);

    /* 1. Each set's panel (machines with a switchboard), then each engine's
     *    control unit decides (fuel, starter or start air, blowers). */
    panel_step(b);
    for (size_t i = 0U; i < b->n_engines; i++) {
        oc_engine_control(&b->engine[i], engine_signals(b), cfg->step_ms);
    }

    /* 2. The machine's loads, at the speed of the engine each one turns. */
    double load[OC_BENCH_MAX_ENGINES];
    machine_loads(b, load);

    /* 3. Physics. */
    for (size_t i = 0U; i < b->n_engines; i++) {
        oc_engine_physics(&b->engine[i], load[i], dt);
    }

    /* 4. Time advances; the machine reports the new state. */
    b->t_ms += cfg->step_ms;
    return transmit(b, tx, info, cap);
}
