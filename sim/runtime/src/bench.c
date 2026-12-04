/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file bench.c
 * @brief The simulated machine as seen from the CAN bus. See bench.h.
 */

#include <opencrank/runtime/bench.h>

#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>

/* Bench test frame, from the bench (0xFC), PGN 0xFF2D, sent every step while
 * test.dut_hang is 1. Only a hang-test build of the board firmware reacts to
 * it (platforms/stm32g4/demo/main.c, OC_WDG_HANG_TEST): it stops kicking its
 * watchdog. Every other device under test ignores it. */
#define OC_TEST_HANG_ID 0x18FF2DFCUL

/* The engine's diagnostic trouble codes (fault.engine_dtc_*). */
#define DTC_SPN_OIL_PRESSURE 100U  /* SPN 100, engine oil pressure */
#define DTC_FMI_LOW_SEVERE 1U      /* FMI 1, below normal, most severe: red stop lamp */
#define DTC_SPN_COOLANT_TEMP 110U  /* SPN 110, engine coolant temperature */
#define DTC_FMI_HIGH_MODERATE 16U  /* FMI 16, above normal, moderately severe: amber lamp */

#define OC_BENCH_LINK_ENGINE2_SEED 3U /* engine B's link; engine A's is OC_BENCH_LINK_ENGINE_SEED */

/* The signals one engine answers to: engine A the unprefixed ones, engine B engine2.*. */
typedef struct {
    bool key_on;
    bool start;
    bool tx_lost;
    bool dtc_red;
    bool dtc_amber;
    bool ignores_tsc1;
} EngineSig;

static EngineSig engine_sig(const OcSignals *s, size_t i) {
    EngineSig e;
    if (i == 0U) {
        e = (EngineSig){ s->key_on, s->start, s->fault_engine_tx_lost, s->fault_engine_dtc_red,
                         s->fault_engine_dtc_amber, s->fault_ecu_ignores_tsc1 };
    } else {
        e = (EngineSig){ s->engine2_key_on, s->engine2_start, s->engine2_fault_engine_tx_lost,
                         s->engine2_fault_engine_dtc_red, s->engine2_fault_engine_dtc_amber, false };
    }
    return e;
}

void oc_bench_init(OcBench *b, const OcBenchConfig *cfg) {
    memset(b, 0, sizeof(*b));
    b->cfg = cfg;
    b->n_engines = (cfg->n_engines > OC_BENCH_MAX_ENGINES) ? OC_BENCH_MAX_ENGINES : cfg->n_engines;
    for (size_t i = 0U; i < b->n_engines; i++) {
        OcBenchEngineSim *e = &b->engine[i];
        e->cfg = &cfg->engines[i];
        e->ecu_params = *e->cfg->ecu;
        e->ecu_params.source_address = e->cfg->address;
        e->name = j1939_name_pack(&e->cfg->name);
        e->link_name = (i == 0U) ? "engine" : "engine2";
        plant_init(&e->plant, e->cfg->plant);
        engine_ecu_init(&e->ecu, &e->ecu_params);
    }
    if (cfg->pump != NULL) {
        hydraulic_pump_init(&b->pump, cfg->pump);
    }
    if (cfg->vessel != NULL) {
        oc_vessel_init(&b->vessel, cfg->vessel);
        otk_link_init(&b->vessel_link, OTK_CAN_QUEUE_MAX, OC_BENCH_LINK_ENGINE_SEED);
    }
    otk_link_init(&b->mc_link, OTK_CAN_QUEUE_MAX, OC_BENCH_LINK_MC_SEED);
    for (size_t i = 0U; i < b->n_engines; i++) {
        otk_link_init(&b->engine[i].link, OTK_CAN_QUEUE_MAX, (i == 0U) ? OC_BENCH_LINK_ENGINE_SEED : OC_BENCH_LINK_ENGINE2_SEED);
    }
}

static void apply_signal(void *ctx, OtkSignalId signal, double value) {
    oc_signals_set((OcSignals *)ctx, (OcSignalId)signal, value);
}

void oc_bench_set_scenario(OcBench *b, const OcScenario *s) {
    otk_player_init(&b->player, s, apply_signal, &b->sig);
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

static void apply_due_events(OcBench *b) {
    otk_player_advance(&b->player, otk_ns_from_ms(b->t_ms));
    otk_link_set_faults(&b->mc_link, &b->sig.link_mc);
    for (size_t i = 0U; i < b->n_engines; i++) {
        otk_link_set_faults(&b->engine[i].link, (i == 0U) ? &b->sig.link_engine : &b->sig.link_engine2);
    }
    if (b->cfg->vessel != NULL) {
        otk_link_set_faults(&b->vessel_link, &b->sig.link_engine);
    }
}

uint32_t oc_bench_link_overflows(const OcBench *b) {
    uint32_t n = b->mc_link.overflows + b->vessel_link.overflows;
    for (size_t i = 0U; i < b->n_engines; i++) {
        n += b->engine[i].link.overflows;
    }
    return n;
}

const char *oc_bench_name(const OcBench *b) {
    if (b->cfg->vessel != NULL) {
        return b->cfg->vessel->plant->name;
    }
    return b->cfg->engines[0].plant->name;
}

double oc_bench_time_s(const OcBench *b) {
    return (double)b->t_ms / 1000.0;
}

/* True while the engine holds its address: always on a machine without
 * claiming; with claiming, from its Address Claimed until key-off or a loss. */
static bool holds_address(const OcBench *b, const OcBenchEngineSim *e) {
    return !b->cfg->address_claiming || e->claim == OC_CLAIM_WAITING || e->claim == OC_CLAIM_CLAIMED;
}

uint8_t oc_bench_engine_address(const OcBench *b, size_t i) {
    if (i >= b->n_engines || !holds_address(b, &b->engine[i])) {
        return J1939_ADDR_NULL;
    }
    return b->engine[i].ecu_params.source_address;
}

/* J1939-81: another node's Address Claimed for this engine's address. The
 * lower NAME keeps it: the winner claims again, the loser sends Cannot Claim
 * and stays silent until key-off. */
static void claim_contended(OcBench *b, OcBenchEngineSim *e, uint64_t name, uint8_t src) {
    if (!b->cfg->address_claiming || !holds_address(b, e) || src != e->ecu_params.source_address ||
        name == e->name) {
        return;
    }
    if (j1939_name_wins(e->name, name)) {
        e->claim_due = true;
    } else {
        e->claim = OC_CLAIM_LOST;
        e->claim_due = false;
        e->cannot_claim_due = true;
    }
}

/* J1939-81: a Request for Address Claimed, to global or to this engine. */
static void claim_requested(OcBench *b, OcBenchEngineSim *e, uint8_t dest) {
    if (b->cfg->address_claiming && holds_address(b, e) &&
        (dest == J1939_ADDR_GLOBAL || dest == e->ecu_params.source_address)) {
        e->claim_due = true;
    }
}

/* Network management frames (J1939-81) every engine hears, whoever sent them. */
static void claim_rx(OcBench *b, const J1939Frame *f, const OcBenchEngineSim *from) {
    uint64_t name;
    uint8_t src;
    uint32_t pgn;
    if (j1939_decode_address_claimed(f, &name, &src)) {
        for (size_t i = 0U; i < b->n_engines; i++) {
            if (&b->engine[i] != from) {
                claim_contended(b, &b->engine[i], name, src);
            }
        }
    } else if (j1939_decode_request(f, &pgn) && pgn == J1939_PGN_ADDRESS_CLAIMED) {
        for (size_t i = 0U; i < b->n_engines; i++) {
            if (&b->engine[i] != from) {
                claim_requested(b, &b->engine[i], j1939_id_dest(f->id));
            }
        }
    } else {
        /* not network management */
    }
}

/* A TSC1 for engine i, as its ECU receives it. */
static void apply_tsc1(OcBench *b, size_t i, const J1939Frame *f, const J1939Tsc1 *tsc1) {
    OcBenchEngineSim *e = &b->engine[i];
    if (!engine_sig(&b->sig, i).key_on) {
        return; /* an unpowered ECU hears nothing */
    }
    /* SPN 4206/4207: a TSC1 whose checksum is wrong, or whose counter has
     * not moved since the last one accepted, is not a request. To the ECU
     * it is a lost frame: the last good request ages towards its timeout. */
    const bool repeated = e->tsc1_counter_seen && tsc1->message_counter == e->tsc1_counter;
    if (!tsc1->checksum_valid || repeated) {
        e->tsc1_rejected++;
        return;
    }
    e->tsc1_counter_seen = true;
    e->tsc1_counter = tsc1->message_counter;
    const EngineEcuRequest req = {
        .mode = (EngineEcuOverride)tsc1->override_mode,
        .speed_valid = tsc1->requested_speed_valid,
        .speed_rpm = (double)tsc1->requested_speed_rpm,
        .source_address = j1939_id_source(f->id),
    };
    engine_ecu_request(&e->ecu, &req);
    b->rx_frames++;
}

/* A frame from the device under test, as the machine receives it. */
static void apply_rx(OcBench *b, const J1939Frame *f) {
    if (b->cfg->vessel != NULL) {
        const uint32_t accepted = b->vessel.telegraph_accepted;
        (void)oc_vessel_rx(&b->vessel, &b->sig, f);
        if (b->vessel.telegraph_accepted != accepted) {
            b->rx_frames++;
        }
        return; /* the vessel's engine reads nothing else */
    }
    J1939Tsc1 tsc1;
    OcPumpCmd pump;
    const uint8_t dest = j1939_id_dest(f->id);
    if (j1939_decode_tsc1(f, &tsc1)) {
        /* each ECU accepts a TSC1 to the address it holds, or to global */
        for (size_t i = 0U; i < b->n_engines; i++) {
            const OcBenchEngineSim *e = &b->engine[i];
            if (holds_address(b, e) && (dest == e->ecu_params.source_address || dest == J1939_ADDR_GLOBAL)) {
                apply_tsc1(b, i, f, &tsc1);
            }
        }
    } else if (oc_decode_pump_cmd(f, &pump)) {
        b->pump_cmd_pct = pump.displacement_valid ? (double)pump.displacement_pct : 0.0;
        b->pump_cmd_seen = true;
        b->pump_cmd_ms = b->t_ms;
        b->rx_frames++;
    } else {
        claim_rx(b, f, NULL); /* J1939-81 from the device under test, or not for the machine */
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

/* An engine's frame enters its link at the current time. */
static void send_engine(OcBench *b, OcBenchEngineSim *e, const J1939Frame *f) {
    OtkCanFrame o;
    oc_frame_to_otk(f, &o);
    OtkLinkInfo info;
    if (!otk_link_push_ex(&e->link, &o, otk_ns_from_ms(b->t_ms), &info)) {
        /* lost, counted by the link: it never reaches the bus */
        log_row(b, otk_ns_from_ms(b->t_ms), OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, e->link_name, &o,
                otk_frame_fault_from_link(&info));
    }
}

/* DM1 every dm1_period_ms and at once on a change; with two codes it is a
 * BAM whose packets go J1939_TP_BAM_GAP_MS apart. One BAM at a time. */
static void send_dm1(OcBench *b, OcBenchEngineSim *e, const EngineSig *sig, uint32_t t) {
    const bool red = sig->dtc_red;
    const bool amber = sig->dtc_amber;
    const uint8_t sa = e->ecu_params.source_address;
    const bool changed = !e->dm1_sent || red != e->dm1_red || amber != e->dm1_amber;
    if (changed || (b->cfg->dm1_period_ms != 0U && (t % b->cfg->dm1_period_ms) == 0U)) {
        e->dm1_pending = true;
    }
    if (e->bam_next < e->bam_n) {
        if (t >= e->bam_next_ms) {
            send_engine(b, e, &e->bam[e->bam_next]);
            e->bam_next++;
            e->bam_next_ms = t + J1939_TP_BAM_GAP_MS;
        }
        return; /* the next DM1 waits for this BAM */
    }
    if (!e->dm1_pending) {
        return;
    }
    J1939Dm1 dm1 = { 0 };
    dm1.mil = J1939_LAMP_OFF;
    dm1.red_stop = red ? J1939_LAMP_ON : J1939_LAMP_OFF;
    dm1.amber_warning = amber ? J1939_LAMP_ON : J1939_LAMP_OFF;
    dm1.protect = J1939_LAMP_OFF;
    if (red) {
        dm1.dtc[dm1.n_dtc++] = (J1939Dtc){ DTC_SPN_OIL_PRESSURE, DTC_FMI_LOW_SEVERE, 1U };
    }
    if (amber) {
        dm1.dtc[dm1.n_dtc++] = (J1939Dtc){ DTC_SPN_COOLANT_TEMP, DTC_FMI_HIGH_MODERATE, 1U };
    }
    uint8_t data[J1939_DM1_MAX_LEN];
    const size_t len = j1939_encode_dm1(&dm1, data, sizeof(data));
    if (len == 8U) {
        J1939Frame f;
        f.id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, sa);
        f.dlc = 8U;
        for (size_t i = 0U; i < 8U; i++) {
            f.data[i] = data[i];
        }
        send_engine(b, e, &f);
    } else {
        e->bam_n = (uint8_t)j1939_bam_encode(J1939_PGN_DM1, data, len, sa, e->bam, sizeof(e->bam) / sizeof(e->bam[0]));
        e->bam_next = 0U;
        if (e->bam_n > 0U) {
            send_engine(b, e, &e->bam[0]); /* TP.CM now, TP.DT later */
            e->bam_next = 1U;
            e->bam_next_ms = t + J1939_TP_BAM_GAP_MS;
        }
    }
    e->dm1_sent = true;
    e->dm1_red = red;
    e->dm1_amber = amber;
    e->dm1_pending = false;
}

/* J1939-81 on a machine with claiming: the claim at key-on, the 250 ms wait,
 * and the frames due (Address Claimed again, Cannot Claim). True when the
 * engine may send its other frames now. */
static bool claim_step(OcBench *b, OcBenchEngineSim *e, const EngineSig *sig, uint32_t t) {
    if (!b->cfg->address_claiming) {
        return true;
    }
    if (!sig->key_on) {
        e->claim = OC_CLAIM_NONE;
        e->key_was_on = false;
        e->claim_due = false;
        e->cannot_claim_due = false;
        return false;
    }
    if (!e->key_was_on) {
        e->key_was_on = true;
        e->claim = OC_CLAIM_WAITING;
        e->claim_ms = t;
        e->claim_due = true;
    }
    J1939Frame f;
    if (e->cannot_claim_due) {
        e->cannot_claim_due = false;
        if (!sig->tx_lost) {
            j1939_encode_cannot_claim(e->name, &f);
            send_engine(b, e, &f);
        }
    }
    if (e->claim_due) {
        e->claim_due = false;
        if (!sig->tx_lost && holds_address(b, e)) {
            j1939_encode_address_claimed(e->name, e->ecu_params.source_address, &f);
            send_engine(b, e, &f);
        }
    }
    /* the 250 ms count from the first Address Claimed, whatever is sent meanwhile */
    if (e->claim == OC_CLAIM_WAITING && (uint32_t)(t - e->claim_ms) >= OC_BENCH_CLAIM_WAIT_MS) {
        e->claim = OC_CLAIM_CLAIMED;
    }
    return e->claim == OC_CLAIM_CLAIMED;
}

static void transmit_engine(OcBench *b, size_t i, uint32_t t) {
    OcBenchEngineSim *e = &b->engine[i];
    const EngineSig sig = engine_sig(&b->sig, i);
    const PlantParams *plant = e->cfg->plant;
    const uint8_t sa = e->ecu_params.source_address;
    J1939Frame f;

    const bool may_send = claim_step(b, e, &sig, t);
    /* The engine transmits only while its ECU is powered. */
    if (may_send && sig.key_on && !sig.tx_lost) {
        if (due(t, b->cfg->eec1_period_ms)) {
            const double rpm = e->plant.rpm;
            const double full_indicated =
                plant_full_load_brake_nm(plant, rpm) + plant->friction_c0_nm + plant->friction_c1_nm_per_rpm * rpm;
            const double ref = plant->reference_torque_nm;
            const J1939Eec1 eec1 = {
                .torque_mode = (e->ecu.source == ECU_SPEED_SOURCE_LOW_IDLE) ? J1939_TORQUE_MODE_LOW_IDLE
                                                                            : J1939_TORQUE_MODE_NA,
                .driver_demand_torque_valid = true,
                .driver_demand_torque_pct = (float)(100.0 * (e->ecu.fuel_pct / 100.0) * full_indicated / ref),
                .actual_torque_valid = true,
                .actual_torque_pct = (float)(100.0 * e->plant.indicated_torque_nm / ref),
                .engine_speed_valid = true,
                .engine_speed_rpm = (float)rpm,
                .controlling_address = e->ecu.controlling_address,
            };
            j1939_encode_eec1(&eec1, sa, &f);
            send_engine(b, e, &f);
        }
        if (due(t, b->cfg->eflp1_period_ms)) {
            const J1939Eflp1 m = { .oil_pressure_valid = true, .oil_pressure_kpa = (float)e->plant.oil_pressure_kpa };
            j1939_encode_eflp1(&m, sa, &f);
            send_engine(b, e, &f);
        }
        if (due(t, b->cfg->et1_period_ms)) {
            const J1939Et1 m = { .coolant_temp_valid = true, .coolant_temp_c = (float)e->plant.coolant_temp_c };
            j1939_encode_et1(&m, sa, &f);
            send_engine(b, e, &f);
        }
        send_dm1(b, e, &sig, t);
    }
}

static size_t transmit(OcBench *b, J1939Frame *tx, OcBenchTxInfo *txi, size_t cap) {
    const OcBenchConfig *cfg = b->cfg;
    const uint32_t t = b->t_ms;
    size_t n = 0U;
    J1939Frame f;

    for (size_t i = 0U; i < b->n_engines; i++) {
        transmit_engine(b, i, t);
    }

    /* What each engine's link delivers now: with no fault, the frames just sent.
     * Every other engine hears the network management among them. */
    for (size_t i = 0U; i < b->n_engines; i++) {
        OcBenchEngineSim *e = &b->engine[i];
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
                    claim_rx(b, &f, e);
                }
            }
        }
    }
    const OcBenchTxInfo direct = { otk_ns_from_ms(t), NULL, OTK_FRAME_OK }; /* no link */

    /* The operator panel. */
    if (due(t, cfg->operator_period_ms)) {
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

/* The vessel's frames: the engine's status through its link, and the bridge lever. */
static size_t transmit_vessel(OcBench *b, J1939Frame *tx, OcBenchTxInfo *txi, size_t cap) {
    const OcVesselConfig *vc = b->cfg->vessel;
    const uint32_t t = b->t_ms;
    const OtkNs now = otk_ns_from_ms(t);
    size_t n = 0U;
    J1939Frame f;

    if (b->sig.key_on && !b->sig.fault_engine_tx_lost && due(t, vc->status_period_ms)) {
        oc_vessel_status_frame(&b->vessel, vc, &f);
        OtkCanFrame o;
        oc_frame_to_otk(&f, &o);
        OtkLinkInfo info;
        if (!otk_link_push_ex(&b->vessel_link, &o, now, &info)) {
            log_row(b, now, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, "engine", &o, otk_frame_fault_from_link(&info));
        }
    }
    OtkCanFrame o;
    OtkLinkInfo info;
    while (otk_link_pop_ex(&b->vessel_link, now, &o, &info)) {
        if (info.lost != OTK_LINK_LOST_NONE) {
            log_row(b, info.pushed, OTK_FRAMELOG_NO_TIME, OTK_FRAME_TO_DUT, "engine", &o, otk_frame_fault_from_link(&info));
            continue;
        }
        if (oc_frame_from_otk(&o, &f)) {
            const OcBenchTxInfo what = { info.pushed, "engine", otk_frame_fault_from_link(&info) };
            n = push(tx, txi, n, cap, &f, &what);
        }
    }

    if (due(t, vc->bridge_period_ms)) {
        const OcMeBridge lever = {
            .lever_valid = true,
            .lever_rpm = (float)b->sig.lever_rpm,
            .reset_pressed = b->sig.bridge_reset,
        };
        oc_encode_me_bridge(&lever, OC_ADDR_BENCH, &f);
        const OcBenchTxInfo direct = { now, NULL, OTK_FRAME_OK };
        n = push(tx, txi, n, cap, &f, &direct);
    }
    return n;
}

size_t oc_bench_step(OcBench *b, J1939Frame *tx, size_t cap) {
    return oc_bench_step_ex(b, tx, NULL, cap);
}

size_t oc_bench_step_ex(OcBench *b, J1939Frame *tx, OcBenchTxInfo *info, size_t cap) {
    const OcBenchConfig *cfg = b->cfg;
    const double dt = (double)cfg->step_ms / 1000.0;
    EngineEcuOutputs ecu_out[OC_BENCH_MAX_ENGINES];

    /* 0. Scenario events due at the start of this step, then the controller's
     *    frames that the mc link delivers now (delayed ones). */
    apply_due_events(b);
    deliver_mc(b);

    if (cfg->vessel != NULL) {
        oc_vessel_step(&b->vessel, cfg->vessel, &b->sig, cfg->step_ms);
        b->load_torque_nm = b->vessel.load_torque_nm;
        b->t_ms += cfg->step_ms;
        return transmit_vessel(b, tx, info, cap);
    }

    /* 1. Each engine ECU decides fuel and starter. */
    for (size_t i = 0U; i < b->n_engines; i++) {
        OcBenchEngineSim *e = &b->engine[i];
        const EngineSig sig = engine_sig(&b->sig, i);
        e->ecu.ignore_requests = sig.ignores_tsc1;
        const EngineEcuInputs ecu_in = { .key_on = sig.key_on, .start = sig.start, .rpm = e->plant.rpm };
        engine_ecu_step(&e->ecu, &e->ecu_params, &ecu_in, cfg->step_ms, &ecu_out[i]);
    }

    /* 2. The pump answers the machine controller's command and the load on the
     *    hook, at the speed of the engine that drives it. */
    size_t pump_engine = 0U;
    for (size_t i = 0U; i < b->n_engines; i++) {
        if (b->engine[i].cfg->drives_pump) {
            pump_engine = i;
            break;
        }
    }
    const bool cmd_fresh = b->pump_cmd_seen && (uint32_t)(b->t_ms - b->pump_cmd_ms) <= cfg->pump_cmd_timeout_ms;
    b->pump_cmd_applied_pct = cmd_fresh ? b->pump_cmd_pct : 0.0;
    const double pump_nm = hydraulic_pump_step(&b->pump, cfg->pump, b->pump_cmd_applied_pct, b->sig.hoist_load_bar,
                                               b->engine[pump_engine].plant.rpm, dt);

    /* 3. Physics. fault.overrun_torque_nm drives engine A; the pump loads its engine. */
    for (size_t i = 0U; i < b->n_engines; i++) {
        OcBenchEngineSim *e = &b->engine[i];
        double load = (i == pump_engine) ? pump_nm : 0.0;
        if (i == 0U) {
            load = load - b->sig.fault_overrun_torque_nm;
            b->load_torque_nm = load;
        }
        const PlantInputs plant_in = {
            .fuel_pct = ecu_out[i].fuel_pct,
            .load_torque_nm = load,
            .starter_engaged = ecu_out[i].starter_engaged,
        };
        plant_step(&e->plant, e->cfg->plant, &plant_in, dt);
    }

    /* 4. Time advances; the machine reports the new state. */
    b->t_ms += cfg->step_ms;
    return transmit(b, tx, info, cap);
}
