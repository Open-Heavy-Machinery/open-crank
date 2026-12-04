/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file engine_four_stroke.c
 * @brief The four-stroke engine behind the plant interface (engine.h, kind
 *        OC_ENGINE_FOUR_STROKE): a plant (plant.h) and its simulated J1939
 *        engine ECU (engine_ecu.h), with what the engine says on the bus:
 *        TSC1 in; EEC1, EFL/P1, ET1 and DM1 out; on a machine with
 *        address_claiming, its J1939-81 claim (docs/bus-interface.md,
 *        "Address claiming"). Moved from bench.c unchanged in v0.6.
 */

#include "engine_kinds.h"

#include <string.h>

#include <opencrank/runtime/bench.h>

/* The engine's diagnostic trouble codes (fault.engine_dtc_*). */
#define DTC_SPN_OIL_PRESSURE 100U  /* SPN 100, engine oil pressure */
#define DTC_FMI_LOW_SEVERE 1U      /* FMI 1, below normal, most severe: red stop lamp */
#define DTC_SPN_COOLANT_TEMP 110U  /* SPN 110, engine coolant temperature */
#define DTC_FMI_HIGH_MODERATE 16U  /* FMI 16, above normal, moderately severe: amber lamp */

/* The signals one engine answers to: engine A the unprefixed ones, engine N (2..4) engineN.*. */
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
        const OcEngineSignals *n = &s->engine[(i < OC_SIG_MAX_ENGINES) ? i : (OC_SIG_MAX_ENGINES - 1U)];
        e = (EngineSig){ n->key_on, n->start, n->fault_engine_tx_lost, n->fault_engine_dtc_red,
                         n->fault_engine_dtc_amber, false };
    }
    return e;
}

/* Where the engine's frames go this step. */
typedef struct {
    OtkLink *link;
    const char *link_name;
    uint32_t t;
    OtkFrameLog *log;
} EngineTx;

static void send_engine(const EngineTx *tx, const J1939Frame *f) {
    oc_engine_send(tx->link, tx->link_name, f, tx->t, tx->log);
}

void oc_four_stroke_init(OcFourStrokeSim *e, const OcBenchEngine *cfg, size_t index, const OcBenchConfig *machine) {
    memset(e, 0, sizeof(*e));
    e->cfg = cfg;
    e->machine = machine;
    e->index = index;
    e->ecu_params = *cfg->ecu;
    e->ecu_params.source_address = cfg->address;
    e->name = j1939_name_pack(&cfg->name);
    plant_init(&e->plant, cfg->plant);
    engine_ecu_init(&e->ecu, &e->ecu_params);
}

/* True while the engine holds its address: always on a machine without
 * claiming; with claiming, from its Address Claimed until key-off or a loss. */
bool oc_four_stroke_holds_address(const OcFourStrokeSim *e) {
    return !e->machine->address_claiming || e->claim == OC_CLAIM_WAITING || e->claim == OC_CLAIM_CLAIMED;
}

/* J1939-81: another node's Address Claimed for this engine's address. The
 * lower NAME keeps it: the winner claims again, the loser sends Cannot Claim
 * and stays silent until key-off. */
static void claim_contended(OcFourStrokeSim *e, uint64_t name, uint8_t src) {
    if (!e->machine->address_claiming || !oc_four_stroke_holds_address(e) || src != e->ecu_params.source_address ||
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
static void claim_requested(OcFourStrokeSim *e, uint8_t dest) {
    if (e->machine->address_claiming && oc_four_stroke_holds_address(e) &&
        (dest == J1939_ADDR_GLOBAL || dest == e->ecu_params.source_address)) {
        e->claim_due = true;
    }
}

/* Network management frames (J1939-81) every engine hears, whoever sent them. */
void oc_four_stroke_hear(OcFourStrokeSim *e, const J1939Frame *f) {
    uint64_t name;
    uint8_t src;
    uint32_t pgn;
    if (j1939_decode_address_claimed(f, &name, &src)) {
        claim_contended(e, name, src);
    } else if (j1939_decode_request(f, &pgn) && pgn == J1939_PGN_ADDRESS_CLAIMED) {
        claim_requested(e, j1939_id_dest(f->id));
    } else {
        /* not network management */
    }
}

/* A TSC1 for this engine, as its ECU receives it. */
static void apply_tsc1(OcFourStrokeSim *e, const OcSignals *sig, const J1939Frame *f, const J1939Tsc1 *tsc1,
                       uint32_t *accepted) {
    if (!engine_sig(sig, e->index).key_on) {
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
    (*accepted)++;
}

bool oc_four_stroke_rx(OcFourStrokeSim *e, const OcSignals *sig, const J1939Frame *f, uint32_t *accepted) {
    J1939Tsc1 tsc1;
    if (!j1939_decode_tsc1(f, &tsc1)) {
        return false;
    }
    /* the ECU accepts a TSC1 to the address it holds, or to global */
    const uint8_t dest = j1939_id_dest(f->id);
    if (oc_four_stroke_holds_address(e) && (dest == e->ecu_params.source_address || dest == J1939_ADDR_GLOBAL)) {
        apply_tsc1(e, sig, f, &tsc1, accepted);
    }
    return true;
}

void oc_four_stroke_control(OcFourStrokeSim *e, const OcSignals *sig, uint32_t step_ms) {
    const EngineSig s = engine_sig(sig, e->index);
    e->ecu.ignore_requests = s.ignores_tsc1;
    const EngineEcuInputs ecu_in = { .key_on = s.key_on, .start = s.start, .rpm = e->plant.rpm };
    engine_ecu_step(&e->ecu, &e->ecu_params, &ecu_in, step_ms, &e->ecu_out);
}

void oc_four_stroke_physics(OcFourStrokeSim *e, double load_nm, double dt) {
    const PlantInputs plant_in = {
        .fuel_pct = e->ecu_out.fuel_pct,
        .load_torque_nm = load_nm,
        .starter_engaged = e->ecu_out.starter_engaged,
    };
    plant_step(&e->plant, e->cfg->plant, &plant_in, dt);
}

/* DM1 every dm1_period_ms and at once on a change; with two codes it is a
 * BAM whose packets go J1939_TP_BAM_GAP_MS apart. One BAM at a time. */
static void send_dm1(OcFourStrokeSim *e, const EngineTx *tx, const EngineSig *sig) {
    const uint32_t t = tx->t;
    const bool red = sig->dtc_red;
    const bool amber = sig->dtc_amber;
    const uint8_t sa = e->ecu_params.source_address;
    const uint32_t dm1_period_ms = e->machine->dm1_period_ms;
    const bool changed = !e->dm1_sent || red != e->dm1_red || amber != e->dm1_amber;
    if (changed || (dm1_period_ms != 0U && (t % dm1_period_ms) == 0U)) {
        e->dm1_pending = true;
    }
    if (e->bam_next < e->bam_n) {
        if (t >= e->bam_next_ms) {
            send_engine(tx, &e->bam[e->bam_next]);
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
        send_engine(tx, &f);
    } else {
        e->bam_n = (uint8_t)j1939_bam_encode(J1939_PGN_DM1, data, len, sa, e->bam, sizeof(e->bam) / sizeof(e->bam[0]));
        e->bam_next = 0U;
        if (e->bam_n > 0U) {
            send_engine(tx, &e->bam[0]); /* TP.CM now, TP.DT later */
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
static bool claim_step(OcFourStrokeSim *e, const EngineTx *tx, const EngineSig *sig) {
    const uint32_t t = tx->t;
    if (!e->machine->address_claiming) {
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
            send_engine(tx, &f);
        }
    }
    if (e->claim_due) {
        e->claim_due = false;
        if (!sig->tx_lost && oc_four_stroke_holds_address(e)) {
            j1939_encode_address_claimed(e->name, e->ecu_params.source_address, &f);
            send_engine(tx, &f);
        }
    }
    /* the 250 ms count from the first Address Claimed, whatever is sent meanwhile */
    if (e->claim == OC_CLAIM_WAITING && (uint32_t)(t - e->claim_ms) >= OC_BENCH_CLAIM_WAIT_MS) {
        e->claim = OC_CLAIM_CLAIMED;
    }
    return e->claim == OC_CLAIM_CLAIMED;
}

static bool due(uint32_t t_ms, uint32_t period_ms) {
    return period_ms != 0U && (t_ms % period_ms) == 0U;
}

void oc_four_stroke_transmit(OcFourStrokeSim *e, OtkLink *link, const char *link_name, const OcSignals *signals,
                             uint32_t t_ms, OtkFrameLog *log) {
    const EngineTx tx = { link, link_name, t_ms, log };
    const OcBenchConfig *m = e->machine;
    const EngineSig sig = engine_sig(signals, e->index);
    const PlantParams *plant = e->cfg->plant;
    const uint8_t sa = e->ecu_params.source_address;
    const uint32_t t = t_ms;
    J1939Frame f;

    const bool may_send = claim_step(e, &tx, &sig);
    /* The engine transmits only while its ECU is powered. */
    if (may_send && sig.key_on && !sig.tx_lost) {
        if (due(t, m->eec1_period_ms)) {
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
            send_engine(&tx, &f);
        }
        if (due(t, m->eflp1_period_ms)) {
            const J1939Eflp1 msg = { .oil_pressure_valid = true, .oil_pressure_kpa = (float)e->plant.oil_pressure_kpa };
            j1939_encode_eflp1(&msg, sa, &f);
            send_engine(&tx, &f);
        }
        if (due(t, m->et1_period_ms)) {
            const J1939Et1 msg = { .coolant_temp_valid = true, .coolant_temp_c = (float)e->plant.coolant_temp_c };
            j1939_encode_et1(&msg, sa, &f);
            send_engine(&tx, &f);
        }
        send_dm1(e, &tx, &sig);
    }
}
