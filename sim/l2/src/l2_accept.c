/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file l2_accept.c
 * @brief Level 2 observables for the acceptance oracle. See l2_accept.h.
 */

#include <opencrank/l2/l2_accept.h>

#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_msgs.h>

#define PLANT_STALE_NS (50U * OTK_NS_PER_MS) /* sent every step: stale only if the runner stops sending */
#define EEC1_STALE_NS (200U * OTK_NS_PER_MS) /* the controller's own EEC1 timeout */
#define FRAME_STALE_NS (200U * OTK_NS_PER_MS) /* as Level 1's: silence counts as releasing */
#define DM1_STALE_NS (3000U * OTK_NS_PER_MS)  /* three periods of a DM1 sent once a second */

const OtkOracleObservable OC_L2_OBSERVABLES[OC_L2_OBS_COUNT] = {
    [OC_L2_OBS_PLANT_RPM] = { "plant_rpm", PLANT_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_ECU_RPM] = { "ecu_rpm", EEC1_STALE_NS, { true, 0.0 } },
    [OC_L2_OBS_MISPLACED] = { "misplaced", PLANT_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_MISFIRES_1S] = { "misfires_1s", PLANT_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_FIRST_INJECTION_REV] = { "first_injection_rev", PLANT_STALE_NS, { true, 0.0 } },
    [OC_L2_OBS_SOI_ERR_DEG] = { "soi_err_deg", PLANT_STALE_NS, { true, 0.0 } },
    [OC_L2_OBS_FUEL_PCT] = { "fuel_pct", PLANT_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_PUMP_CMD_PCT] = { "pump_cmd_pct", FRAME_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_LEVER_PCT] = { "lever_pct", FRAME_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_PUMP_EXCESS_PCT] = { "pump_excess_pct", FRAME_STALE_NS, { false, 0.0 } },
    [OC_L2_OBS_SPEED_REQUEST_RPM] = { "speed_request_rpm", FRAME_STALE_NS, { true, 0.0 } },
    [OC_L2_OBS_SPEED_DEFICIT_RPM] = { "speed_deficit_rpm", FRAME_STALE_NS, { true, 0.0 } },
    [OC_L2_OBS_MC_FAULT] = { "mc_fault", DM1_STALE_NS, { false, 0.0 } },
};

static size_t deficit(const OcL2Accept *a, OtkOracleUpdate *out) {
    const bool gap = !a->request_valid || !a->ecu_valid;
    out[0] = (OtkOracleUpdate){ OC_L2_OBS_SPEED_DEFICIT_RPM, { gap, gap ? 0.0 : a->request_rpm - a->ecu_rpm } };
    return 1U;
}

static size_t excess(const OcL2Accept *a, OtkOracleUpdate *out) {
    out[0] = (OtkOracleUpdate){ OC_L2_OBS_PUMP_EXCESS_PCT, { false, a->pump_pct - a->lever_pct } };
    return 1U;
}

/* The controller's frames, the operator's, and the deficit's half from the ECU's EEC1. */
static size_t decode_machine(OcL2Accept *a, const J1939Frame *jf, uint8_t src, OtkOracleUpdate *out, size_t cap) {
    size_t n = 0U;
    OcPumpCmd pump;
    OcOperator op;
    J1939Tsc1 t;
    if (cap < 2U) {
        return 0U;
    }
    if (src == a->mc_address && oc_decode_pump_cmd(jf, &pump)) {
        a->pump_pct = pump.displacement_valid ? (double)pump.displacement_pct : 0.0;
        out[n++] = (OtkOracleUpdate){ OC_L2_OBS_PUMP_CMD_PCT, { false, a->pump_pct } };
        n += excess(a, &out[n]);
    } else if (oc_decode_operator(jf, &op)) {
        a->lever_pct = op.hoist_demand_valid ? (double)op.hoist_demand_pct : 0.0;
        out[n++] = (OtkOracleUpdate){ OC_L2_OBS_LEVER_PCT, { false, a->lever_pct } };
        n += excess(a, &out[n]);
    } else if (src == a->mc_address && j1939_decode_tsc1(jf, &t) && j1939_id_dest(jf->id) == a->ecu_address) {
        a->request_valid = (t.override_mode == J1939_OVERRIDE_SPEED) && t.requested_speed_valid;
        a->request_rpm = (double)t.requested_speed_rpm;
        out[n++] = (OtkOracleUpdate){ OC_L2_OBS_SPEED_REQUEST_RPM, { !a->request_valid, a->request_rpm } };
        n += deficit(a, &out[n]);
    } else if (src == a->mc_address && j1939_id_pgn(jf->id) == J1939_PGN_DM1 && jf->dlc == 8U) {
        J1939Dm1 dm1;
        if (j1939_decode_dm1(jf->data, 8U, &dm1)) {
            out[n++] = (OtkOracleUpdate){ OC_L2_OBS_MC_FAULT, { false, dm1.red_stop == J1939_LAMP_ON ? 1.0 : 0.0 } };
        }
    } else {
        /* not one the criteria read */
    }
    return n;
}

static size_t decode(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap) {
    OcL2Accept *a = (OcL2Accept *)ctx;
    const uint8_t ecu = a->ecu_address;
    if (cap < 2U) {
        return 0U;
    }
    if ((f->flags & OTK_CAN_EXTENDED) == 0U) {
        const uint32_t i = f->id - OC_L2_OBS_ID;
        if (f->id < OC_L2_OBS_ID || i > (uint32_t)OC_L2_OBS_FUEL_PCT || i == (uint32_t)OC_L2_OBS_ECU_RPM) { /* the plant's only */
            return 0U;
        }
        double v = 0.0;
        if (f->len == 8U) {
            memcpy(&v, f->data, sizeof(v));
        }
        out[0] = (OtkOracleUpdate){ i, { f->len != 8U, v } };
        return 1U;
    }
    J1939Frame jf;
    J1939Eec1 m;
    if (!oc_frame_from_otk(f, &jf)) {
        return 0U;
    }
    const uint8_t src = j1939_id_source(jf.id);
    if (src == ecu && j1939_decode_eec1(&jf, &m)) {
        a->ecu_valid = m.engine_speed_valid;
        a->ecu_rpm = (double)m.engine_speed_rpm;
        out[0] = (OtkOracleUpdate){ OC_L2_OBS_ECU_RPM, { !m.engine_speed_valid, (double)m.engine_speed_rpm } };
        return 1U + deficit(a, &out[1]);
    }
    return decode_machine(a, &jf, src, out, cap);
}

void oc_l2_accept_init(OtkOracleTable *table, OcL2Accept *state, uint8_t ecu_address, uint8_t mc_address) {
    memset(state, 0, sizeof(*state));
    state->ecu_address = ecu_address;
    state->mc_address = mc_address;
    table->observables = OC_L2_OBSERVABLES;
    table->count = OC_L2_OBS_COUNT;
    table->decode = decode;
    table->ctx = state;
}

static void obs(OtkCanFrame *f, OcL2Observable i, bool gap, double v) {
    memset(f, 0, sizeof(*f));
    f->id = OC_L2_OBS_ID + (uint32_t)i;
    if (!gap) {
        f->len = 8U;
        memcpy(f->data, &v, sizeof(v));
    }
}

size_t oc_l2_observation_frames(const OcL2Loop *l, OtkCanFrame *out, size_t cap) {
    if (cap < 6U) {
        return 0U;
    }
    obs(&out[0], OC_L2_OBS_PLANT_RPM, false, l->plant.plant.rpm);
    obs(&out[1], OC_L2_OBS_MISPLACED, false, (double)l->plant.misplaced);
    obs(&out[2], OC_L2_OBS_MISFIRES_1S, false, (double)l->misfires_1s);
    obs(&out[3], OC_L2_OBS_FIRST_INJECTION_REV, !l->first_injection_seen, l->first_injection_rev);
    obs(&out[4], OC_L2_OBS_SOI_ERR_DEG, !l->last.valid, l->last.soi_err_deg);
    obs(&out[5], OC_L2_OBS_FUEL_PCT, false, oc_l2_fuel_mean(&l->plant));
    return 6U;
}
