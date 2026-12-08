/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file accept_crane.c
 * @brief open-crank's observables for the machine crane (v0.9). See accept.h.
 */

#include <opencrank/accept.h>

#include <math.h>
#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/crane.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/runtime/crane_bus.h>

#define STALE_NS (OC_ACCEPT_STALE_MS * OTK_NS_PER_MS)
#define DM1_STALE_NS (OC_ACCEPT_DM1_STALE_MS * OTK_NS_PER_MS)
#define UTIL_MAX_PCT 125.0 /* OC_CRANE_VALVES' range */

const OtkOracleObservable OC_ACCEPT_CRANE_OBSERVABLES[OC_ACCEPT_CRANE_COUNT] = {
    [OC_ACCEPT_C_PUMP_CMD_PCT] = { "pump_cmd_pct", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_SPOOL_HOIST] = { "spool_hoist", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_SPOOL_LUFF] = { "spool_luff", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_SPOOL_TELE] = { "spool_tele", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_SPOOL_SLEW] = { "spool_slew", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_LMB_STATE] = { "lmb_state", STALE_NS, { false, 3.0 } },
    [OC_ACCEPT_C_LMB_ERR_PCT] = { "lmb_err_pct", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_LEVER_HOIST] = { "lever_hoist", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_LEVER_LUFF] = { "lever_luff", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_LEVER_TELE] = { "lever_tele", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_SENS_UTIL_PCT] = { "sens_util_pct", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_SPOOL_EXCESS] = { "spool_excess", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_SHARE_SPREAD] = { "share_spread", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_SHARE_MIN] = { "share_min", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_C_DM1_RED_STOP] = { "dm1_red_stop", DM1_STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_C_ENGINE_RPM] = { "engine_rpm", STALE_NS, { true, 0.0 } },
};

void oc_accept_init_crane(OcAccept *a, uint8_t dut, uint8_t engine, uint8_t bench, const void *crane,
                          OtkOracleTable *table) {
    memset(a, 0, sizeof(*a));
    a->dut = dut;
    a->engine = engine;
    a->bench = bench;
    a->levers_from = bench;
    a->crane = crane;
    table->observables = OC_ACCEPT_CRANE_OBSERVABLES;
    table->count = OC_ACCEPT_CRANE_COUNT;
    table->decode = oc_accept_decode_crane;
    table->ctx = a;
}

void oc_accept_crane_levers_from(OcAccept *a, uint8_t cab) {
    a->levers_from = cab;
}

static OtkOracleUpdate upd(OcAcceptCraneObservable o, bool gap, double v) {
    const OtkOracleUpdate u = { (size_t)o, { gap, gap ? 0.0 : v } };
    return u;
}

static double clamp_util(double v) {
    return (v > UTIL_MAX_PCT) ? UTIL_MAX_PCT : v;
}

/* How far the DUT's utilisation is from the oracle's, from the last sensors or the ones before (v1.1.1):
 * on a real bus the DUT may send its valves after the last OC_CRANE_SENSORS reached the oracle but
 * before its own loop read them, and a crane's utilisation can move tens of % in one 20 ms period. */
static double lmb_err(const OcAccept *a, double dut_pct) {
    const double last = a->util_valid ? fabs(dut_pct - clamp_util(a->util_pct)) : 1.0e9;
    const double prev = a->util_prev_valid ? fabs(dut_pct - clamp_util(a->util_prev_pct)) : 1.0e9;
    return (last < prev) ? last : prev;
}

/* The movements the LMB's stop cuts: hoist up, luff down, telescope out. */
static bool cut_by_stop(size_t axis, float lever) {
    return ((axis == 0U) && (lever > 0.0f)) || ((axis == 1U) && (lever < 0.0f)) || ((axis == 2U) && (lever > 0.0f));
}

/* The DUT's OC_CRANE_VALVES against the last levers: the excess, the shares. */
static size_t valves(OcAccept *a, const OcCraneValves *v, OtkOracleUpdate *out) {
    size_t n = 0U;
    static const OcAcceptCraneObservable SPOOL[OC_CRANE_AXES] = { OC_ACCEPT_C_SPOOL_HOIST, OC_ACCEPT_C_SPOOL_LUFF,
                                                                   OC_ACCEPT_C_SPOOL_TELE, OC_ACCEPT_C_SPOOL_SLEW };
    float spool[OC_CRANE_AXES];
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        spool[i] = v->valid[i] ? v->spool_pct[i] : 0.0f;
        out[n++] = upd(SPOOL[i], false, (double)spool[i]);
    }
    out[n++] = upd(OC_ACCEPT_C_LMB_STATE, false, (double)v->lmb);
    out[n++] = upd(OC_ACCEPT_C_LMB_ERR_PCT, !(v->utilisation_valid && (a->util_valid || a->util_prev_valid)),
                   lmb_err(a, (double)v->utilisation_pct));
    if (!a->levers_seen) {
        return n;
    }
    double excess = -1000.0;
    double lo = 0.0;
    double hi = 0.0;
    size_t held = 0U;
    for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
        const double s = (double)spool[i];
        const double l = (double)a->lever[i];
        const bool against = ((s > 0.0) && (l < 0.0)) || ((s < 0.0) && (l > 0.0));
        const double e = against ? (fabs(s) + fabs(l)) : (fabs(s) - fabs(l));
        excess = (e > excess) ? e : excess;
        /* SR-43: a movement the stop cut stays cut until its lever is back in the dead band or the other way */
        const bool that_way = cut_by_stop(i, a->lever[i]) && (fabsf(a->lever[i]) >= OC_ACCEPT_CRANE_DEADBAND_PCT);
        if ((v->lmb == OC_CRANE_LMB_STOP) && that_way) {
            a->cut_held[i] = true;
        } else if (a->lever_valid[i] && !that_way) {
            a->cut_held[i] = false;  /* an invalid lever neither holds nor releases, as in the controller */
        }
        const bool cut = ((v->lmb == OC_CRANE_LMB_STOP) && cut_by_stop(i, a->lever[i])) || a->cut_held[i];
        if ((fabsf(a->lever[i]) >= OC_ACCEPT_CRANE_HELD_PCT) && !cut) {
            const double share = 100.0 * s / l;
            lo = ((held == 0U) || (share < lo)) ? share : lo;
            hi = ((held == 0U) || (share > hi)) ? share : hi;
            held++;
        }
    }
    out[n++] = upd(OC_ACCEPT_C_SPOOL_EXCESS, false, excess);
    out[n++] = upd(OC_ACCEPT_C_SHARE_SPREAD, false, (held < 2U) ? 0.0 : (hi - lo));
    out[n++] = upd(OC_ACCEPT_C_SHARE_MIN, false, (held == 0U) ? 100.0 : lo);
    return n;
}

static size_t dut_frame(OcAccept *a, const J1939Frame *jf, OtkOracleUpdate *out, size_t cap) {
    OcPumpCmd pump;
    OcCraneValves v;
    J1939Dm1 dm1;
    size_t n = 0U;
    if (oc_decode_pump_cmd(jf, &pump)) {
        if (cap >= 1U) {
            out[0] = upd(OC_ACCEPT_C_PUMP_CMD_PCT, false, pump.displacement_valid ? (double)pump.displacement_pct : 0.0);
            n = 1U;
        }
    } else if (oc_decode_crane_valves(jf, &v)) {
        if (cap >= 9U) {
            n = valves(a, &v, out);
        }
    } else if (jf->dlc == 8U && j1939_id_pgn(jf->id) == J1939_PGN_DM1 && j1939_decode_dm1(jf->data, 8U, &dm1)) {
        if (cap >= 1U) {
            out[0] = upd(OC_ACCEPT_C_DM1_RED_STOP, false, dm1.red_stop == J1939_LAMP_ON ? 1.0 : 0.0);
            n = 1U;
        }
    } else {
        /* not observed */
    }
    return n;
}

/* OC_CRANE_LEVERS, from whoever sends the levers: the bench, or a cab (v1.2). */
static size_t levers_frame(OcAccept *a, const J1939Frame *jf, OtkOracleUpdate *out, size_t cap) {
    OcCraneLevers lv;
    size_t n = 0U;
    if (oc_decode_crane_levers(jf, &lv) && (cap >= 3U)) {
        for (size_t i = 0U; i < OC_CRANE_AXES; i++) {
            a->lever[i] = lv.valid[i] ? lv.lever_pct[i] : 0.0f;
            a->lever_valid[i] = lv.valid[i];
        }
        a->levers_seen = true;
        out[0] = upd(OC_ACCEPT_C_LEVER_HOIST, !lv.valid[0], (double)a->lever[0]);
        out[1] = upd(OC_ACCEPT_C_LEVER_LUFF, !lv.valid[1], (double)a->lever[1]);
        out[2] = upd(OC_ACCEPT_C_LEVER_TELE, !lv.valid[2], (double)a->lever[2]);
        n = 3U;
    }
    return n;
}

/* OC_CRANE_SENSORS, from the bench: the oracle's own utilisation. */
static size_t sensors_frame(OcAccept *a, const J1939Frame *jf, OtkOracleUpdate *out, size_t cap) {
    OcCraneSensors se;
    size_t n = 0U;
    if (oc_decode_crane_sensors(jf, &se)) {
        const CraneParams *p = (const CraneParams *)a->crane;
        a->util_prev_valid = a->util_valid;
        a->util_prev_pct = a->util_pct;
        a->util_valid = (p != NULL) && se.luff_valid && se.boom_valid && se.cylinder_valid;
        if (a->util_valid) {
            const double rad = (double)se.luff_deg * 3.14159265358979323846 / 180.0;
            const double load = crane_load_from_cylinder_t(p, rad, (double)se.boom_m, (double)se.cylinder_bar);
            const double chart = crane_chart_t(p, (double)se.boom_m, crane_radius_m(p, rad, (double)se.boom_m));
            a->util_pct = (chart > 0.0) ? (100.0 * load / chart) : 1000.0;
        }
        if (cap >= 1U) {
            out[0] = upd(OC_ACCEPT_C_SENS_UTIL_PCT, !a->util_valid, a->util_pct);
            n = 1U;
        }
    }
    return n;
}

size_t oc_accept_decode_crane(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap) {
    OcAccept *a = (OcAccept *)ctx;
    J1939Frame jf;
    J1939Eec1 eec1;
    size_t n = 0U;
    if (oc_frame_from_otk(f, &jf)) {
        const uint8_t source = j1939_id_source(jf.id);
        if (source == a->dut) {
            n = dut_frame(a, &jf, out, cap);
        } else if ((source == a->levers_from) || (source == a->bench)) {
            n = (source == a->levers_from) ? levers_frame(a, &jf, out, cap) : 0U;
            if ((n == 0U) && (source == a->bench)) {
                n = sensors_frame(a, &jf, out, cap); /* the levers count only from levers_from (v1.2) */
            }
        } else if ((source == a->engine) && j1939_decode_eec1(&jf, &eec1) && (cap >= 1U)) {
            out[0] = upd(OC_ACCEPT_C_ENGINE_RPM, !eec1.engine_speed_valid, (double)eec1.engine_speed_rpm);
            n = 1U;
        } else {
            /* another node's */
        }
    }
    return n;
}
