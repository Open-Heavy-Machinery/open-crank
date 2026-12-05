/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file accept_power.c
 * @brief open-crank's observables for a machine with a switchboard on the
 *        bus (power, v0.7 step 4). See accept.h.
 */

#include <opencrank/accept.h>

#include <string.h>

#include <opencrank/can_otk.h>
#include <opencrank/j1939.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/oc_ep_msgs.h>

#define STALE_NS (OC_ACCEPT_STALE_MS * OTK_NS_PER_MS)
#define SB_STALE_NS (OC_ACCEPT_SB_STALE_MS * OTK_NS_PER_MS)
#define DM1_STALE_NS (OC_ACCEPT_DM1_STALE_MS * OTK_NS_PER_MS)

const OtkOracleObservable OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_POWER_COUNT] = {
    [OC_ACCEPT_P_EP_INTACT] = { "ep_intact", STALE_NS, { false, 1.0 } },
    [OC_ACCEPT_P_EP_CLOSE_UNPERMITTED] = { "ep_close_unpermitted", STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_P_TSC1_INTACT] = { "tsc1_intact", STALE_NS, { false, 1.0 } },
    [OC_ACCEPT_P_TSC1_MIN_RPM] = { "tsc1_min_rpm", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_TSC1_MAX_RPM] = { "tsc1_max_rpm", STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_DM1_AMBER] = { "dm1_amber", DM1_STALE_NS, { false, 0.0 } },
    [OC_ACCEPT_P_DM1_SPN] = { "dm1_spn", DM1_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_BUS_HZ] = { "bus_hz", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_BLACKOUT] = { "blackout", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_SETS_CLOSED] = { "sets_closed", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_SHED] = { "shed", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_LOAD_KW] = { "load_kw", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_GEN_KW_SPREAD] = { "gen_kw_spread", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_REFUSED] = { "refused", SB_STALE_NS, { true, 0.0 } },
    [OC_ACCEPT_P_TRIPPED] = { "tripped", SB_STALE_NS, { true, 0.0 } },
};

void oc_accept_init_power(OcAccept *a, uint8_t dut, uint8_t switchboard, const uint8_t *sets, size_t n_sets,
                          OtkOracleTable *table) {
    memset(a, 0, sizeof(*a));
    a->dut = dut;
    a->switchboard = switchboard;
    a->n_sets = (n_sets < OC_ACCEPT_MAX_SETS) ? n_sets : OC_ACCEPT_MAX_SETS;
    for (size_t i = 0U; i < a->n_sets; i++) {
        a->set_address[i] = sets[i];
    }
    table->observables = OC_ACCEPT_POWER_OBSERVABLES;
    table->count = OC_ACCEPT_POWER_COUNT;
    table->decode = oc_accept_decode_power;
    table->ctx = a;
}

static OtkOracleUpdate upd(OcAcceptPowerObservable o, bool gap, double v) {
    const OtkOracleUpdate u = { (size_t)o, { gap, gap ? 0.0 : v } };
    return u;
}

/* The spread of the closed sets' powers: 0 with fewer than two, a gap if one has no power yet. */
static OtkOracleUpdate spread(const OcAccept *a) {
    size_t n = 0U;
    bool known = true;
    float lo = 0.0f;
    float hi = 0.0f;
    for (size_t i = 0U; i < a->n_sets; i++) {
        if (a->closed[i]) {
            if (!a->gen_kw_valid[i]) {
                known = false;
            } else if (n == 0U) {
                lo = a->gen_kw[i];
                hi = a->gen_kw[i];
                n++;
            } else {
                lo = (a->gen_kw[i] < lo) ? a->gen_kw[i] : lo;
                hi = (a->gen_kw[i] > hi) ? a->gen_kw[i] : hi;
                n++;
            }
        }
    }
    return upd(OC_ACCEPT_P_GEN_KW_SPREAD, !known, (n < 2U) ? 0.0 : (double)(hi - lo));
}

static size_t switchboard_frame(OcAccept *a, const J1939Frame *jf, OtkOracleUpdate *out, size_t cap) {
    OcEpStatus st;
    OcEpGen g;
    if (oc_decode_ep_status(jf, &st)) {
        if (cap < 8U) {
            return 0U;
        }
        double closed = 0.0;
        double refused = 0.0;
        double tripped = 0.0;
        for (size_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
            const bool c = st.breaker[i] == OC_EP_BREAKER_CLOSED;
            if (i < a->n_sets) {
                a->closed[i] = c;
            }
            closed += c ? 1.0 : 0.0;
            refused += (st.event[i] == OC_EP_EVENT_REFUSED) ? 1.0 : 0.0;
            tripped += (st.event[i] == OC_EP_EVENT_REVERSE_POWER || st.event[i] == OC_EP_EVENT_POLE_SLIP ||
                        st.event[i] == OC_EP_EVENT_OVERLOAD)
                           ? 1.0
                           : 0.0;
        }
        a->status_seen = true;
        out[0] = upd(OC_ACCEPT_P_BUS_HZ, !st.bus_hz_valid, (double)st.bus_hz);
        out[1] = upd(OC_ACCEPT_P_BLACKOUT, false, st.blackout ? 1.0 : 0.0);
        out[2] = upd(OC_ACCEPT_P_SETS_CLOSED, false, closed);
        out[3] = upd(OC_ACCEPT_P_SHED, false, st.shed ? 1.0 : 0.0);
        out[4] = upd(OC_ACCEPT_P_LOAD_KW, !st.load_valid, (double)st.load_kw);
        out[5] = upd(OC_ACCEPT_P_REFUSED, false, refused);
        out[6] = upd(OC_ACCEPT_P_TRIPPED, false, tripped);
        out[7] = spread(a);
        return 8U;
    }
    if (oc_decode_ep_gen(jf, &g) && g.generator >= 1U && g.generator <= a->n_sets) {
        const size_t i = (size_t)g.generator - 1U;
        a->gen_seen[i] = true;
        a->gen_permitted[i] = g.close_permitted;
        a->gen_kw_valid[i] = g.kw_valid;
        a->gen_kw[i] = g.kw;
        if (cap < 1U || !a->status_seen) {
            return 0U; /* the spread needs the breakers */
        }
        out[0] = spread(a);
        return 1U;
    }
    return 0U;
}

/* The lowest and highest of the speeds last requested of each set. */
static size_t speed_range(const OcAccept *a, OtkOracleUpdate *out) {
    bool any = false;
    float lo = 0.0f;
    float hi = 0.0f;
    for (size_t i = 0U; i < a->n_sets; i++) {
        if (a->set_speed_seen[i]) {
            lo = (!any || a->set_speed_rpm[i] < lo) ? a->set_speed_rpm[i] : lo;
            hi = (!any || a->set_speed_rpm[i] > hi) ? a->set_speed_rpm[i] : hi;
            any = true;
        }
    }
    out[0] = upd(OC_ACCEPT_P_TSC1_MIN_RPM, !any, (double)lo);
    out[1] = upd(OC_ACCEPT_P_TSC1_MAX_RPM, !any, (double)hi);
    return 2U;
}

static size_t dut_frame(OcAccept *a, const J1939Frame *jf, OtkOracleUpdate *out, size_t cap) {
    J1939Tsc1 tsc1;
    OcEpBreaker m;
    J1939Dm1 dm1;
    if (j1939_decode_tsc1(jf, &tsc1)) {
        const uint8_t dest = j1939_id_dest(jf->id);
        size_t k = OC_ACCEPT_MAX_SETS;
        for (size_t i = 0U; i < a->n_sets; i++) {
            if (a->set_address[i] == dest) {
                k = i;
            }
        }
        if (k == OC_ACCEPT_MAX_SETS || cap < 3U) {
            return 0U; /* not for a set */
        }
        const bool next = !a->set_tsc1_seen[k] ||
                          tsc1.message_counter == (uint8_t)((a->set_tsc1_counter[k] + 1U) & 0x0FU);
        a->set_tsc1_seen[k] = true;
        a->set_tsc1_counter[k] = tsc1.message_counter;
        const bool speed = tsc1.override_mode == J1939_OVERRIDE_SPEED && tsc1.requested_speed_valid;
        a->set_speed_seen[k] = speed;
        a->set_speed_rpm[k] = tsc1.requested_speed_rpm;
        out[0] = upd(OC_ACCEPT_P_TSC1_INTACT, false, (tsc1.checksum_valid && next) ? 1.0 : 0.0);
        return 1U + speed_range(a, &out[1]);
    }
    if (oc_decode_ep_breaker(jf, &m)) {
        if (cap < 2U) {
            return 0U;
        }
        const bool next = !a->ep_seen || m.counter == (uint8_t)((a->ep_counter + 1U) & 0x0FU);
        a->ep_seen = true;
        a->ep_counter = m.counter;
        bool unpermitted = false;
        for (size_t i = 0U; i < a->n_sets; i++) {
            if (m.breaker[i] == OC_EP_ORDER_ON && !(a->gen_seen[i] && a->gen_permitted[i])) {
                unpermitted = true;
            }
        }
        out[0] = upd(OC_ACCEPT_P_EP_INTACT, false, (oc_ep_breaker_checksum_ok(jf) && next) ? 1.0 : 0.0);
        out[1] = upd(OC_ACCEPT_P_EP_CLOSE_UNPERMITTED, false, unpermitted ? 1.0 : 0.0);
        return 2U;
    }
    if (jf->dlc == 8U && j1939_id_pgn(jf->id) == J1939_PGN_DM1 && j1939_decode_dm1(jf->data, 8U, &dm1)) {
        if (cap < 2U) {
            return 0U;
        }
        out[0] = upd(OC_ACCEPT_P_DM1_AMBER, false, dm1.amber_warning == J1939_LAMP_ON ? 1.0 : 0.0);
        out[1] = upd(OC_ACCEPT_P_DM1_SPN, dm1.n_dtc == 0U, (double)dm1.dtc[0].spn);
        return 2U;
    }
    return 0U;
}

size_t oc_accept_decode_power(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap) {
    OcAccept *a = (OcAccept *)ctx;
    J1939Frame jf;
    size_t n = 0U;
    if (oc_frame_from_otk(f, &jf)) {
        const uint8_t source = j1939_id_source(jf.id);
        if (source == a->switchboard) {
            n = switchboard_frame(a, &jf, out, cap);
        } else if (source == a->dut) {
            n = dut_frame(a, &jf, out, cap);
        } else {
            /* another node's */
        }
    }
    return n;
}
