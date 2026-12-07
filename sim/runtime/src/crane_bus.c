/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file crane_bus.c
 * @brief The bench's half of the crane messages. See crane_bus.h.
 */

#include <opencrank/runtime/crane_bus.h>

#include <math.h>

#include <opencrank/oc_msgs.h>

#define U8_MAX_VALID 250U
#define U16_MAX_VALID 0xFAFFU

static float clampf(float v, float lo, float hi) {
    if (!(v >= lo)) {
        return lo;
    }
    return (v > hi) ? hi : v;
}

static uint32_t to_raw(float value, float resolution, float offset, uint32_t max_valid) {
    return (uint32_t)(clampf((value - offset) / resolution, 0.0f, (float)max_valid) + 0.5f);
}

static void put_bits(uint8_t *d, uint32_t start, uint32_t len, uint32_t v) {
    for (uint32_t i = 0U; i < len; i++) {
        const uint32_t bit = start + i;
        const uint8_t mask = (uint8_t)(1U << (bit % 8U));
        if (((v >> i) & 1UL) != 0U) {
            d[bit / 8U] = (uint8_t)(d[bit / 8U] | mask);
        } else {
            d[bit / 8U] = (uint8_t)(d[bit / 8U] & (uint8_t)~mask);
        }
    }
}

static uint32_t get_bits(const uint8_t *d, uint32_t start, uint32_t len) {
    uint32_t v = 0U;
    for (uint32_t i = 0U; i < len; i++) {
        const uint32_t bit = start + i;
        if ((d[bit / 8U] & (uint8_t)(1U << (bit % 8U))) != 0U) {
            v |= (1UL << i);
        }
    }
    return v;
}

static void frame_init(J1939Frame *f, uint8_t priority, uint32_t pgn, uint8_t src) {
    f->id = j1939_make_id(priority, pgn, J1939_ADDR_GLOBAL, src);
    f->dlc = 8U;
    for (uint32_t i = 0U; i < 8U; i++) {
        f->data[i] = 0xFFU;
    }
}

void oc_encode_crane_levers(const OcCraneLevers *m, uint8_t src, J1939Frame *f) {
    frame_init(f, J1939_PRIORITY_INFO, OC_PGN_CRANE_LEVERS, src);
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        if (m->valid[i]) {
            put_bits(f->data, 16U * i, 16U, to_raw(m->lever_pct[i], OC_CRANE_LEVER_RES, OC_CRANE_LEVER_OFFSET,
                                                    U16_MAX_VALID));
        }
    }
}

void oc_encode_crane_sensors(const OcCraneSensors *m, uint8_t src, J1939Frame *f) {
    frame_init(f, J1939_PRIORITY_INFO, OC_PGN_CRANE_SENSORS, src);
    if (m->slew_valid) {
        put_bits(f->data, 0U, 16U, to_raw(m->slew_deg, OC_CRANE_SLEW_RES, 0.0f, U16_MAX_VALID));
    }
    if (m->luff_valid) {
        put_bits(f->data, 16U, 12U, to_raw(m->luff_deg, OC_CRANE_LUFF_RES, OC_CRANE_LUFF_OFFSET, OC_CRANE_U12_MAX_VALID));
    }
    if (m->boom_valid) {
        put_bits(f->data, 28U, 12U, to_raw(m->boom_m, OC_CRANE_BOOM_RES, 0.0f, OC_CRANE_U12_MAX_VALID));
    }
    if (m->rope_valid) {
        put_bits(f->data, 40U, 12U, to_raw(m->rope_m, OC_CRANE_ROPE_RES, 0.0f, OC_CRANE_U12_MAX_VALID));
    }
    if (m->cylinder_valid) {
        put_bits(f->data, 52U, 12U, to_raw(m->cylinder_bar, OC_CRANE_CYLINDER_RES, 0.0f, OC_CRANE_U12_MAX_VALID));
    }
}

bool oc_decode_crane_valves(const J1939Frame *f, OcCraneValves *m) {
    if (f->dlc != 8U || j1939_id_pgn(f->id) != OC_PGN_CRANE_VALVES) {
        return false;
    }
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        const uint32_t raw = get_bits(f->data, 12U * i, 12U);
        m->valid[i] = raw <= OC_CRANE_U12_MAX_VALID;
        m->spool_pct[i] = m->valid[i] ? (((float)raw * OC_CRANE_SPOOL_RES) + OC_CRANE_SPOOL_OFFSET) : 0.0f;
    }
    m->utilisation_valid = f->data[6] <= U8_MAX_VALID;
    m->utilisation_pct = m->utilisation_valid ? ((float)f->data[6] * OC_CRANE_UTIL_RES) : 0.0f;
    m->lmb = (OcCraneLmbState)get_bits(f->data, 56U, 2U);
    return true;
}

void oc_crane_sensors_of(const OcLoadCrane *c, J1939Frame *f) {
    const CraneState *s = &c->state;
    double slew = fmod(s->slew_rad * 180.0 / 3.14159265358979323846, 360.0);
    if (slew < 0.0) {
        slew += 360.0;
    }
    const OcCraneSensors se = {
        .slew_valid = true,
        .slew_deg = (float)slew,
        .luff_valid = true,
        .luff_deg = (float)(s->luff_rad * 180.0 / 3.14159265358979323846),
        .boom_valid = true,
        .boom_m = (float)s->boom_m,
        .rope_valid = true,
        .rope_m = (float)s->rope_m,
        .cylinder_valid = true,
        /* v1.1: an external crane's cylinder reads the peer's luffing moment (load_external.c) */
        .cylinder_bar = (float)(c->external ? s->cylinder_bar
                                            : crane_cylinder_bar(c->params, s->luff_rad, s->boom_m, s->hook_load_t)),
    };
    oc_encode_crane_sensors(&se, OC_ADDR_BENCH, f);
}
