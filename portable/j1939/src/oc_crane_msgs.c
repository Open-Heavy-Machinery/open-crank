/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_crane_msgs.c
 * @brief open-crank's crane messages (not SAE J1939), the controller's half. See oc_crane_msgs.h.
 */

#include <opencrank/oc_crane_msgs.h>

#include "j1939_scaling.h"

/* A field of @p len bits from bit @p start, least significant bit first. */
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

/* A 12-bit field: the physical value, or false if not available. */
static bool from_u12(uint32_t raw, float resolution, float offset, float *value) {
    bool valid = false;
    if (raw <= OC_CRANE_U12_MAX_VALID) {
        *value = ((float)raw * resolution) + offset;
        valid = true;
    } else {
        *value = 0.0f;
    }
    return valid;
}

static uint32_t to_u12(float value, float resolution, float offset) {
    const float raw = j1939_clampf((value - offset) / resolution, 0.0f, (float)OC_CRANE_U12_MAX_VALID);
    return (uint32_t)(raw + 0.5f);
}

bool oc_decode_crane_levers(const J1939Frame *f, OcCraneLevers *m) {
    bool ours = false;
    if (j1939_frame_is(f, OC_PGN_CRANE_LEVERS)) {
        for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
            m->valid[i] = j1939_from_u16(j1939_get_u16(&f->data[2U * i]), OC_CRANE_LEVER_RES, OC_CRANE_LEVER_OFFSET,
                                         &m->lever_pct[i]);
        }
        ours = true;
    }
    return ours;
}

void oc_encode_crane_valves(const OcCraneValves *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_CRANE_VALVES, J1939_ADDR_GLOBAL, src));
    for (uint32_t i = 0U; i < OC_CRANE_AXES; i++) {
        if (m->valid[i]) {
            put_bits(f->data, 12U * i, 12U, to_u12(m->spool_pct[i], OC_CRANE_SPOOL_RES, OC_CRANE_SPOOL_OFFSET));
        }
    }
    if (m->utilisation_valid) {
        f->data[6] = j1939_to_u8(m->utilisation_pct, OC_CRANE_UTIL_RES, 0.0f);
    }
    put_bits(f->data, 56U, 2U, (uint32_t)m->lmb & 0x03U);
}

bool oc_decode_crane_sensors(const J1939Frame *f, OcCraneSensors *m) {
    bool ours = false;
    if (j1939_frame_is(f, OC_PGN_CRANE_SENSORS)) {
        m->slew_valid = j1939_from_u16(j1939_get_u16(&f->data[0]), OC_CRANE_SLEW_RES, 0.0f, &m->slew_deg);
        m->luff_valid = from_u12(get_bits(f->data, 16U, 12U), OC_CRANE_LUFF_RES, OC_CRANE_LUFF_OFFSET, &m->luff_deg);
        m->boom_valid = from_u12(get_bits(f->data, 28U, 12U), OC_CRANE_BOOM_RES, 0.0f, &m->boom_m);
        m->rope_valid = from_u12(get_bits(f->data, 40U, 12U), OC_CRANE_ROPE_RES, 0.0f, &m->rope_m);
        m->cylinder_valid = from_u12(get_bits(f->data, 52U, 12U), OC_CRANE_CYLINDER_RES, 0.0f, &m->cylinder_bar);
        ours = true;
    }
    return ours;
}
