/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_ep_msgs.c
 * @brief open-crank's power management interface (not SAE J1939). See
 *        oc_ep_msgs.h.
 */

#include <opencrank/oc_ep_msgs.h>

#include "j1939_scaling.h"

#define EP_KW_RES 0.5f
#define EP_KW_OFFSET (-16000.0f)
#define EP_HZ_RES 0.01f
#define EP_SLIP_RES 0.001f
#define EP_SLIP_OFFSET (-32.0f)
#define EP_ANGLE_RES 0.01f
#define EP_ANGLE_OFFSET (-180.0f)

/* A two-bit flag: 00 off, 01 on. */
static uint8_t ep_flag(bool on, uint8_t shift) {
    return (uint8_t)((on ? 0x01U : 0x00U) << shift);
}

static bool ep_flag_on(uint8_t byte, uint8_t shift) {
    return ((uint8_t)(byte >> shift) & 0x03U) == 0x01U;
}

/* Raw fields to their enumerations; anything not defined reads as "no order" or "not available". */
static OcEpOrder ep_order(uint8_t raw) {
    OcEpOrder o;
    switch (raw) {
    case 0U:
        o = OC_EP_ORDER_OFF;
        break;
    case 1U:
        o = OC_EP_ORDER_ON;
        break;
    default:
        o = OC_EP_ORDER_NONE;
        break;
    }
    return o;
}

static OcEpBreakerState ep_breaker_state(uint8_t raw) {
    OcEpBreakerState s;
    switch (raw) {
    case 0U:
        s = OC_EP_BREAKER_OPEN;
        break;
    case 1U:
        s = OC_EP_BREAKER_CLOSED;
        break;
    case 2U:
        s = OC_EP_BREAKER_CLOSING;
        break;
    default:
        s = OC_EP_BREAKER_NA;
        break;
    }
    return s;
}

static OcEpEvent ep_event(uint8_t raw) {
    OcEpEvent e;
    switch (raw) {
    case 0U:
        e = OC_EP_EVENT_NONE;
        break;
    case 1U:
        e = OC_EP_EVENT_REFUSED;
        break;
    case 2U:
        e = OC_EP_EVENT_REVERSE_POWER;
        break;
    case 3U:
        e = OC_EP_EVENT_POLE_SLIP;
        break;
    case 4U:
        e = OC_EP_EVENT_OVERLOAD;
        break;
    default:
        e = OC_EP_EVENT_NA;
        break;
    }
    return e;
}

/* Generator i's two-bit field in a byte of four: bits 2i .. 2i+1. */
static uint8_t two_bits(uint8_t value, uint32_t i) {
    return (uint8_t)((uint8_t)(value & 0x03U) << (2U * i));
}

static uint8_t two_bits_of(uint8_t byte, uint32_t i) {
    return (uint8_t)((uint8_t)(byte >> (2U * i)) & 0x03U);
}

void oc_encode_ep_breaker(const OcEpBreaker *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_EP_BREAKER, J1939_ADDR_GLOBAL, src));
    uint8_t orders = 0U;
    uint8_t sets = 0U;
    for (uint32_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        orders = (uint8_t)(orders | two_bits((uint8_t)m->breaker[i], i));
        sets = (uint8_t)(sets | two_bits((uint8_t)m->set[i], i));
    }
    f->data[0] = orders;
    f->data[1] = (uint8_t)(0xFCU | two_bits((uint8_t)m->shed, 0U));
    f->data[2] = sets;
    const uint8_t counter = (uint8_t)(m->counter & 0x0FU);
    f->data[7] = counter;
    const uint8_t checksum = j1939_tsc1_checksum(f, counter);
    f->data[7] = (uint8_t)(counter | (uint8_t)(checksum << 4));
}

bool oc_decode_ep_breaker(const J1939Frame *f, OcEpBreaker *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_EP_BREAKER); /* the output is touched only for our PGN */
    if (ours) {
        for (uint32_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
            m->breaker[i] = ep_order(two_bits_of(f->data[0], i));
            m->set[i] = ep_order(two_bits_of(f->data[2], i));
        }
        m->shed = ep_order(two_bits_of(f->data[1], 0U));
        m->counter = (uint8_t)(f->data[7] & 0x0FU);
    }
    return ours;
}

bool oc_ep_breaker_checksum_ok(const J1939Frame *f) {
    const uint8_t counter = (uint8_t)(f->data[7] & 0x0FU);
    const uint8_t received = (uint8_t)(f->data[7] >> 4);
    return j1939_tsc1_checksum(f, counter) == received;
}

void oc_encode_ep_status(const OcEpStatus *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_EP_STATUS, J1939_ADDR_GLOBAL, src));
    if (m->bus_hz_valid) {
        j1939_put_u16(&f->data[0], j1939_to_u16(m->bus_hz, EP_HZ_RES, 0.0f));
    }
    uint8_t breakers = 0U;
    for (uint32_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
        breakers = (uint8_t)(breakers | two_bits((uint8_t)m->breaker[i], i));
    }
    f->data[2] = breakers;
    f->data[3] = (uint8_t)(0xC0U | ep_flag(m->blackout, 0U) | ep_flag(m->shed, 2U) | ep_flag(m->overload, 4U));
    if (m->load_valid) {
        j1939_put_u16(&f->data[4], j1939_to_u16(m->load_kw, EP_KW_RES, EP_KW_OFFSET));
    }
    f->data[6] = (uint8_t)(((uint8_t)m->event[0] & 0x0FU) | (uint8_t)(((uint8_t)m->event[1] & 0x0FU) << 4));
    f->data[7] = (uint8_t)(((uint8_t)m->event[2] & 0x0FU) | (uint8_t)(((uint8_t)m->event[3] & 0x0FU) << 4));
}

bool oc_decode_ep_status(const J1939Frame *f, OcEpStatus *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_EP_STATUS); /* the output is touched only for our PGN */
    if (ours) {
        m->bus_hz_valid = j1939_from_u16(j1939_get_u16(&f->data[0]), EP_HZ_RES, 0.0f, &m->bus_hz);
        for (uint32_t i = 0U; i < OC_EP_MAX_GENERATORS; i++) {
            m->breaker[i] = ep_breaker_state(two_bits_of(f->data[2], i));
        }
        m->blackout = ep_flag_on(f->data[3], 0U);
        m->shed = ep_flag_on(f->data[3], 2U);
        m->overload = ep_flag_on(f->data[3], 4U);
        m->load_valid = j1939_from_u16(j1939_get_u16(&f->data[4]), EP_KW_RES, EP_KW_OFFSET, &m->load_kw);
        m->event[0] = ep_event((uint8_t)(f->data[6] & 0x0FU));
        m->event[1] = ep_event((uint8_t)(f->data[6] >> 4));
        m->event[2] = ep_event((uint8_t)(f->data[7] & 0x0FU));
        m->event[3] = ep_event((uint8_t)(f->data[7] >> 4));
    }
    return ours;
}

void oc_encode_ep_gen(const OcEpGen *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_EP_GEN, J1939_ADDR_GLOBAL, src));
    f->data[0] = m->generator;
    if (m->kw_valid) {
        j1939_put_u16(&f->data[1], j1939_to_u16(m->kw, EP_KW_RES, EP_KW_OFFSET));
    }
    if (m->slip_valid) {
        j1939_put_u16(&f->data[3], j1939_to_u16(m->slip_hz, EP_SLIP_RES, EP_SLIP_OFFSET));
    }
    if (m->angle_valid) {
        j1939_put_u16(&f->data[5], j1939_to_u16(m->angle_deg, EP_ANGLE_RES, EP_ANGLE_OFFSET));
    }
    f->data[7] = (uint8_t)(0xFCU | ep_flag(m->close_permitted, 0U));
}

bool oc_decode_ep_gen(const J1939Frame *f, OcEpGen *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_EP_GEN); /* the output is touched only for our PGN */
    if (ours) {
        m->generator = f->data[0];
        m->kw_valid = j1939_from_u16(j1939_get_u16(&f->data[1]), EP_KW_RES, EP_KW_OFFSET, &m->kw);
        m->slip_valid = j1939_from_u16(j1939_get_u16(&f->data[3]), EP_SLIP_RES, EP_SLIP_OFFSET, &m->slip_hz);
        m->angle_valid = j1939_from_u16(j1939_get_u16(&f->data[5]), EP_ANGLE_RES, EP_ANGLE_OFFSET, &m->angle_deg);
        m->close_permitted = ep_flag_on(f->data[7], 0U);
    }
    return ours;
}
