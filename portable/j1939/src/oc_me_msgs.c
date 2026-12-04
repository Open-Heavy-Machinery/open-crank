/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_me_msgs.c
 * @brief open-crank's two-stroke control interface (not SAE J1939, not
 *        MAN's). See oc_me_msgs.h.
 */

#include <opencrank/oc_me_msgs.h>

#include "j1939_scaling.h"

/* A two-bit flag: 00 off, 01 on. */
static uint8_t me_flag(bool on, uint8_t shift) {
    return (uint8_t)((on ? 0x01U : 0x00U) << shift);
}

static bool me_flag_on(uint8_t byte, uint8_t shift) {
    return ((uint8_t)(byte >> shift) & 0x03U) == 0x01U;
}

/* Raw fields to their enumerations; anything not defined reads as "not available" or none. */
static OcMeState me_state(uint8_t raw) {
    OcMeState s;
    switch (raw) {
    case 0U:
        s = OC_ME_STATE_OFF;
        break;
    case 1U:
        s = OC_ME_STATE_READY;
        break;
    case 2U:
        s = OC_ME_STATE_STARTING;
        break;
    case 3U:
        s = OC_ME_STATE_RUNNING;
        break;
    case 4U:
        s = OC_ME_STATE_STOPPING;
        break;
    case 5U:
        s = OC_ME_STATE_SHUTDOWN;
        break;
    default:
        s = OC_ME_STATE_NA;
        break;
    }
    return s;
}

static OcMeShutdownCause me_shutdown_cause(uint8_t raw) {
    OcMeShutdownCause c;
    switch (raw) {
    case 1U:
        c = OC_ME_SHUTDOWN_OVERSPEED;
        break;
    case 2U:
        c = OC_ME_SHUTDOWN_LUBE_OIL;
        break;
    default:
        c = OC_ME_SHUTDOWN_NONE;
        break;
    }
    return c;
}

static OcMeSlowdownCause me_slowdown_cause(uint8_t raw) {
    return (raw == 1U) ? OC_ME_SLOWDOWN_COOLANT : OC_ME_SLOWDOWN_NONE;
}

void oc_encode_me_telegraph(const OcMeTelegraph *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_ME_TELEGRAPH, J1939_ADDR_GLOBAL, src));
    if (m->order_valid) {
        j1939_put_u16(&f->data[0], j1939_to_u16(m->speed_order_rpm, OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM));
    }
    f->data[2] = (uint8_t)(0xFCU | me_flag(m->reset, 0U));
    const uint8_t counter = (uint8_t)(m->counter & 0x0FU);
    f->data[7] = counter;
    const uint8_t checksum = j1939_tsc1_checksum(f, counter);
    f->data[7] = (uint8_t)(counter | (uint8_t)(checksum << 4));
}

bool oc_decode_me_telegraph(const J1939Frame *f, OcMeTelegraph *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_ME_TELEGRAPH); /* the output is touched only for our PGN */
    if (ours) {
        m->order_valid = j1939_from_u16(j1939_get_u16(&f->data[0]), OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM,
                                        &m->speed_order_rpm);
        m->reset = me_flag_on(f->data[2], 0U);
        m->counter = (uint8_t)(f->data[7] & 0x0FU);
    }
    return ours;
}

bool oc_me_telegraph_checksum_ok(const J1939Frame *f) {
    const uint8_t counter = (uint8_t)(f->data[7] & 0x0FU);
    const uint8_t received = (uint8_t)(f->data[7] >> 4);
    return j1939_tsc1_checksum(f, counter) == received;
}

void oc_encode_me_status(const OcMeStatus *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_CONTROL, OC_PGN_ME_STATUS, J1939_ADDR_GLOBAL, src));
    if (m->speed_valid) {
        j1939_put_u16(&f->data[0], j1939_to_u16(m->speed_rpm, OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM));
    }
    if (m->fuel_valid) {
        f->data[2] = j1939_to_u8(m->fuel_index_pct, 0.4f, 0.0f);
    }
    if (m->receiver_valid) {
        f->data[3] = j1939_to_u8(m->receiver_bar, 0.2f, 0.0f);
    }
    f->data[4] = (uint8_t)(((uint8_t)m->state & 0x0FU) | me_flag(m->local_control, 4U) | me_flag(m->blowers, 6U));
    f->data[5] = (uint8_t)(me_flag(m->shutdown, 0U) | me_flag(m->slowdown, 2U) | me_flag(m->remote_lost, 4U) |
                           me_flag(m->start_blocked, 6U));
    f->data[6] = (uint8_t)(((uint8_t)m->shutdown_cause & 0x0FU) | (uint8_t)(((uint8_t)m->slowdown_cause & 0x0FU) << 4));
}

bool oc_decode_me_status(const J1939Frame *f, OcMeStatus *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_ME_STATUS); /* the output is touched only for our PGN */
    if (ours) {
        m->speed_valid = j1939_from_u16(j1939_get_u16(&f->data[0]), OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM,
                                        &m->speed_rpm);
        m->fuel_valid = j1939_from_u8(f->data[2], 0.4f, 0.0f, &m->fuel_index_pct);
        m->receiver_valid = j1939_from_u8(f->data[3], 0.2f, 0.0f, &m->receiver_bar);
        m->state = me_state((uint8_t)(f->data[4] & 0x0FU));
        m->local_control = me_flag_on(f->data[4], 4U);
        m->blowers = me_flag_on(f->data[4], 6U);
        m->shutdown = me_flag_on(f->data[5], 0U);
        m->slowdown = me_flag_on(f->data[5], 2U);
        m->remote_lost = me_flag_on(f->data[5], 4U);
        m->start_blocked = me_flag_on(f->data[5], 6U);
        m->shutdown_cause = me_shutdown_cause((uint8_t)(f->data[6] & 0x0FU));
        m->slowdown_cause = me_slowdown_cause((uint8_t)(f->data[6] >> 4));
    }
    return ours;
}

void oc_encode_me_bridge(const OcMeBridge *m, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_INFO, OC_PGN_ME_BRIDGE, J1939_ADDR_GLOBAL, src));
    if (m->lever_valid) {
        j1939_put_u16(&f->data[0], j1939_to_u16(m->lever_rpm, OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM));
    }
    f->data[2] = (uint8_t)(0xFCU | me_flag(m->reset_pressed, 0U));
}

bool oc_decode_me_bridge(const J1939Frame *f, OcMeBridge *m) {
    const bool ours = j1939_frame_is(f, OC_PGN_ME_BRIDGE); /* the output is touched only for our PGN */
    if (ours) {
        m->lever_valid = j1939_from_u16(j1939_get_u16(&f->data[0]), OC_ME_SPEED_RES_RPM, OC_ME_SPEED_OFFSET_RPM,
                                        &m->lever_rpm);
        m->reset_pressed = me_flag_on(f->data[2], 0U);
    }
    return ours;
}
