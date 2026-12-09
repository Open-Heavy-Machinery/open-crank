/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_ep_msgs.h
 * @brief open-crank's interface between a power management system and the
 *        main switchboard (v0.7). NOT part of SAE J1939: no public source
 *        read gives the generator-set messages' resolutions, so this one is
 *        open-crank's own design (docs/bus-interface.md).
 *
 * The device under test is the power management system (PMS); it commands
 * each generator set's engine with J1939's TSC1, and the switchboard with:
 *
 * - OC_EP_BREAKER: the PMS's orders to the switchboard, sent when it has
 *   one: close or open each generator's breaker, shed or restore the
 *   non-essential load, start or stop each generator set (the switchboard
 *   wires that order to the set's local panel, v0.7 step 4), with a message
 *   counter and checksum (the TSC1 lesson: a corrupted order must be
 *   refused, not obeyed).
 * - OC_EP_STATUS: the switchboard's state: bus frequency, each breaker's
 *   state and last event, the shed state, blackout and overload, the load.
 * - OC_EP_GEN: one generator's measurements: its active power, and its slip
 *   and phase angle against the bus for the synchronism check.
 *
 * All three use J1939's 29-bit framing in the Proprietary B range (PDU2,
 * broadcast), as OC_ME_* (oc_me_msgs.h). Unused bytes and fields are
 * 0xFF / all ones.
 *
 * API (docs/api.md): every declaration in this header is part of open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 */

#ifndef OPEN_CRANK_OC_EP_MSGS_H
#define OPEN_CRANK_OC_EP_MSGS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>

#define OC_PGN_EP_BREAKER 0x0FF40U /**< Proprietary B, group extension 0x40 */
#define OC_PGN_EP_STATUS 0x0FF41U  /**< Proprietary B, group extension 0x41 */
#define OC_PGN_EP_GEN 0x0FF42U     /**< Proprietary B, group extension 0x42 */

/** @brief The generators one switchboard reports and takes orders for. */
#define OC_EP_MAX_GENERATORS 4U

/** @brief A two-bit order: OFF opens a breaker, restores the load or stops a set; ON closes, sheds or starts. */
typedef enum {
    OC_EP_ORDER_OFF = 0,
    OC_EP_ORDER_ON = 1,
    OC_EP_ORDER_NONE = 3 /**< no order: the switchboard leaves it as it is */
} OcEpOrder;

/** @brief A breaker's state, two bits in OC_EP_STATUS. */
typedef enum {
    OC_EP_BREAKER_OPEN = 0,
    OC_EP_BREAKER_CLOSED = 1,
    OC_EP_BREAKER_CLOSING = 2,
    OC_EP_BREAKER_NA = 3 /**< no such generator */
} OcEpBreakerState;

/** @brief The last thing that happened to a breaker, four bits in OC_EP_STATUS. */
typedef enum {
    OC_EP_EVENT_NONE = 0,
    OC_EP_EVENT_REFUSED = 1,       /**< a close outside the synchronism window */
    OC_EP_EVENT_REVERSE_POWER = 2, /**< opened by reverse power */
    OC_EP_EVENT_POLE_SLIP = 3,     /**< opened: more than 90 degrees from the bus (the model's limit) */
    OC_EP_EVENT_OVERLOAD = 4,      /**< opened by the overload trip */
    OC_EP_EVENT_NA = 15
} OcEpEvent;

/**
 * @brief The PMS's orders. Byte 0: breaker orders, two bits per generator
 *        (bits 0-1 generator 1 … bits 6-7 generator 4). Byte 1 bits 0-1: the
 *        shed order. Byte 2: start (ON) or stop (OFF) orders, two bits per
 *        generator set, as byte 0. Byte 7: counter (bits 0-3) and checksum
 *        (bits 4-7), as OC_ME_TELEGRAPH's.
 */
typedef struct {
    OcEpOrder breaker[OC_EP_MAX_GENERATORS]; /**< close (ON) or open (OFF) each generator's breaker */
    OcEpOrder shed;                          /**< shed (ON) or restore (OFF) the non-essential load */
    OcEpOrder set[OC_EP_MAX_GENERATORS]; /**< start (ON) or stop (OFF) each generator set */
    uint8_t counter; /**< 0..15 */
} OcEpBreaker;

/**
 * @brief The switchboard's state. Bytes 0-1: bus frequency, 0.01 Hz/bit.
 *        Byte 2: breaker states, two bits per generator. Byte 3: blackout
 *        (bits 0-1), shed (2-3), overload (4-5). Bytes 4-5: the load,
 *        0.5 kW/bit, offset -16000 kW. Bytes 6-7: each breaker's last event,
 *        four bits per generator (byte 6 bits 0-3 generator 1 … byte 7
 *        bits 4-7 generator 4).
 */
typedef struct {
    bool bus_hz_valid;  /**< false: not available */
    float bus_hz; /**< 0 in a blackout */
    OcEpBreakerState breaker[OC_EP_MAX_GENERATORS]; /**< each generator's breaker */
    bool blackout;      /**< the bus is dead */
    bool shed;          /**< the non-essential load is shed */
    bool overload;      /**< the switchboard reports an overload */
    bool load_valid;    /**< false: not available */
    float load_kw;      /**< the load on the bus, kW */
    OcEpEvent event[OC_EP_MAX_GENERATORS]; /**< each breaker's last event */
} OcEpStatus;

/**
 * @brief One generator's measurements. Byte 0: the generator, 1..4.
 *        Bytes 1-2: active power, 0.5 kW/bit, offset -16000 kW (< 0: driven
 *        as a motor). Bytes 3-4: slip, the set's frequency minus the bus's,
 *        0.001 Hz/bit, offset -32 Hz. Bytes 5-6: phase angle, the set's minus
 *        the bus's, 0.01 deg/bit, offset -180 deg. Slip and angle are "not
 *        available" on a dead bus. Byte 7 bits 0-1: the switchboard would
 *        accept a close order now.
 */
typedef struct {
    uint8_t generator; /**< 1..OC_EP_MAX_GENERATORS */
    bool kw_valid;        /**< false: not available */
    float kw;             /**< active power, kW; < 0: driven as a motor */
    bool slip_valid;      /**< false: not available (a dead bus) */
    float slip_hz;        /**< the set's frequency minus the bus's */
    bool angle_valid;     /**< false: not available (a dead bus) */
    float angle_deg;      /**< the set's phase angle minus the bus's */
    bool close_permitted; /**< the switchboard would accept a close order now */
} OcEpGen;

/** @brief Encodes OC_EP_BREAKER, with @c counter and the checksum in byte 7. */
void oc_encode_ep_breaker(const OcEpBreaker *m, uint8_t src, J1939Frame *f);
/** @brief Decodes the fields; @return false if the frame is not OC_EP_BREAKER. Says nothing about the checksum. */
bool oc_decode_ep_breaker(const J1939Frame *f, OcEpBreaker *m);
/** @brief True when byte 7's checksum matches the frame's bytes, counter and identifier. */
bool oc_ep_breaker_checksum_ok(const J1939Frame *f);

/** @name The switchboard's messages
 * An encoder fills @p f, broadcast from @p src; a decoder returns false, and
 * leaves @p m untouched, unless @p f has 8 bytes and the message's PGN.
 * @{ */
void oc_encode_ep_status(const OcEpStatus *m, uint8_t src, J1939Frame *f); /**< OC_EP_STATUS */
bool oc_decode_ep_status(const J1939Frame *f, OcEpStatus *m);              /**< OC_EP_STATUS */

void oc_encode_ep_gen(const OcEpGen *m, uint8_t src, J1939Frame *f); /**< OC_EP_GEN */
bool oc_decode_ep_gen(const J1939Frame *f, OcEpGen *m);              /**< OC_EP_GEN */
/** @} */

#endif /* OPEN_CRANK_OC_EP_MSGS_H */
