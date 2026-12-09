/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_crane_msgs.h
 * @brief open-crank's crane messages (v0.9). NOT part of SAE J1939: open-crank's
 *        own design, sent only on the machine crane (docs/bus-interface.md).
 *
 * - OC_CRANE_LEVERS: the operator's two 4-way levers, four signed axes, sent
 *   by the bench. Master switch 1: Y hoist, X luff; master switch 2: Y
 *   telescope, X slew (LTM 1130-5.1 operating instructions, BAL 4.01). Signs:
 *   > 0 raises the hook, raises the boom, extends it, slews anticlockwise.
 * - OC_CRANE_VALVES: the machine controller's four signed spool commands, and
 *   its load moment limiter's utilisation and state. The pump's command stays
 *   in OC_PUMP_CMD (oc_msgs.h).
 * - OC_CRANE_SENSORS: the crane's sensors, sent by the bench: the slewing and
 *   luffing angles, the boom's length, the rope paid out and the luffing
 *   cylinder's pressure, from which a load moment limiter computes the load
 *   and the radius itself (BAL 4.02 §1.1).
 *
 * All three use J1939's 29-bit framing in the Proprietary B range (PDU2,
 * broadcast), as OC_ME_* and OC_EP_*. Fields of 12 bits are packed least
 * significant bit first; a field of all ones is "not available", and a raw
 * value above J1939's valid range for its width (0xFAF, 0xFAFF) decodes as
 * not available. Unused bits are ones.
 *
 * This header's functions are those the machine controller uses (decoding
 * the levers and the sensors, encoding the valves); the bench's half of the
 * codec is in sim/ (opencrank/runtime/crane_bus.h).
 *
 * API (docs/api.md): every declaration in this header is part of open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 */

#ifndef OPEN_CRANK_OC_CRANE_MSGS_H
#define OPEN_CRANK_OC_CRANE_MSGS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>

#define OC_PGN_CRANE_LEVERS 0x0FF50U  /**< Proprietary B, group extension 0x50 */
#define OC_PGN_CRANE_VALVES 0x0FF51U  /**< Proprietary B, group extension 0x51 */
#define OC_PGN_CRANE_SENSORS 0x0FF52U /**< Proprietary B, group extension 0x52 */

/** @brief The four axes, in the order of the messages: hoist, luff, telescope, slew. */
#define OC_CRANE_AXES 4U

/* OC_CRANE_LEVERS: four 16-bit axes, bytes 0-1 hoist ... bytes 6-7 slew. */
#define OC_CRANE_LEVER_RES 0.01f     /**< %/bit */
#define OC_CRANE_LEVER_OFFSET -320.0f /**< % */

/* OC_CRANE_VALVES: four 12-bit spools (bits 0-47), the utilisation (byte 6), the state (bits 56-57). */
#define OC_CRANE_SPOOL_RES 0.05f      /**< %/bit */
#define OC_CRANE_SPOOL_OFFSET -100.0f /**< % */
#define OC_CRANE_UTIL_RES 0.5f        /**< %/bit, 0 .. 125 % */

/* OC_CRANE_SENSORS: slew 16 bits (0-15), luff 12 (16-27), boom 12 (28-39), rope 12 (40-51), cylinder 12 (52-63). */
#define OC_CRANE_SLEW_RES 0.01f       /**< °/bit, 0 .. 360 */
#define OC_CRANE_LUFF_RES 0.025f      /**< °/bit */
#define OC_CRANE_LUFF_OFFSET -5.0f    /**< ° */
#define OC_CRANE_BOOM_RES 0.02f       /**< m/bit */
#define OC_CRANE_ROPE_RES 0.1f        /**< m/bit */
#define OC_CRANE_CYLINDER_RES 0.1f    /**< bar/bit */

/** @brief The largest valid raw value of a 12-bit field (J1939's range for its width). */
#define OC_CRANE_U12_MAX_VALID 0xFAFU

/** @brief The load moment limiter's state, two bits in OC_CRANE_VALVES. */
typedef enum {
    OC_CRANE_LMB_NORMAL = 0,  /**< below the warning */
    OC_CRANE_LMB_WARNING = 1, /**< 90 % or more: the yellow light (BAL 4.01) */
    OC_CRANE_LMB_STOP = 2,    /**< 100 % or more: the movements that increase the load moment are cut */
    OC_CRANE_LMB_NA = 3       /**< not available */
} OcCraneLmbState;

/** @brief The operator's levers [%], each -100 .. 100. */
typedef struct {
    bool valid[OC_CRANE_AXES];      /**< per axis; false: not available */
    float lever_pct[OC_CRANE_AXES]; /**< per axis, in OC_CRANE_AXES order */
} OcCraneLevers;

/** @brief The controller's spool commands [%] and its load moment limiter. */
typedef struct {
    bool valid[OC_CRANE_AXES];      /**< per axis; false: sent as not available */
    float spool_pct[OC_CRANE_AXES]; /**< per axis, -100 .. 100 %, in OC_CRANE_AXES order */
    bool utilisation_valid;         /**< false: sent as not available */
    float utilisation_pct;          /**< the load moment limiter's utilisation, 0 .. 125 % */
    OcCraneLmbState lmb;            /**< the limiter's state */
} OcCraneValves;

/** @brief The crane's sensors. */
typedef struct {
    bool slew_valid;     /**< false: not available */
    float slew_deg;      /**< slewing angle, 0 .. 360 degrees */
    bool luff_valid;     /**< false: not available */
    float luff_deg;      /**< luffing angle, degrees */
    bool boom_valid;     /**< false: not available */
    float boom_m;        /**< the boom's length, m */
    bool rope_valid;     /**< false: not available */
    float rope_m;        /**< rope paid out, m */
    bool cylinder_valid; /**< false: not available */
    float cylinder_bar;  /**< the luffing cylinder's pressure, bar */
} OcCraneSensors;

/** @name The controller's half of the codec
 * A decoder returns false, and leaves @p m untouched, unless @p f has 8 bytes
 * and the message's PGN. The encoder fills @p f, broadcast from @p src.
 * @{ */
bool oc_decode_crane_levers(const J1939Frame *f, OcCraneLevers *m);              /**< OC_CRANE_LEVERS */
void oc_encode_crane_valves(const OcCraneValves *m, uint8_t src, J1939Frame *f); /**< OC_CRANE_VALVES */
bool oc_decode_crane_sensors(const J1939Frame *f, OcCraneSensors *m);            /**< OC_CRANE_SENSORS */
/** @} */

#endif /* OPEN_CRANK_OC_CRANE_MSGS_H */
