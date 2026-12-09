/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_me_msgs.h
 * @brief open-crank's control interface for the two-stroke engine (v0.6).
 *        NOT part of SAE J1939, and NOT MAN's or Mitsui's: a real ME
 *        engine control system's interface is proprietary, so this one is
 *        open-crank's own design, "ME-style" only in what it carries.
 *
 * The device under test is the bridge's remote control (the propulsion
 * controller); the simulated engine control system answers it:
 *
 * - OC_ME_TELEGRAPH: the remote control's order to the engine, a signed
 *   speed (ahead > 0, astern < 0, 0 = stop) and a fault reset, with a
 *   message counter and checksum (the TSC1 lesson: a corrupted order must
 *   be refused, not obeyed).
 * - OC_ME_STATUS: the engine's state: signed speed, fuel index, starting-
 *   air pressure, its state, who controls it, and its alarms.
 * - OC_ME_BRIDGE: the bridge lever, sent by the bench. Stands in for the
 *   lever's own wiring to the remote control.
 *
 * All three use J1939's 29-bit framing in the Proprietary B range (PDU2,
 * broadcast), so open-tick's CAN bridge, the DBC and open-rig read them as
 * they read the rest. Unused bytes and fields are 0xFF / all ones.
 *
 * API (docs/api.md): every declaration in this header is part of open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 */

#ifndef OPEN_CRANK_OC_ME_MSGS_H
#define OPEN_CRANK_OC_ME_MSGS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>

#define OC_PGN_ME_TELEGRAPH 0x0FF30U  /**< Proprietary B, group extension 0x30 */
#define OC_PGN_ME_STATUS 0x0FF31U     /**< Proprietary B, group extension 0x31 */
#define OC_PGN_ME_BRIDGE 0x0FF32U     /**< Proprietary B, group extension 0x32 */

/** Speeds: two bytes, 0.01 rpm/bit, offset -320 rpm (-320 .. +322.55 rpm). */
#define OC_ME_SPEED_RES_RPM 0.01f
#define OC_ME_SPEED_OFFSET_RPM (-320.0f) /**< rpm */

/** @brief Engine control system states, as OC_ME_STATUS reports them (byte 4, bits 0-3). */
typedef enum {
    OC_ME_STATE_OFF = 0,      /**< control system not powered */
    OC_ME_STATE_READY = 1,    /**< stopped, ready to start */
    OC_ME_STATE_STARTING = 2, /**< on start air */
    OC_ME_STATE_RUNNING = 3,  /**< firing, under the governor */
    OC_ME_STATE_STOPPING = 4, /**< fuel cut, running down (to stop or to reverse) */
    OC_ME_STATE_SHUTDOWN = 5, /**< safety shutdown, latched until stopped and reset */
    OC_ME_STATE_NA = 15
} OcMeState;

/** @brief Shutdown causes (byte 6, bits 0-3). */
typedef enum {
    OC_ME_SHUTDOWN_NONE = 0,
    OC_ME_SHUTDOWN_OVERSPEED = 1,
    OC_ME_SHUTDOWN_LUBE_OIL = 2
} OcMeShutdownCause;

/** @brief Slowdown causes (byte 6, bits 4-7). */
typedef enum {
    OC_ME_SLOWDOWN_NONE = 0,
    OC_ME_SLOWDOWN_COOLANT = 1
} OcMeSlowdownCause;

/**
 * @brief The remote control's order. Bytes 0-1: speed order. Byte 2 bits 0-1:
 *        fault reset (00 no, 01 yes). Byte 7: counter (bits 0-3, the sender
 *        adds 1 per frame, 15 wraps to 0) and checksum (bits 4-7, the algorithm
 *        of TSC1's SPN 4207, over bytes 0-6, the counter and the identifier).
 */
typedef struct {
    bool order_valid;      /**< false: not available */
    float speed_order_rpm; /**< signed: > 0 ahead, < 0 astern, 0 stop */
    bool reset;            /**< fault reset */
    uint8_t counter;       /**< 0..15 */
} OcMeTelegraph;

/**
 * @brief The engine's status. Bytes 0-1: speed. Byte 2: fuel index, 0.4 %/bit.
 *        Byte 3: starting-air pressure, 0.2 bar/bit. Byte 4: state (bits 0-3),
 *        local control (bits 4-5), blowers running (bits 6-7). Byte 5: shutdown
 *        (bits 0-1), slowdown (2-3), remote control lost (4-5), start blocked
 *        (6-7). Byte 6: shutdown cause (bits 0-3), slowdown cause (bits 4-7).
 */
typedef struct {
    bool speed_valid;     /**< false: not available */
    float speed_rpm;      /**< signed: > 0 ahead, < 0 astern */
    bool fuel_valid;      /**< false: not available */
    float fuel_index_pct; /**< fuel index, % */
    bool receiver_valid;  /**< false: not available */
    float receiver_bar;   /**< starting-air pressure, bar */
    OcMeState state;      /**< the control system's state */
    bool local_control;   /**< the engine room has taken control */
    bool blowers;         /**< the auxiliary blowers run */
    bool shutdown;        /**< a safety shutdown is active */
    bool slowdown;        /**< a slowdown is active */
    bool remote_lost;     /**< no valid order for 500 ms */
    bool start_blocked;   /**< a start failed or had no air; cleared by a stop order */
    OcMeShutdownCause shutdown_cause; /**< why, when @c shutdown */
    OcMeSlowdownCause slowdown_cause; /**< why, when @c slowdown */
} OcMeStatus;

/** @brief The bridge lever. Bytes 0-1: the lever's speed order. Byte 2 bits 0-1: fault-reset button. */
typedef struct {
    bool lever_valid;   /**< false: not available */
    float lever_rpm;    /**< the lever's signed speed order */
    bool reset_pressed; /**< the fault-reset button is pressed */
} OcMeBridge;

/** @brief Encodes OC_ME_TELEGRAPH, with @c counter and the checksum in byte 7. */
void oc_encode_me_telegraph(const OcMeTelegraph *m, uint8_t src, J1939Frame *f);
/** @brief Decodes the fields; @return false if the frame is not OC_ME_TELEGRAPH. Says nothing about the checksum. */
bool oc_decode_me_telegraph(const J1939Frame *f, OcMeTelegraph *m);
/** @brief True when byte 7's checksum matches the frame's bytes, counter and identifier. */
bool oc_me_telegraph_checksum_ok(const J1939Frame *f);

/** @name Status and bridge lever
 * An encoder fills @p f, broadcast from @p src; a decoder returns false, and
 * leaves @p m untouched, unless @p f has 8 bytes and the message's PGN.
 * @{ */
void oc_encode_me_status(const OcMeStatus *m, uint8_t src, J1939Frame *f); /**< OC_ME_STATUS */
bool oc_decode_me_status(const J1939Frame *f, OcMeStatus *m);              /**< OC_ME_STATUS */

void oc_encode_me_bridge(const OcMeBridge *m, uint8_t src, J1939Frame *f); /**< OC_ME_BRIDGE */
bool oc_decode_me_bridge(const J1939Frame *f, OcMeBridge *m);              /**< OC_ME_BRIDGE */
/** @} */

#endif /* OPEN_CRANK_OC_ME_MSGS_H */
