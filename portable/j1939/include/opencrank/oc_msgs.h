/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file oc_msgs.h
 * @brief open-crank bench messages. NOT part of SAE J1939.
 *
 * In Level 1 the device under test only sees the bus, so everything the
 * machine controller exchanges with the simulated machine travels as CAN
 * frames, the same way on a laptop, in an emulator and on a real board:
 *
 * - OC_OPERATOR: the operator's controls (hand throttle, hoist lever,
 *   fault-reset button), sent by the bench. Stands in for a CAN joystick
 *   or operator panel.
 * - OC_PUMP_CMD: the hoist pump displacement command, sent by the machine
 *   controller. Stands in for the pump's proportional solenoid output.
 *
 * Both use J1939 framing in the Proprietary B range (PDU2, broadcast).
 * Scaling follows J1939 conventions; unused bytes are 0xFF.
 *
 * API (docs/api.md): every declaration in this header is part of open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 */

#ifndef OPEN_CRANK_OC_MSGS_H
#define OPEN_CRANK_OC_MSGS_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>

#define OC_PGN_OPERATOR 0x0FF20U   /**< Proprietary B, group extension 0x20 */
#define OC_PGN_PUMP_CMD 0x0FF21U   /**< Proprietary B, group extension 0x21 */

#define OC_ADDR_MACHINE_CTRL 0x27U /**< default address of the machine controller */
#define OC_ADDR_BENCH 0xFCU        /**< bench (operator panel, environment) */

/**
 * @brief Operator controls. Bytes 0-1: target engine speed, 0.125 rpm/bit.
 *        Byte 2: hoist lever, 0.4 %/bit. Byte 3 bits 0-1: fault-reset button
 *        (00 released, 01 pressed, 11 not available).
 */
typedef struct {
    bool target_speed_valid;  /**< false: not available */
    float target_speed_rpm;   /**< the hand throttle's target engine speed */
    bool hoist_demand_valid;  /**< false: not available */
    float hoist_demand_pct;   /**< the hoist lever, 0 .. 100 % */
    bool fault_reset_pressed; /**< the fault-reset button is pressed (01); released or not available: false */
} OcOperator;

/** @brief Pump displacement command. Byte 0: 0.4 %/bit. */
typedef struct {
    bool displacement_valid; /**< false: not available */
    float displacement_pct;  /**< the pump's displacement, 0 .. 100 % */
} OcPumpCmd;

/** @name Encoders and decoders
 * As in j1939.h: an encoder fills @p f, broadcast from @p src; a decoder
 * returns false, and leaves @p m untouched, unless @p f has 8 bytes and the
 * message's PGN.
 * @{ */
void oc_encode_operator(const OcOperator *m, uint8_t src, J1939Frame *f); /**< OC_OPERATOR */
bool oc_decode_operator(const J1939Frame *f, OcOperator *m);              /**< OC_OPERATOR */

void oc_encode_pump_cmd(const OcPumpCmd *m, uint8_t src, J1939Frame *f); /**< OC_PUMP_CMD */
bool oc_decode_pump_cmd(const J1939Frame *f, OcPumpCmd *m);              /**< OC_PUMP_CMD */
/** @} */

#endif /* OPEN_CRANK_OC_MSGS_H */
