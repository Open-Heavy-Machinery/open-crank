/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file j1939_81.h
 * @brief SAE J1939-81 network management: the 64-bit NAME, Address Claimed,
 *        Cannot Claim, the Request for Address Claimed, and the arbitration
 *        rule. A codec only: when to claim, and what to do after losing, is
 *        the caller's (the simulated engines, the reference controller).
 *
 * Portable zone: depends only on <stdint.h> and <stdbool.h>. Every layout and
 * value is original work from public sources, cited in docs/bus-interface.md
 * ("Address claiming"); verify them against your copy of SAE J1939-81.
 *
 * The NAME is a 64-bit number, sent in the 8 data bytes of Address Claimed
 * least significant byte first. Its fields, from bit 0:
 *
 *     bits  0-20  identity number            bits 49-55  vehicle system
 *     bits 21-31  manufacturer code          bits 56-59  vehicle system instance
 *     bits 32-34  ECU instance               bits 60-62  industry group
 *     bits 35-39  function instance          bit  63     arbitrary address capable
 *     bits 40-47  function
 *     bit  48     reserved (sent as 0)
 *
 * API (docs/api.md): every declaration in this header is part of open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 */

#ifndef OPEN_CRANK_J1939_81_H
#define OPEN_CRANK_J1939_81_H

#include <stdbool.h>
#include <stdint.h>

#include <opencrank/j1939.h>

#define J1939_PGN_REQUEST 0x0EA00U         /**< Request (PGN 59904), destination-specific */
#define J1939_PGN_ADDRESS_CLAIMED 0x0EE00U /**< Address Claimed / Cannot Claim (PGN 60928) */

/** @brief Address Claimed's priority: 6, the priority open-crank sends information at. */
#define J1939_PRIORITY_ADDRESS_CLAIM J1939_PRIORITY_INFO

/** @name NAME field values open-crank uses (sources and status in docs/bus-interface.md)
 * @{ */
#define J1939_IG_CONSTRUCTION 3U /**< industry group 3: construction equipment */
#define J1939_FUNC_ENGINE 0U     /**< function 0: engine */
#define J1939_FUNC_MANAGEMENT_COMPUTER 30U /**< function 30: management computer #1 */
/** @} */

/** @brief The fields of a NAME. Values wider than their field are masked when packed. */
typedef struct {
    uint32_t identity_number;    /**< 21 bits, the manufacturer's serial number */
    uint16_t manufacturer_code;  /**< 11 bits */
    uint8_t ecu_instance;        /**< 3 bits */
    uint8_t function_instance;   /**< 5 bits */
    uint8_t function;            /**< 8 bits */
    uint8_t vehicle_system;      /**< 7 bits */
    uint8_t vehicle_system_instance; /**< 4 bits */
    uint8_t industry_group;      /**< 3 bits */
    bool arbitrary_address_capable; /**< bit 63 */
} J1939Name;

/** @brief The NAME as a number; the reserved bit 48 is 0. */
uint64_t j1939_name_pack(const J1939Name *n);

/** @brief The fields of a NAME; the reserved bit is ignored. */
void j1939_name_unpack(uint64_t name, J1939Name *n);

/**
 * @brief Arbitration: true if @p a wins an address against @p b. The lower
 *        NAME wins; a NAME does not win against itself.
 */
bool j1939_name_wins(uint64_t a, uint64_t b);

/** @brief Address Claimed: @p name claims @p src, to global, 8 bytes, NAME least significant byte first. */
void j1939_encode_address_claimed(uint64_t name, uint8_t src, J1939Frame *f);

/** @brief Cannot Claim: Address Claimed sent from the null address (0xFE) by a node without one. */
void j1939_encode_cannot_claim(uint64_t name, J1939Frame *f);

/**
 * @brief Decodes Address Claimed or Cannot Claim.
 * @param f    the frame
 * @param name the NAME
 * @param src  the address claimed, or J1939_ADDR_NULL for Cannot Claim
 * @return false (outputs untouched) unless the frame is PGN 60928 with 8 bytes
 */
bool j1939_decode_address_claimed(const J1939Frame *f, uint64_t *name, uint8_t *src);

/** @brief Request for @p pgn, from @p src to @p dest (J1939_ADDR_GLOBAL for every node): 3 bytes, PGN LSB first. */
void j1939_encode_request(uint32_t pgn, uint8_t src, uint8_t dest, J1939Frame *f);

/** @brief Decodes a Request. @return false (output untouched) unless the frame is PGN 59904 with 3 bytes. */
bool j1939_decode_request(const J1939Frame *f, uint32_t *pgn);

#endif /* OPEN_CRANK_J1939_81_H */
