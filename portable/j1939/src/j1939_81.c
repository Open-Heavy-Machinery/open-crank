/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file j1939_81.c
 * @brief SAE J1939-81: NAME, Address Claimed, Cannot Claim, Request. See j1939_81.h.
 */

#include <opencrank/j1939_81.h>

#include "j1939_scaling.h"

/* Field positions and widths of the NAME (j1939_81.h). */
#define NAME_IDENTITY_SHIFT 0U
#define NAME_IDENTITY_MASK 0x1FFFFFU
#define NAME_MANUFACTURER_SHIFT 21U
#define NAME_MANUFACTURER_MASK 0x7FFU
#define NAME_ECU_INSTANCE_SHIFT 32U
#define NAME_ECU_INSTANCE_MASK 0x07U
#define NAME_FUNCTION_INSTANCE_SHIFT 35U
#define NAME_FUNCTION_INSTANCE_MASK 0x1FU
#define NAME_FUNCTION_SHIFT 40U
#define NAME_FUNCTION_MASK 0xFFU
#define NAME_VEHICLE_SYSTEM_SHIFT 49U
#define NAME_VEHICLE_SYSTEM_MASK 0x7FU
#define NAME_VEHICLE_SYSTEM_INSTANCE_SHIFT 56U
#define NAME_VEHICLE_SYSTEM_INSTANCE_MASK 0x0FU
#define NAME_INDUSTRY_GROUP_SHIFT 60U
#define NAME_INDUSTRY_GROUP_MASK 0x07U
#define NAME_ARBITRARY_SHIFT 63U

static uint64_t field(uint64_t value, uint64_t mask, uint32_t shift) {
    return (value & mask) << shift;
}

static uint32_t get(uint64_t name, uint64_t mask, uint32_t shift) {
    return (uint32_t)((name >> shift) & mask);
}

uint64_t j1939_name_pack(const J1939Name *n) {
    uint64_t name = field(n->identity_number, NAME_IDENTITY_MASK, NAME_IDENTITY_SHIFT);
    name |= field(n->manufacturer_code, NAME_MANUFACTURER_MASK, NAME_MANUFACTURER_SHIFT);
    name |= field(n->ecu_instance, NAME_ECU_INSTANCE_MASK, NAME_ECU_INSTANCE_SHIFT);
    name |= field(n->function_instance, NAME_FUNCTION_INSTANCE_MASK, NAME_FUNCTION_INSTANCE_SHIFT);
    name |= field(n->function, NAME_FUNCTION_MASK, NAME_FUNCTION_SHIFT);
    name |= field(n->vehicle_system, NAME_VEHICLE_SYSTEM_MASK, NAME_VEHICLE_SYSTEM_SHIFT);
    name |= field(n->vehicle_system_instance, NAME_VEHICLE_SYSTEM_INSTANCE_MASK, NAME_VEHICLE_SYSTEM_INSTANCE_SHIFT);
    name |= field(n->industry_group, NAME_INDUSTRY_GROUP_MASK, NAME_INDUSTRY_GROUP_SHIFT);
    name |= field(n->arbitrary_address_capable ? 1U : 0U, 1U, NAME_ARBITRARY_SHIFT);
    return name;
}

void j1939_name_unpack(uint64_t name, J1939Name *n) {
    n->identity_number = get(name, NAME_IDENTITY_MASK, NAME_IDENTITY_SHIFT);
    n->manufacturer_code = (uint16_t)get(name, NAME_MANUFACTURER_MASK, NAME_MANUFACTURER_SHIFT);
    n->ecu_instance = (uint8_t)get(name, NAME_ECU_INSTANCE_MASK, NAME_ECU_INSTANCE_SHIFT);
    n->function_instance = (uint8_t)get(name, NAME_FUNCTION_INSTANCE_MASK, NAME_FUNCTION_INSTANCE_SHIFT);
    n->function = (uint8_t)get(name, NAME_FUNCTION_MASK, NAME_FUNCTION_SHIFT);
    n->vehicle_system = (uint8_t)get(name, NAME_VEHICLE_SYSTEM_MASK, NAME_VEHICLE_SYSTEM_SHIFT);
    n->vehicle_system_instance =
        (uint8_t)get(name, NAME_VEHICLE_SYSTEM_INSTANCE_MASK, NAME_VEHICLE_SYSTEM_INSTANCE_SHIFT);
    n->industry_group = (uint8_t)get(name, NAME_INDUSTRY_GROUP_MASK, NAME_INDUSTRY_GROUP_SHIFT);
    n->arbitrary_address_capable = get(name, 1U, NAME_ARBITRARY_SHIFT) != 0U;
}

bool j1939_name_wins(uint64_t a, uint64_t b) {
    return a < b;
}

void j1939_encode_address_claimed(uint64_t name, uint8_t src, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_ADDRESS_CLAIM, J1939_PGN_ADDRESS_CLAIMED, J1939_ADDR_GLOBAL, src));
    for (uint32_t i = 0U; i < 8U; i++) {
        const uint32_t shift = 8U * i;
        f->data[i] = (uint8_t)((name >> shift) & 0xFFU);
    }
}

void j1939_encode_cannot_claim(uint64_t name, J1939Frame *f) {
    j1939_encode_address_claimed(name, J1939_ADDR_NULL, f);
}

bool j1939_decode_address_claimed(const J1939Frame *f, uint64_t *name, uint8_t *src) {
    const bool ok = j1939_frame_is(f, J1939_PGN_ADDRESS_CLAIMED);
    if (ok) {
        uint64_t v = 0U;
        for (uint32_t i = 0U; i < 8U; i++) {
            const uint32_t shift = 8U * i;
            v |= (uint64_t)f->data[i] << shift;
        }
        *name = v;
        *src = j1939_id_source(f->id);
    }
    return ok;
}

void j1939_encode_request(uint32_t pgn, uint8_t src, uint8_t dest, J1939Frame *f) {
    j1939_frame_init(f, j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_REQUEST, dest, src));
    f->dlc = 3U;
    f->data[0] = (uint8_t)(pgn & 0xFFU);
    f->data[1] = (uint8_t)((pgn >> 8) & 0xFFU);
    f->data[2] = (uint8_t)((pgn >> 16) & 0xFFU);
}

bool j1939_decode_request(const J1939Frame *f, uint32_t *pgn) {
    const bool ok = (f->dlc == 3U) && (j1939_id_pgn(f->id) == J1939_PGN_REQUEST);
    if (ok) {
        *pgn = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8) | ((uint32_t)f->data[2] << 16);
    }
    return ok;
}
