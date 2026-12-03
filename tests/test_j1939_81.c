/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file test_j1939_81.c
 * @brief J1939-81 codec: NAME pack and unpack with known vectors, every
 *        field's position and width, Address Claimed, Cannot Claim, the
 *        Request for Address Claimed, arbitration, and foreign frames.
 */

#include <stdint.h>
#include <stdio.h>

#include "check.h"
#include <opencrank/j1939_81.h>

/* identity 0x12345, manufacturer 0x7FF, ECU instance 1, function instance 2,
 * engine, vehicle system 0, instance 0, construction, not arbitrary-address capable:
 * bits 0-31 0xFFE12345, byte 4 = 1 | 2 << 3 = 0x11, byte 7 = 3 << 4 = 0x30 */
static const J1939Name KNOWN = { 0x12345U, 0x7FFU, 1U, 2U, J1939_FUNC_ENGINE, 0U, 0U, J1939_IG_CONSTRUCTION, false };
#define KNOWN_NAME 0x30000011FFE12345ULL

static void test_name_known_vector(void) {
    CHECK(j1939_name_pack(&KNOWN) == KNOWN_NAME);
    J1939Name n;
    j1939_name_unpack(KNOWN_NAME, &n);
    CHECK(n.identity_number == 0x12345U && n.manufacturer_code == 0x7FFU);
    CHECK(n.ecu_instance == 1U && n.function_instance == 2U && n.function == J1939_FUNC_ENGINE);
    CHECK(n.vehicle_system == 0U && n.vehicle_system_instance == 0U);
    CHECK(n.industry_group == J1939_IG_CONSTRUCTION && !n.arbitrary_address_capable);
}

/* Each field alone at its maximum lands exactly on its bits. */
static void test_name_field_positions(void) {
    const struct {
        J1939Name n;
        uint64_t bits;
    } cases[] = {
        { { 0x1FFFFFU, 0U, 0U, 0U, 0U, 0U, 0U, 0U, false }, 0x00000000001FFFFFULL },
        { { 0U, 0x7FFU, 0U, 0U, 0U, 0U, 0U, 0U, false }, 0x00000000FFE00000ULL },
        { { 0U, 0U, 7U, 0U, 0U, 0U, 0U, 0U, false }, 0x0000000700000000ULL },
        { { 0U, 0U, 0U, 0x1FU, 0U, 0U, 0U, 0U, false }, 0x000000F800000000ULL },
        { { 0U, 0U, 0U, 0U, 0xFFU, 0U, 0U, 0U, false }, 0x0000FF0000000000ULL },
        { { 0U, 0U, 0U, 0U, 0U, 0x7FU, 0U, 0U, false }, 0x00FE000000000000ULL },
        { { 0U, 0U, 0U, 0U, 0U, 0U, 0x0FU, 0U, false }, 0x0F00000000000000ULL },
        { { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 7U, false }, 0x7000000000000000ULL },
        { { 0U, 0U, 0U, 0U, 0U, 0U, 0U, 0U, true }, 0x8000000000000000ULL },
    };
    for (size_t i = 0U; i < sizeof(cases) / sizeof(cases[0]); i++) {
        CHECK(j1939_name_pack(&cases[i].n) == cases[i].bits);
        J1939Name back;
        j1939_name_unpack(cases[i].bits, &back);
        CHECK(j1939_name_pack(&back) == cases[i].bits);
    }
}

/* Values wider than their field are masked, never spill into the next one;
 * the reserved bit 48 is never set, and ignored when read. */
static void test_name_masks_and_reserved(void) {
    const J1939Name wide = { 0xFFFFFFFFU, 0xFFFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, true };
    CHECK(j1939_name_pack(&wide) == 0xFFFEFFFFFFFFFFFFULL);
    J1939Name n;
    j1939_name_unpack(KNOWN_NAME | (1ULL << 48), &n);
    CHECK(j1939_name_pack(&n) == KNOWN_NAME);
}

static void test_arbitration(void) {
    CHECK(j1939_name_wins(1U, 2U));
    CHECK(!j1939_name_wins(2U, 1U));
    CHECK(!j1939_name_wins(KNOWN_NAME, KNOWN_NAME));
    /* the arbitrary-address-capable bit is the most significant: a capable node loses to one that is not */
    J1939Name capable = KNOWN;
    capable.arbitrary_address_capable = true;
    CHECK(j1939_name_wins(KNOWN_NAME, j1939_name_pack(&capable)));
}

static void test_address_claimed(void) {
    J1939Frame f;
    j1939_encode_address_claimed(KNOWN_NAME, J1939_ADDR_ENGINE_1, &f);
    CHECK(f.id == 0x18EEFF00UL); /* priority 6, PGN 60928, to global, from 0x00 */
    CHECK(f.dlc == 8U);
    const uint8_t bytes[8] = { 0x45U, 0x23U, 0xE1U, 0xFFU, 0x11U, 0x00U, 0x00U, 0x30U };
    for (int i = 0; i < 8; i++) {
        CHECK(f.data[i] == bytes[i]);
    }
    uint64_t name = 0U;
    uint8_t src = 0xAAU;
    CHECK(j1939_decode_address_claimed(&f, &name, &src));
    CHECK(name == KNOWN_NAME && src == 0x00U);

    j1939_encode_cannot_claim(KNOWN_NAME, &f);
    CHECK(f.id == 0x18EEFFFEUL); /* from the null address */
    CHECK(j1939_decode_address_claimed(&f, &name, &src));
    CHECK(name == KNOWN_NAME && src == J1939_ADDR_NULL);
}

static void test_request(void) {
    J1939Frame f;
    j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, 0x27U, J1939_ADDR_GLOBAL, &f);
    CHECK(f.id == 0x18EAFF27UL); /* priority 6, PGN 59904, to global, from 0x27 */
    CHECK(f.dlc == 3U && f.data[0] == 0x00U && f.data[1] == 0xEEU && f.data[2] == 0x00U);
    uint32_t pgn = 0U;
    CHECK(j1939_decode_request(&f, &pgn) && pgn == J1939_PGN_ADDRESS_CLAIMED);

    j1939_encode_request(J1939_PGN_EEC1, 0x27U, 0x00U, &f);
    CHECK(f.id == 0x18EA0027UL); /* destination-specific */
    CHECK(j1939_decode_request(&f, &pgn) && pgn == J1939_PGN_EEC1);

    j1939_encode_request(0x1FECAU, 0x27U, J1939_ADDR_GLOBAL, &f); /* data page 1: byte 2 counts */
    CHECK(f.data[0] == 0xCAU && f.data[1] == 0xFEU && f.data[2] == 0x01U);
    CHECK(j1939_decode_request(&f, &pgn) && pgn == 0x1FECAU);
}

static void test_rejects_foreign_and_short_frames(void) {
    J1939Frame f;
    uint64_t name = 7U;
    uint8_t src = 7U;
    uint32_t pgn = 7U;
    j1939_encode_address_claimed(KNOWN_NAME, 0x00U, &f);
    f.dlc = 7U;
    CHECK(!j1939_decode_address_claimed(&f, &name, &src) && name == 7U && src == 7U);
    CHECK(!j1939_decode_request(&f, &pgn) && pgn == 7U);

    j1939_encode_request(J1939_PGN_ADDRESS_CLAIMED, 0x27U, J1939_ADDR_GLOBAL, &f);
    CHECK(!j1939_decode_address_claimed(&f, &name, &src) && name == 7U);
    f.dlc = 8U;
    CHECK(!j1939_decode_request(&f, &pgn) && pgn == 7U);

    f.id = j1939_make_id(6U, J1939_PGN_EEC1, 0xFFU, 0x00U);
    f.dlc = 8U;
    CHECK(!j1939_decode_address_claimed(&f, &name, &src) && name == 7U);
}

int main(void) {
    RUN_TEST(test_name_known_vector);
    RUN_TEST(test_name_field_positions);
    RUN_TEST(test_name_masks_and_reserved);
    RUN_TEST(test_arbitration);
    RUN_TEST(test_address_claimed);
    RUN_TEST(test_request);
    RUN_TEST(test_rejects_foreign_and_short_frames);
    return check_report();
}
