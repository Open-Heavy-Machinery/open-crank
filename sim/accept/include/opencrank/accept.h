/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file accept.h
 * @brief open-crank's observables for the acceptance oracle: what the
 *        device under test asks of the engine and of the hoist pump, read
 *        from the frames it sends. Format and criteria: docs/acceptance.md.
 *
 * Only frames whose source address is the device under test's count; a TSC1
 * counts only if it is addressed to the engine the oracle is told about
 * (0x00 unless oc_accept_init_engine() says otherwise; --engine). A stale observable
 * falls back to its default after 200 ms, as the simulated engine drops a
 * stale TSC1 and the simulated pump takes a stale command as zero: silence
 * counts as releasing.
 *
 * | Observable           | Value                                                            | Default |
 * |----------------------|------------------------------------------------------------------|---------|
 * | `tsc1_speed_control` | 1 if TSC1 asks for speed control (mode 01) with a valid speed, else 0 | 0  |
 * | `tsc1_speed_rpm`     | that requested speed while `tsc1_speed_control` is 1, else a gap | gap     |
 * | `pump_cmd_pct`       | OC_PUMP_CMD displacement; 0 if "not available"                    | 0       |
 * | `tsc1_override`      | 1 if TSC1 has an override mode other than 00 (speed, torque, limit), 0 if 00 | 0 |
 * | `tsc1_intact`        | 1 if the TSC1's checksum is right and its counter is the previous TSC1's + 1 (SPN 4207/4206), else 0 | 1 |
 * | `dm1_red_stop`       | 1 if the DUT's own DM1 has its red stop lamp on, else 0           | 0       |
 * | `dm1_spn`            | SPN of the first active DTC of the DUT's own DM1; a gap with none | gap     |
 * | `tsc1_dest`          | destination address of the DUT's last TSC1, whatever engine it is for (v0.5); a gap while it sends none | gap |
 * | `me_order_rpm`       | the speed order of the DUT's last OC_ME_TELEGRAPH (v0.6, the vessel), signed; a gap if not available | gap |
 * | `me_intact`          | 1 if that telegraph's checksum is right and its counter is the previous one's + 1, else 0 | 1 |
 * | `me_reset`           | 1 if that telegraph carries the reset, else 0                     | 0       |
 *
 * The OC_ME_TELEGRAPH observables hold for OC_ACCEPT_ME_STALE_MS, as the
 * engine control system holds an order for its order_timeout_ms.
 * The DM1 observables hold for OC_ACCEPT_DM1_STALE_MS, not 200 ms: a DM1 is
 * sent once a second. Only a single-frame DM1 is read (the reference
 * controller's always is).
 */

#ifndef OPEN_CRANK_ACCEPT_H
#define OPEN_CRANK_ACCEPT_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opentick/can.h>
#include <opentick/oracle.h>

/** @brief Address of the device under test unless told otherwise: the reference controller's. */
#define OC_ACCEPT_DUT_DEFAULT 0x27U

/** @brief How long a decoded value holds, as the simulated engine and pump allow [ms]. */
#define OC_ACCEPT_STALE_MS 200U

/** @brief How long the DUT's OC_ME_TELEGRAPH holds: five of its 100 ms periods, the engine's order timeout [ms]. */
#define OC_ACCEPT_ME_STALE_MS 500U

/** @brief How long the DUT's DM1 holds: three of its 1000 ms periods [ms]. */
#define OC_ACCEPT_DM1_STALE_MS 3000U

typedef enum {
    OC_ACCEPT_TSC1_SPEED_CONTROL = 0,
    OC_ACCEPT_TSC1_SPEED_RPM,
    OC_ACCEPT_PUMP_CMD_PCT,
    OC_ACCEPT_TSC1_OVERRIDE,
    OC_ACCEPT_TSC1_INTACT,
    OC_ACCEPT_DM1_RED_STOP,
    OC_ACCEPT_DM1_SPN,
    OC_ACCEPT_TSC1_DEST,
    OC_ACCEPT_ME_ORDER_RPM,
    OC_ACCEPT_ME_INTACT,
    OC_ACCEPT_ME_RESET,
    OC_ACCEPT_OBSERVABLE_COUNT
} OcAcceptObservable;

/** @brief The observables above, in that order. */
extern const OtkOracleObservable OC_ACCEPT_OBSERVABLES[OC_ACCEPT_OBSERVABLE_COUNT];

/** @brief Decoder state: whose frames count, and the DUT's last TSC1 counter. */
typedef struct {
    uint8_t dut;          /**< source address of the device under test */
    uint8_t engine;       /**< address of the engine whose TSC1 counts (default 0x00) */
    bool tsc1_seen;       /**< a TSC1 from the DUT has been decoded */
    uint8_t tsc1_counter; /**< its message counter (SPN 4206) */
    bool me_seen;         /**< an OC_ME_TELEGRAPH from the DUT has been decoded */
    uint8_t me_counter;   /**< its message counter */
} OcAccept;

/** @brief Sets up @p a for the device under test at @p dut and fills @p table to use it; the engine is 0x00. */
void oc_accept_init(OcAccept *a, uint8_t dut, OtkOracleTable *table);

/** @brief oc_accept_init(), with the TSC1 observables counting only TSC1 to @p engine. */
void oc_accept_init_engine(OcAccept *a, uint8_t dut, uint8_t engine, OtkOracleTable *table);

/** @brief The oracle's decoder (OtkOracleDecodeFn); @p ctx is an OcAccept. */
size_t oc_accept_decode(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap);

#endif /* OPEN_CRANK_ACCEPT_H */
