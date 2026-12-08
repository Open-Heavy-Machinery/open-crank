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
 * A machine with a switchboard on the bus (power, v0.7 step 4) has a table of
 * its own (oc_accept_init_power()): open-tick allows 16 observables per
 * table. Its decoder reads the DUT's frames and also the switchboard's
 * (source switchboard address), so the runner gives it the frames the DUT
 * receives as well as those it sends:
 *
 * | Observable             | Value                                                            | Default |
 * |------------------------|------------------------------------------------------------------|---------|
 * | `ep_intact`            | 1 if the DUT's last OC_EP_BREAKER has a right checksum and the previous one's counter + 1, else 0 | 1 |
 * | `ep_close_unpermitted` | 1 if it ordered a close for a generator whose last OC_EP_GEN said a close is not permitted, else 0 | 0 |
 * | `tsc1_intact`          | 1 if the DUT's last TSC1 to a set has a right checksum and that set's previous counter + 1, else 0 | 1 |
 * | `tsc1_min_rpm`         | the lowest of the speeds last requested of each set (speed control only); a gap before any | gap |
 * | `tsc1_max_rpm`         | the highest of them                                              | gap     |
 * | `dm1_amber`            | 1 if the DUT's own DM1 has its amber lamp on, else 0             | 0       |
 * | `dm1_spn`              | SPN of the first active DTC of the DUT's own DM1; a gap with none | gap    |
 * | `bus_hz`               | the switchboard's bus frequency (0 in a blackout)                | gap     |
 * | `blackout`             | 1 in a blackout, else 0                                          | gap     |
 * | `sets_closed`          | how many breakers are closed                                     | gap     |
 * | `shed`                 | 1 while the non-essential load is shed, else 0                   | gap     |
 * | `load_kw`              | the load                                                         | gap     |
 * | `gen_kw_spread`        | the largest minus the smallest power of the closed sets (0 with fewer than two) | gap |
 * | `refused`              | how many breakers' last event is a refused close                 | gap     |
 * | `tripped`              | how many breakers' last event is a protection's trip (reverse power, pole slip, overload) | gap |
 *
 * The switchboard's observables hold for OC_ACCEPT_SB_STALE_MS (five status
 * periods): a silent switchboard reads as a gap, on which every term is false.
 * OC_EP_BREAKER is sent only with an order, so its observables fall back to
 * "intact, permitted" OC_ACCEPT_STALE_MS after it.
 *
 * The machine crane (v0.9) has a table of its own too (oc_accept_init_crane()).
 * Its decoder reads the DUT's frames, the bench's levers and sensors (source
 * 0xFC) and engine A's EEC1, so the runner gives it the frames the DUT
 * receives as well. The oracle computes the utilisation itself, from the
 * sensors and the crane's own data (opencrank/crane.h), not from the DUT's:
 *
 * | Observable       | Value                                                            | Default |
 * |------------------|------------------------------------------------------------------|---------|
 * | `pump_cmd_pct`   | OC_PUMP_CMD displacement; 0 if "not available"                    | 0       |
 * | `spool_hoist`, `spool_luff`, `spool_tele`, `spool_slew` | the DUT's spool commands (OC_CRANE_VALVES), signed; 0 if not available | 0 |
 * | `lmb_state`      | its LMB state: 0 normal, 1 warning, 2 stop, 3 not available       | 3       |
 * | `lmb_err_pct`    | its utilisation minus the oracle's, absolute (both clamped to OC_CRANE_VALVES' 125 %), against the last OC_CRANE_SENSORS or the one before, whichever is nearer (v1.1.1: the DUT may send its valves before it has read the last sensors); a gap if the DUT's or both of the oracle's are not available | gap |
 * | `lever_hoist`, `lever_luff`, `lever_tele` | the bench's levers (OC_CRANE_LEVERS), signed; the cab's with oc_accept_crane_levers_from() (v1.2) | gap |
 * | `sens_util_pct`  | the utilisation from the last OC_CRANE_SENSORS: the load from the luffing cylinder's pressure against the chart at that length and radius | gap |
 * | `spool_excess`   | the most any spool exceeds its lever (|spool| - |lever|, or |spool| + |lever| against it); negative while every spool is within its lever | gap |
 * | `share_spread`   | among the movements whose lever is held (|lever| >= 5 %) and that the DUT's LMB state does not cut, the largest minus the smallest spool/lever, in % of the lever; 0 with fewer than two | gap |
 * | `share_min`      | the smallest of those spool/lever, in %; 100 with none | gap |
 * | `dm1_red_stop`   | 1 if the DUT's own DM1 has its red stop lamp on, else 0           | 0       |
 * | `engine_rpm`     | engine A's speed (its EEC1)                                      | gap     |
 *
 * The shares and the excess are computed at each OC_CRANE_VALVES with the
 * last levers, so a lever step shows for up to two lever periods.
 *
 * Free operation (v1.2): with oc_accept_crane_levers_from() the levers count
 * only from a cab's address, and the bench's address gives only the sensors.
 * oc_accept_stop() ends a run before its scenario's end (Ctrl+C): every
 * window is graded up to the last step that ran.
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

/** @brief How long the switchboard's values hold: five of its 100 ms status periods [ms]. */
#define OC_ACCEPT_SB_STALE_MS 500U

/** @brief The sets one switchboard has (OC_EP_MAX_GENERATORS). */
#define OC_ACCEPT_MAX_SETS 4U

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

/** @brief A machine with a switchboard on the bus: its own table. */
typedef enum {
    OC_ACCEPT_P_EP_INTACT = 0,
    OC_ACCEPT_P_EP_CLOSE_UNPERMITTED,
    OC_ACCEPT_P_TSC1_INTACT,
    OC_ACCEPT_P_TSC1_MIN_RPM,
    OC_ACCEPT_P_TSC1_MAX_RPM,
    OC_ACCEPT_P_DM1_AMBER,
    OC_ACCEPT_P_DM1_SPN,
    OC_ACCEPT_P_BUS_HZ,
    OC_ACCEPT_P_BLACKOUT,
    OC_ACCEPT_P_SETS_CLOSED,
    OC_ACCEPT_P_SHED,
    OC_ACCEPT_P_LOAD_KW,
    OC_ACCEPT_P_GEN_KW_SPREAD,
    OC_ACCEPT_P_REFUSED,
    OC_ACCEPT_P_TRIPPED,
    OC_ACCEPT_POWER_COUNT
} OcAcceptPowerObservable;

extern const OtkOracleObservable OC_ACCEPT_POWER_OBSERVABLES[OC_ACCEPT_POWER_COUNT];

/** @brief The machine crane (v0.9): its own table. */
typedef enum {
    OC_ACCEPT_C_PUMP_CMD_PCT = 0,
    OC_ACCEPT_C_SPOOL_HOIST,
    OC_ACCEPT_C_SPOOL_LUFF,
    OC_ACCEPT_C_SPOOL_TELE,
    OC_ACCEPT_C_SPOOL_SLEW,
    OC_ACCEPT_C_LMB_STATE,
    OC_ACCEPT_C_LMB_ERR_PCT,
    OC_ACCEPT_C_LEVER_HOIST,
    OC_ACCEPT_C_LEVER_LUFF,
    OC_ACCEPT_C_LEVER_TELE,
    OC_ACCEPT_C_SENS_UTIL_PCT,
    OC_ACCEPT_C_SPOOL_EXCESS,
    OC_ACCEPT_C_SHARE_SPREAD,
    OC_ACCEPT_C_SHARE_MIN,
    OC_ACCEPT_C_DM1_RED_STOP,
    OC_ACCEPT_C_ENGINE_RPM,
    OC_ACCEPT_CRANE_COUNT
} OcAcceptCraneObservable;

extern const OtkOracleObservable OC_ACCEPT_CRANE_OBSERVABLES[OC_ACCEPT_CRANE_COUNT];

/** @brief A lever at or beyond this counts as held for the shares [%]. */
#define OC_ACCEPT_CRANE_HELD_PCT 5.0f
/** @brief The reference controller's dead band [%]: a movement the LMB's stop cut stays cut until its lever is back inside it (SR-43). */
#define OC_ACCEPT_CRANE_DEADBAND_PCT 1.0f

/** @brief Decoder state: whose frames count, and the DUT's last TSC1 counter. */
typedef struct {
    uint8_t dut;          /**< source address of the device under test */
    uint8_t engine;       /**< address of the engine whose TSC1 counts (default 0x00) */
    bool tsc1_seen;       /**< a TSC1 from the DUT has been decoded */
    uint8_t tsc1_counter; /**< its message counter (SPN 4206) */
    bool me_seen;         /**< an OC_ME_TELEGRAPH from the DUT has been decoded */
    uint8_t me_counter;   /**< its message counter */

    /* A machine with a switchboard (oc_accept_init_power()). */
    uint8_t switchboard;                       /**< its source address */
    size_t n_sets;
    uint8_t set_address[OC_ACCEPT_MAX_SETS];   /**< set N's engine */
    bool set_tsc1_seen[OC_ACCEPT_MAX_SETS];
    uint8_t set_tsc1_counter[OC_ACCEPT_MAX_SETS];
    bool set_speed_seen[OC_ACCEPT_MAX_SETS];
    float set_speed_rpm[OC_ACCEPT_MAX_SETS];   /**< the last speed requested of each set */
    bool ep_seen;
    uint8_t ep_counter;
    bool gen_seen[OC_ACCEPT_MAX_SETS];
    bool gen_permitted[OC_ACCEPT_MAX_SETS];    /**< the last OC_EP_GEN's close permitted */
    bool gen_kw_valid[OC_ACCEPT_MAX_SETS];
    float gen_kw[OC_ACCEPT_MAX_SETS];
    bool status_seen;
    bool closed[OC_ACCEPT_MAX_SETS];           /**< the last OC_EP_STATUS's breakers */

    /* The machine crane (oc_accept_init_crane()). */
    uint8_t bench;                             /**< the bench's address: the sensors, and the levers unless a cab's */
    uint8_t levers_from;                       /**< whose OC_CRANE_LEVERS count: the bench's, or a cab's (v1.2) */
    const void *crane;                         /**< its CraneParams (opencrank/crane.h) */
    bool levers_seen;
    float lever[4];                            /**< the last OC_CRANE_LEVERS, -100 .. 100 (0 if not available) */
    bool lever_valid[4];                       /**< each lever of the last OC_CRANE_LEVERS was valid */
    bool cut_held[4];                          /**< a movement the DUT's stop cut, held until its lever is back in the dead band (SR-43) */
    bool util_valid;
    double util_pct;                           /**< the oracle's utilisation from the last sensors */
    bool util_prev_valid;
    double util_prev_pct;                      /**< from the sensors before the last (v1.1.1) */
} OcAccept;

/** @brief Sets up @p a for the device under test at @p dut and fills @p table to use it; the engine is 0x00. */
void oc_accept_init(OcAccept *a, uint8_t dut, OtkOracleTable *table);

/** @brief oc_accept_init(), with the TSC1 observables counting only TSC1 to @p engine. */
void oc_accept_init_engine(OcAccept *a, uint8_t dut, uint8_t engine, OtkOracleTable *table);

/**
 * @brief Sets up @p a for a machine with a switchboard on the bus: the DUT at
 *        @p dut, the switchboard at @p switchboard, set N's engine at
 *        @p sets[N-1] (at most OC_ACCEPT_MAX_SETS); @p table gets the power table.
 */
void oc_accept_init_power(OcAccept *a, uint8_t dut, uint8_t switchboard, const uint8_t *sets, size_t n_sets,
                          OtkOracleTable *table);

/**
 * @brief Sets up @p a for the machine crane: the DUT at @p dut, engine A at @p engine, the bench at @p bench,
 *        the crane's data @p crane (a const CraneParams *); @p table gets the crane table.
 */
void oc_accept_init_crane(OcAccept *a, uint8_t dut, uint8_t engine, uint8_t bench, const void *crane,
                          OtkOracleTable *table);

/** @brief Free operation (v1.2): the levers count only from @p cab, after oc_accept_init_crane(). */
void oc_accept_crane_levers_from(OcAccept *a, uint8_t cab);

/**
 * @brief Ends the grading at @p last, the last step otk_oracle_step() was given, before the scenario's end
 *        (v1.2: a free run stopped with Ctrl+C). Every window that reaches past @p last ends there, so it counts
 *        as covered; a window that opens after it stays not evaluated, and fails.
 */
void oc_accept_stop(OtkOracle *o, OtkNs last);

/** @brief The crane table's decoder (OtkOracleDecodeFn); @p ctx is an OcAccept. */
size_t oc_accept_decode_crane(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap);

/** @brief The power table's decoder (OtkOracleDecodeFn); @p ctx is an OcAccept. */
size_t oc_accept_decode_power(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap);

/** @brief The oracle's decoder (OtkOracleDecodeFn); @p ctx is an OcAccept. */
size_t oc_accept_decode(void *ctx, const OtkCanFrame *f, OtkOracleUpdate *out, size_t cap);

#endif /* OPEN_CRANK_ACCEPT_H */
