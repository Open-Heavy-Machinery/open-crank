/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file pms_ctrl.h
 * @brief Reference power management system (PMS) for the machine `power`
 *        (v0.7): up to four generator sets on one main switchboard.
 *        Portable: no I/O, no clock, no allocation, float only. The
 *        platform feeds it every received frame and calls pms_step() every
 *        10 ms; it sends whatever pms_step() returns. Time is a millisecond
 *        counter supplied by the caller.
 *
 * It reads the switchboard (OC_EP_STATUS, OC_EP_GEN, from switchboard_address)
 * and each set's engine (EEC1, from the set's address). It commands each
 * set's engine with TSC1 (speed control) and the switchboard with
 * OC_EP_BREAKER: breakers, load shedding, and each set's start and stop
 * (docs/bus-interface.md).
 *
 * Each set, as the PMS sees it:
 *   OFF --(needed: start order)--> STARTING
 *   STARTING --(engine near rated speed)--> READY
 *   STARTING --(start_timeout_ms)--> FAILED (stop order)
 *   READY --(dead bus: the first set ready; live bus: in synchronism)--> CLOSING (close order)
 *   CLOSING --(breaker closed)--> ONLINE
 *   CLOSING --(refused, or not closed within close_timeout_ms)--> READY; FAILED after close_attempts
 *   READY --(sync_timeout_ms without closing)--> FAILED (stop order)
 *   ONLINE --(not needed, or its engine out of the PMS's control)--> UNLOADING
 *   UNLOADING --(power below unload_pct, or unload_timeout_ms with the others able to carry the load)--> open order, stop order, OFF
 *   ONLINE or UNLOADING --(breaker opened, not by the PMS)--> FAILED after reverse power or pole slip
 *                                                            (stop order), else READY
 *
 * What it decides, every step:
 * - Blackout: shed the non-essential load; start blackout_sets sets; the
 *   first one ready closes onto the dead bus, the others synchronise.
 * - Synchronising: a READY set's speed request follows its slip against the
 *   bus (OC_EP_GEN) towards a slip that brings its phase angle to the middle
 *   of the sync window (in proportion to the angle's distance from it, at
 *   most sync_slip_hz); the close order goes when the switchboard reports
 *   the close permitted, the slip is within sync_slip_hz and the angle
 *   within the window.
 * - Frequency and load sharing: the ONLINE sets' requests share one trim
 *   that brings the bus back to rated_hz, each with its own share that
 *   brings its power to the mean (the sets are of one rating, so in
 *   proportion to rating).
 * - Sets online: a standby set starts when the load stays above start_load_pct
 *   of the online sets' rating for start_delay_ms, or when fewer than
 *   min_online sets are online or coming; one is unloaded and stopped when
 *   the load stays below stop_load_pct of the rating without it for
 *   stop_delay_ms. One set comes or goes at a time.
 * - Shedding: on a set lost (tripped, or its engine status lost), a
 *   blackout, or the switchboard's overload flag for
 *   shed_overload_ms; restored once the online sets' rating times
 *   restore_pct covers the load before the shed, for restore_delay_ms.
 *   Only a shed the PMS ordered is restored by it.
 *
 * Faults (FMI 31, condition exists; its DM1's amber lamp, from its source
 * address, every PMS_DM1_PERIOD_MS from the first pms_step(), always one
 * frame with at most one DTC, the lowest-numbered alarm active):
 * - no OC_EP_STATUS within status_timeout_ms: every set's request is held,
 *   no OC_EP_BREAKER goes out and nothing is decided until it is back;
 * - a set's engine running but not under the PMS's TSC1 (EEC1's controlling
 *   address, for longer than control_timeout_ms): the set is taken out of
 *   service as above (replaced first when needed);
 * - a connected set's engine status lost (no EEC1 within eec1_timeout_ms):
 *   the set no longer counts as online; the non-essential load is shed and
 *   the set is replaced and taken out of service as above. Its breaker is
 *   left to the switchboard's reverse-power protection: a lost status alone
 *   does not prove the engine stopped;
 * - a set lost (FAILED): latched in its state; the alarm lasts while any
 *   set is FAILED.
 *
 * API (docs/api.md): the functions, PMS_MAX_FRAMES, PmsParams with
 * PMS_DEFAULT_PARAMS, and the context rules of docs/porting.md are open-crank's
 * contract from 1.0.0, checked by tools/check_api.py against api/v1.0.0.txt.
 * The fields of PmsCtx and PmsSet are storage, not contract: never rely on them.
 */

#ifndef OPEN_CRANK_PMS_CTRL_H
#define OPEN_CRANK_PMS_CTRL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/oc_ep_msgs.h>

#define PMS_MAX_SETS OC_EP_MAX_GENERATORS /**< each set gets a TSC1 every 20 ms: two sets per 10 ms step */
#define PMS_DM1_PERIOD_MS 1000U /**< the PMS's DM1 this often */
#define PMS_DM1_SPN_BASE 520240U /**< 0x7F030, after the propulsion controller's; SPN = this + PmsAlarm */
#define PMS_DM1_FMI 31U          /**< FMI 31: condition exists */
#define PMS_MAX_FRAMES 4U        /**< pms_step() writes at most this many frames */

/** @brief A generator set's state, as the PMS runs it. */
typedef enum {
    PMS_SET_OFF = 0,  /**< stopped, available */
    PMS_SET_STARTING, /**< start order given; waiting for the engine to come up to speed */
    PMS_SET_READY,    /**< running, breaker open: waiting for the dead bus, or synchronising */
    PMS_SET_CLOSING,  /**< close order given */
    PMS_SET_ONLINE,   /**< breaker closed: sharing the load */
    PMS_SET_UNLOADING,/**< handing its load to the others before its breaker opens */
    PMS_SET_FAILED    /**< out of service until the PMS restarts */
} PmsSetState;

/** @brief The PMS's alarms, reported in its DM1 (SPN PMS_DM1_SPN_BASE + the alarm). */
typedef enum {
    PMS_ALARM_NONE = 0,         /**< no alarm */
    PMS_ALARM_SWITCHBOARD_LOST, /**< no OC_EP_STATUS within status_timeout_ms */
    PMS_ALARM_SET_NOT_CONTROLLED, /**< a running set's engine ignores the PMS's TSC1 */
    PMS_ALARM_SET_STATUS_LOST,  /**< a connected set's engine status (EEC1) is lost */
    PMS_ALARM_SET_FAILED,       /**< a set is FAILED */
    PMS_ALARM_COUNT             /**< the number of values above, not an alarm */
} PmsAlarm;

/** @brief PMS configuration. Provenance: docs/parameters.md. */
typedef struct {
    uint8_t source_address;                /**< the PMS's address */
    uint8_t switchboard_address;           /**< the switchboard's address */
    uint8_t n_sets;                        /**< 1..PMS_MAX_SETS */
    uint8_t set_address[PMS_MAX_SETS];     /**< each set's engine; generator N is set N's */
    uint32_t status_timeout_ms;            /**< OC_EP_STATUS older than this: the switchboard is lost */
    uint32_t gen_timeout_ms;               /**< a set's OC_EP_GEN older than this is not used */
    uint32_t eec1_timeout_ms;              /**< a set's EEC1 older than this: its engine is taken as stopped */
    float rated_kw;                        /**< each set's rated active power */
    float rated_hz;                        /**< the bus's rated frequency */
    float rated_rpm;                       /**< the sets' speed at rated_hz */
    float min_rpm;                         /**< no request below this */
    float max_rpm;                         /**< nor above this (the sets' high idle) */
    float ready_band_pct;                  /**< a set is up to speed within this of rated_rpm */
    uint8_t blackout_sets;                 /**< sets started on a blackout */
    uint8_t min_online;                    /**< sets kept online or coming */
    float start_load_pct;                  /**< load above this of the online rating ... */
    uint32_t start_delay_ms;               /**< ... for this long starts a standby set */
    float stop_load_pct;                   /**< load below this of the rating without one set ... */
    uint32_t stop_delay_ms;                /**< ... for this long stops it */
    uint32_t shed_overload_ms;             /**< the overload flag this long sheds */
    float restore_pct;                     /**< restored when the online rating times this covers the load before the shed ... */
    uint32_t restore_delay_ms;             /**< ... for this long */
    uint32_t start_timeout_ms;             /**< start order to up to speed */
    uint32_t sync_timeout_ms;              /**< ready to closed */
    uint32_t close_timeout_ms;             /**< close order to breaker closed */
    uint8_t close_attempts;                /**< refused or late closes before FAILED */
    uint32_t control_timeout_ms;           /**< a running set not under the PMS's TSC1 for this long */
    float sync_slip_hz;                    /**< the largest slip aimed at while synchronising; closes only within it */
    float sync_angle_min_deg;              /**< close order only with the phase angle in this window, */
    float sync_angle_max_deg;              /**< whose middle the synchroniser aims at */
    float sync_angle_span_deg;             /**< an angle this far from the middle aims at the largest slip */
    float sync_kp_rpm_per_hz;              /**< the slip loop's proportional gain */
    float sync_ki_rpm_per_hz_s;            /**< the slip loop's integral gain */
    float freq_ki_rpm_per_hz_s;            /**< the common trim */
    float share_ki_rpm_per_pu_s;           /**< each online set's share */
    float unload_rpm_per_s;                /**< an unloading set's request falls this fast */
    float unload_pct;                      /**< it is opened below this power, percent of rated */
    uint32_t unload_timeout_ms;            /**< or after this long unloading, if the others carry the load */
} PmsParams;

/** @brief The reference configuration (the machine `power`, the switchboard `msb`, four aux4s sets). */
extern const PmsParams PMS_DEFAULT_PARAMS;

/**
 * @brief One set, as the PMS sees and commands it. Read-only for callers.
 *        Storage inside PmsCtx: its fields are not part of the API (docs/api.md).
 */
typedef struct {
    /** @cond OC_CONTEXT_FIELDS */
    PmsSetState state;
    uint32_t state_ms;     /**< when it entered the state */
    uint8_t close_tries;   /**< closes refused or late since it became READY from STARTING */

    bool eec1_seen;
    uint32_t eec1_ms;
    float rpm;
    uint8_t controlling_address;
    bool control_lost;     /**< running, not under the PMS's TSC1 */
    uint32_t control_ms;   /**< when that began (or the last time it was under control) */
    bool engine_lost;      /**< connected (ONLINE, UNLOADING), and no EEC1 within eec1_timeout_ms */

    bool gen_seen;
    uint32_t gen_ms;
    OcEpGen gen;

    float request_rpm;     /**< the speed request sent */
    float share_rpm;       /**< ONLINE: its own part of the request, over the common one */
    float sync_i_rpm;      /**< READY: the slip loop's integrator */
    float sync_base_rpm;   /**< READY: the request it started synchronising from */
    uint8_t tsc1_counter;
    /** @endcond */
} PmsSet;

/**
 * @brief PMS state. Read-only for callers. Its fields are storage, not part
 *        of the API (docs/api.md), and are left out of this reference.
 */
typedef struct {
    /** @cond OC_CONTEXT_FIELDS */
    const PmsParams *p;
    PmsSet set[PMS_MAX_SETS];

    bool stepped;
    uint32_t step_count;
    uint32_t last_ms;
    uint32_t dm1_ms;

    bool status_seen;
    uint32_t status_ms;
    OcEpStatus status;
    bool switchboard_lost;
    bool was_blackout;

    float trim_rpm;            /**< the online sets' common trim over rated_rpm */
    bool shed_by_pms;          /**< the PMS ordered the shed in force */
    uint32_t shed_ms;          /**< when it ordered it */
    float shed_load_kw;        /**< the load before that shed */
    float load_before_kw;      /**< the last load reported while not shed */
    uint32_t overload_ms;      /**< since the overload flag came, or the last time it was off */
    uint32_t start_cond_ms;    /**< since the load called for one more set, or the last time it did not */
    uint32_t stop_cond_ms;     /**< since the load allowed one set less, or the last time it did not */
    uint32_t restore_cond_ms;  /**< since the rating covered the shed load, or the last time it did not */

    /* Orders for the next OC_EP_BREAKER. */
    OcEpOrder order_breaker[PMS_MAX_SETS];
    OcEpOrder order_set[PMS_MAX_SETS];
    OcEpOrder order_shed;
    uint8_t breaker_counter;
    uint32_t breaker_frames;   /**< OC_EP_BREAKER frames sent */

    PmsAlarm alarm;            /**< the lowest-numbered alarm active, PMS_ALARM_NONE if none */
    /** @endcond */
} PmsCtx;

/**
 * @brief Starts the PMS with every set OFF and no order pending.
 * @param c the context, cleared
 * @param p the configuration; kept by pointer, so it must outlive @p c
 */
void pms_init(PmsCtx *c, const PmsParams *p);

/** @brief Feeds one received frame. Frames the PMS does not use are ignored. */
void pms_handle_frame(PmsCtx *c, const J1939Frame *f, uint32_t now_ms);

/**
 * @brief Runs one control period; call every 10 ms.
 * @return frames written to @p out, at most @p cap and at most PMS_MAX_FRAMES:
 *         two sets' TSC1 (sets 1 and 2 on even periods, 3 and 4 on odd ones),
 *         OC_EP_BREAKER when there is an order, the DM1 when due.
 */
size_t pms_step(PmsCtx *c, uint32_t now_ms, J1939Frame *out, size_t cap);

#endif /* OPEN_CRANK_PMS_CTRL_H */
