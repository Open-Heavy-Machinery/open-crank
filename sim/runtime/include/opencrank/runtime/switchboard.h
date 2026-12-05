/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file switchboard.h
 * @brief The main switchboard on the bus (v0.7 step 3): the electrical
 *        plant's side of open-crank's power management interface
 *        (opencrank/oc_ep_msgs.h, docs/bus-interface.md).
 *
 * The switchboard takes OC_EP_BREAKER from the device under test (the PMS),
 * from any source address: a frame whose checksum does not match, or whose
 * counter is the one of the last order it took, is refused and counted, as
 * a corrupted or repeated TSC1 is. An order it takes acts once:
 *   - close on an open breaker goes to the synchronism check (sim/elec), so
 *     it may be refused there and reported as REFUSED;
 *   - open on a closing or closed breaker opens it;
 *   - shed or restore changes the non-essential load;
 *   - any other order (close on a closed breaker, "no order") changes
 *     nothing and leaves the breaker's last event as it is.
 *   - start or stop (v0.7 step 4) goes to the generator set's local panel,
 *     wired to the switchboard: start holds the set's start (as the key held
 *     in START) until the engine runs (its ECU's running_rpm) or for its
 *     ECU's max_crank_s, whichever comes first; stop cuts the set's key
 *     (key_on) until the next start. The scenario's key_on and start still
 *     act: the panel adds to them, it does not replace them.
 * Orders for a generator the machine does not have are ignored.
 *
 * It sends OC_EP_STATUS every status_period_ms and each generator's OC_EP_GEN
 * every gen_period_ms, generator N one step after generator N-1 and the
 * first one step after the status, so that it sends at most one frame per
 * step. Its frames go through its own link (fault.link.switchboard.*), and
 * fault.switchboard_tx_lost stops them at the source. It is always powered:
 * it reports a blackout rather than going silent.
 *
 * Host code: no I/O, no clock, no allocation, deterministic.
 */

#ifndef OPEN_CRANK_RUNTIME_SWITCHBOARD_H
#define OPEN_CRANK_RUNTIME_SWITCHBOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <opencrank/j1939.h>
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/runtime/load.h>
#include <opencrank/runtime/signals.h>
#include <opentick/framelog.h>
#include <opentick/link.h>

/** @brief The switchboard as the bus sees it (profiles/loads/msb.yml, section bus). */
typedef struct {
    uint8_t address;           /**< its source address */
    uint32_t status_period_ms; /**< OC_EP_STATUS */
    uint32_t gen_period_ms;    /**< each generator's OC_EP_GEN */
} OcSwitchboardBus;

/** @brief The seed of the switchboard link's PRNG (jitter), after the engines' (bench.h). */
#define OC_SWITCHBOARD_LINK_SEED 6U

/** @brief A generator set's local panel, as the PMS's start and stop orders leave it. */
typedef struct {
    bool stopped;      /**< a stop order: the set's key is off until the next start */
    bool start_held;   /**< a start order, held until the engine runs or hold_limit_ms */
    uint32_t held_ms;  /**< how long the start has been held */
} OcSetPanel;

typedef struct {
    const OcSwitchboardBus *cfg;
    OtkLink link;          /**< switchboard -> controller */
    bool counter_seen;     /**< an order has been taken: the next must carry another counter */
    uint8_t last_counter;  /**< the counter of the last order taken */
    uint32_t orders;       /**< OC_EP_BREAKER frames taken */
    uint32_t refused;      /**< OC_EP_BREAKER frames refused (checksum, repeated counter) */
    OcSetPanel panel[OC_EP_MAX_GENERATORS]; /**< each set's local panel (v0.7 step 4) */
} OcSwitchboard;

void oc_switchboard_init(OcSwitchboard *sb, const OcSwitchboardBus *cfg);

/**
 * @brief A frame from the device under test.
 * @param elec the machine's electrical plant (a load of kind OC_LOAD_ELEC)
 * @param n_generators the machine's generators: one per engine
 * @return true if it was an OC_EP_BREAKER (taken or refused); false for any other frame.
 */
bool oc_switchboard_rx(OcSwitchboard *sb, OcLoad *elec, size_t n_generators, const J1939Frame *f);

/**
 * @brief Ends a held start once set i's engine runs (@p rpm[i] at or above
 *        @p running_rpm[i]) or the start has been held @p hold_limit_ms[i].
 *        Once per step, before the engines' control units decide.
 */
void oc_switchboard_panel_step(OcSwitchboard *sb, size_t n_generators, const double rpm[], const double running_rpm[],
                               const uint32_t hold_limit_ms[], uint32_t step_ms);

/** @brief Applies each set's panel to the signals its engine sees: key_on off after a stop, start on while held. */
void oc_switchboard_panel_apply(const OcSwitchboard *sb, size_t n_generators, OcSignals *sig);

/**
 * @brief Puts what is due at @p t_ms into the switchboard's link (and the frame
 *        log's rows for what the link loses at once), from the plant's state at
 *        the end of the step.
 */
void oc_switchboard_transmit(OcSwitchboard *sb, const OcLoad *elec, size_t n_generators, uint32_t step_ms,
                             const OcSignals *sig, uint32_t t_ms, OtkFrameLog *log);

#endif /* OPEN_CRANK_RUNTIME_SWITCHBOARD_H */
