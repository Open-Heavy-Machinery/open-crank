/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file signals.h
 * @brief Named inputs of the simulated machine: operator controls, the
 *        environment, and fault injection. Scenarios set them by name.
 */

#ifndef OPEN_CRANK_RUNTIME_SIGNALS_H
#define OPEN_CRANK_RUNTIME_SIGNALS_H

#include <stdbool.h>

#include <opentick/link.h>
#include <opentick/signals.h>

/** @brief The most engines a machine has (bench.h's OC_BENCH_MAX_ENGINES). Engine A
 *         answers to the unprefixed signals; engine N (2..4) to engineN.*. */
#define OC_SIG_MAX_ENGINES 4U

/** @brief Every signal a scenario can set. Names are listed in signals.c. */
typedef enum {
    OC_SIG_KEY_ON = 0,             /**< key_on: key switch, 0/1 */
    OC_SIG_START,                  /**< start: key held in START, 0/1 */
    OC_SIG_TARGET_RPM,             /**< target_rpm: operator hand throttle [rpm], 0 = not set */
    OC_SIG_HOIST_DEMAND_PCT,       /**< hoist_demand_pct: operator hoist lever [%] */
    OC_SIG_HOIST_LOAD_BAR,         /**< hoist_load_bar: pressure the load on the hook requires [bar] */
    OC_SIG_FAULT_RESET,            /**< fault_reset: operator fault-reset button, 0/1 */
    OC_SIG_FAULT_MC_TX_LOST,       /**< fault.mc_tx_lost: frames from the device under test are lost, 0/1 */
    OC_SIG_FAULT_ENGINE_TX_LOST,   /**< fault.engine_tx_lost: the engine stops transmitting, 0/1 */
    OC_SIG_FAULT_ECU_IGNORES_TSC1, /**< fault.ecu_ignores_tsc1: engine ECU ignores speed requests, 0/1 */
    OC_SIG_FAULT_OVERRUN_TORQUE_NM,/**< fault.overrun_torque_nm: external torque driving the crankshaft [Nm] */
    OC_SIG_FAULT_ENGINE_DTC_RED,   /**< fault.engine_dtc_red: the engine reports low oil pressure, red stop lamp, 0/1 */
    OC_SIG_FAULT_ENGINE_DTC_AMBER, /**< fault.engine_dtc_amber: the engine reports high coolant temperature, amber lamp, 0/1 */
    OC_SIG_TEST_DUT_HANG,          /**< test.dut_hang: the bench sends the test frame that hangs a hang-test build, 0/1 */
    OC_SIG_FAULT_CRANK_TEETH_LOST, /**< fault.crank_teeth_lost: Level 2 only: the next N crank edges never reach the ECU */
    OC_SIG_LINK_MC,                /**< fault.link.mc.*: the six faults of the link controller -> machine */
    OC_SIG_LINK_ENGINE = OC_SIG_LINK_MC + (int)OTK_LINK_SIGNAL_COUNT, /**< fault.link.engine.*: engine -> controller */
    /* Engine B (v0.5, two-engine machines): the same signals as engine A's, prefixed engine2. */
    OC_SIG_LINK_ENGINE2 = OC_SIG_LINK_ENGINE + (int)OTK_LINK_SIGNAL_COUNT, /**< fault.link.engine2.*: engine B -> controller */
    OC_SIG_ENGINE2_KEY_ON = OC_SIG_LINK_ENGINE2 + (int)OTK_LINK_SIGNAL_COUNT, /**< engine2.key_on */
    OC_SIG_ENGINE2_START,                 /**< engine2.start */
    OC_SIG_ENGINE2_FAULT_ENGINE_TX_LOST,  /**< engine2.fault.engine_tx_lost */
    OC_SIG_ENGINE2_FAULT_ENGINE_DTC_RED,  /**< engine2.fault.engine_dtc_red */
    OC_SIG_ENGINE2_FAULT_ENGINE_DTC_AMBER,/**< engine2.fault.engine_dtc_amber */
    OC_SIG_TEST_MC_ADDRESS_CLAIM,         /**< test.mc_address_claim: another node claims 0x27 with a lower NAME, on 0 -> 1 (v0.5) */
    /* The machine vessel (v0.6); the other machines ignore them. */
    OC_SIG_LEVER_RPM,                     /**< lever_rpm: the bridge lever's order [rpm], signed: > 0 ahead, < 0 astern */
    OC_SIG_BRIDGE_RESET,                  /**< bridge_reset: the bridge's fault-reset button, 0/1 */
    OC_SIG_LOCAL_CONTROL,                 /**< local_control: the engine room takes control, 0/1 */
    OC_SIG_LOCAL_ORDER_RPM,               /**< local_order_rpm: its order [rpm], signed */
    OC_SIG_LOCAL_RESET,                   /**< local_reset: the engine room's reset button, 0/1 */
    OC_SIG_PROP_HEAVY_FACTOR,             /**< prop.heavy_factor: heavy running (weather, fouling); 0 = the heavy (layout) curve, 1 = the light curve */
    OC_SIG_PROP_EMERGENCE,                /**< prop.emergence: fraction of the propeller out of the water, 0..1 */
    OC_SIG_FAULT_LUBE_OIL_PUMPS,          /**< fault.lube_oil_pumps: the main lube-oil pumps stop, 0/1 */
    OC_SIG_FAULT_COOLANT_C,               /**< fault.coolant_c: the jacket-water sensor reads this [°C]; 0 = no fault */
    OC_SIG_FAULT_START_AIR_LOST,          /**< fault.start_air_lost: the starting-air receiver is vented, 0/1 */
    /* Engines C and D (v0.7, machines of up to four engines): engine B's signals, prefixed engine3. and engine4. */
    OC_SIG_LINK_ENGINE3,                  /**< fault.link.engine3.*: engine C -> controller */
    OC_SIG_ENGINE3_KEY_ON = OC_SIG_LINK_ENGINE3 + (int)OTK_LINK_SIGNAL_COUNT, /**< engine3.key_on */
    OC_SIG_ENGINE3_START,                 /**< engine3.start */
    OC_SIG_ENGINE3_FAULT_ENGINE_TX_LOST,  /**< engine3.fault.engine_tx_lost */
    OC_SIG_ENGINE3_FAULT_ENGINE_DTC_RED,  /**< engine3.fault.engine_dtc_red */
    OC_SIG_ENGINE3_FAULT_ENGINE_DTC_AMBER,/**< engine3.fault.engine_dtc_amber */
    OC_SIG_LINK_ENGINE4,                  /**< fault.link.engine4.*: engine D -> controller */
    OC_SIG_ENGINE4_KEY_ON = OC_SIG_LINK_ENGINE4 + (int)OTK_LINK_SIGNAL_COUNT, /**< engine4.key_on */
    OC_SIG_ENGINE4_START,                 /**< engine4.start */
    OC_SIG_ENGINE4_FAULT_ENGINE_TX_LOST,  /**< engine4.fault.engine_tx_lost */
    OC_SIG_ENGINE4_FAULT_ENGINE_DTC_RED,  /**< engine4.fault.engine_dtc_red */
    OC_SIG_ENGINE4_FAULT_ENGINE_DTC_AMBER,/**< engine4.fault.engine_dtc_amber */
    /* The electrical plant (v0.7, machines with a switchboard); the other machines ignore them. */
    OC_SIG_ELEC_ESSENTIAL_KW,             /**< elec.essential_kw: essential load at rated frequency [kW] */
    OC_SIG_ELEC_NONESSENTIAL_KW,          /**< elec.nonessential_kw: non-essential load at rated frequency [kW] */
    OC_SIG_ELEC_SHED,                     /**< elec.shed: the switchboard's own shed control, an order on each change, 0/1 */
    OC_SIG_ELEC_GEN1_CLOSE,               /**< elec.gen1.close: the switchboard's own breaker control, an order on each change, 0/1 */
    OC_SIG_ELEC_GEN2_CLOSE,               /**< elec.gen2.close */
    OC_SIG_ELEC_GEN3_CLOSE,               /**< elec.gen3.close */
    OC_SIG_ELEC_GEN4_CLOSE,               /**< elec.gen4.close */
    /* The switchboard's side of the bus (v0.7 step 3): what it sends to the PMS. */
    OC_SIG_FAULT_SWITCHBOARD_TX_LOST,     /**< fault.switchboard_tx_lost: the switchboard stops transmitting, 0/1 */
    OC_SIG_LINK_SWITCHBOARD,              /**< fault.link.switchboard.*: switchboard -> controller */
    /* The crane (v0.9, the machine crane); the other machines ignore them. */
    OC_SIG_CRANE_HOIST = OC_SIG_LINK_SWITCHBOARD + (int)OTK_LINK_SIGNAL_COUNT, /**< crane.hoist: the hoist lever [%], signed: > 0 raises */
    OC_SIG_CRANE_LUFF,                    /**< crane.luff: the luffing lever [%], signed: > 0 raises the boom */
    OC_SIG_CRANE_TELE,                    /**< crane.tele: the telescoping lever [%], signed: > 0 extends */
    OC_SIG_CRANE_SLEW,                    /**< crane.slew: the slewing lever [%], signed: > 0 anticlockwise */
    OC_SIG_CRANE_HOOK_T,                  /**< crane.hook_t: the hook's mass with its load [t] */
    OC_SIG_CRANE_REEVING,                 /**< crane.reeving: the falls of rope; 0 counts as 1 */
    OC_SIG_CRANE_POSE_ROPE_M,             /**< crane.pose.rope_m: sets the rope paid out [m] on a change */
    OC_SIG_CRANE_POSE_LUFF_DEG,           /**< crane.pose.luff_deg: sets the luffing angle [°] on a change */
    OC_SIG_CRANE_POSE_BOOM_M,             /**< crane.pose.boom_m: sets the boom's length [m] on a change */
    OC_SIG_CRANE_POSE_SLEW_DEG,           /**< crane.pose.slew_deg: sets the slewing angle [°] on a change */
    OC_SIG_END,                           /**< end: marks the end of the scenario (value ignored) */
    OC_SIG_COUNT
} OcSignalId;

/** @brief The signals of one engine after engine A (engineN.*). */
typedef struct {
    bool key_on;
    bool start;
    bool fault_engine_tx_lost;
    bool fault_engine_dtc_red;
    bool fault_engine_dtc_amber;
    OtkLinkFaults link;  /**< fault.link.engineN.*: what that engine sends to the controller */
} OcEngineSignals;

/** @brief Current values of the signals. */
typedef struct {
    bool key_on;
    bool start;
    double target_rpm;
    double hoist_demand_pct;
    double hoist_load_bar;
    bool fault_reset;

    bool fault_mc_tx_lost;
    bool fault_engine_tx_lost;
    bool fault_ecu_ignores_tsc1;
    double fault_overrun_torque_nm;
    bool fault_engine_dtc_red;
    bool fault_engine_dtc_amber;
    bool test_dut_hang;
    double fault_crank_teeth_lost; /**< Level 2 only; the Level 1 bench ignores it */

    OtkLinkFaults link_mc;       /**< fault.link.mc.*: what the controller sends to the machine */
    OtkLinkFaults link_engine;   /**< fault.link.engine.*: what the engine sends to the controller */

    /* Engines B to D, by their index in the bench: engine[1] is engine2.*, engine[3] engine4.*.
     * engine[0] is unused: engine A answers to the unprefixed signals above, so that every
     * scenario written before v0.5 runs unchanged. A machine ignores its missing engines'. */
    OcEngineSignals engine[OC_SIG_MAX_ENGINES];

    /* The electrical plant (v0.7). */
    double elec_essential_kw;
    double elec_nonessential_kw;
    bool elec_shed;
    bool elec_close[OC_SIG_MAX_ENGINES]; /**< elec.gen1.close … elec.gen4.close: generator N is engine N's */
    bool fault_switchboard_tx_lost;      /**< fault.switchboard_tx_lost */
    OtkLinkFaults link_switchboard;      /**< fault.link.switchboard.*: what the switchboard sends to the controller */

    bool test_mc_address_claim;  /**< test.mc_address_claim */
    /* The crane (v0.9), in the order of CraneAxis (opencrank/crane.h): hoist, luff, tele, slew. */
    double crane_lever[4];       /**< crane.hoist … crane.slew [%] */
    double crane_hook_t;
    double crane_reeving;
    double crane_pose[4];        /**< crane.pose.rope_m, luff_deg, boom_m, slew_deg */

    /* The machine vessel (v0.6). */
    double lever_rpm;
    bool bridge_reset;
    bool local_control;
    double local_order_rpm;
    bool local_reset;
    double prop_heavy_factor;
    double prop_emergence;
    bool fault_lube_oil_pumps;
    double fault_coolant_c;
    bool fault_start_air_lost;
} OcSignals;

/** @brief The signals above, registered with open-tick (`end` excluded: open-tick reserves it). */
extern const OtkSignalTable OC_SIGNAL_TABLE;

/** @brief Looks a signal up by its scenario name. */
bool oc_signal_from_name(const char *name, OcSignalId *id);

/** @brief Scenario name of a signal. */
const char *oc_signal_name(OcSignalId id);

/** @brief Sets one signal. Booleans are true for any non-zero value. */
void oc_signals_set(OcSignals *s, OcSignalId id, double value);

#endif /* OPEN_CRANK_RUNTIME_SIGNALS_H */
