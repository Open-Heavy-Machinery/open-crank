/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file signals.c
 * @brief Named inputs of the simulated machine. See signals.h.
 */

#include <opencrank/runtime/signals.h>


static const char *const NAMES[OC_SIG_END] = {
    [OC_SIG_KEY_ON] = "key_on",
    [OC_SIG_START] = "start",
    [OC_SIG_TARGET_RPM] = "target_rpm",
    [OC_SIG_HOIST_DEMAND_PCT] = "hoist_demand_pct",
    [OC_SIG_HOIST_LOAD_BAR] = "hoist_load_bar",
    [OC_SIG_FAULT_RESET] = "fault_reset",
    [OC_SIG_FAULT_MC_TX_LOST] = "fault.mc_tx_lost",
    [OC_SIG_FAULT_ENGINE_TX_LOST] = "fault.engine_tx_lost",
    [OC_SIG_FAULT_ECU_IGNORES_TSC1] = "fault.ecu_ignores_tsc1",
    [OC_SIG_FAULT_OVERRUN_TORQUE_NM] = "fault.overrun_torque_nm",
    [OC_SIG_FAULT_ENGINE_DTC_RED] = "fault.engine_dtc_red",
    [OC_SIG_FAULT_ENGINE_DTC_AMBER] = "fault.engine_dtc_amber",
    [OC_SIG_TEST_DUT_HANG] = "test.dut_hang",
    [OC_SIG_FAULT_CRANK_TEETH_LOST] = "fault.crank_teeth_lost",
    [OC_SIG_LINK_MC] = OTK_LINK_SIGNAL_NAMES("mc"),
    [OC_SIG_LINK_ENGINE] = OTK_LINK_SIGNAL_NAMES("engine"),
    [OC_SIG_LINK_ENGINE2] = OTK_LINK_SIGNAL_NAMES("engine2"),
    [OC_SIG_ENGINE2_KEY_ON] = "engine2.key_on",
    [OC_SIG_ENGINE2_START] = "engine2.start",
    [OC_SIG_ENGINE2_FAULT_ENGINE_TX_LOST] = "engine2.fault.engine_tx_lost",
    [OC_SIG_ENGINE2_FAULT_ENGINE_DTC_RED] = "engine2.fault.engine_dtc_red",
    [OC_SIG_ENGINE2_FAULT_ENGINE_DTC_AMBER] = "engine2.fault.engine_dtc_amber",
    [OC_SIG_TEST_MC_ADDRESS_CLAIM] = "test.mc_address_claim",
    [OC_SIG_LEVER_RPM] = "lever_rpm",
    [OC_SIG_BRIDGE_RESET] = "bridge_reset",
    [OC_SIG_LOCAL_CONTROL] = "local_control",
    [OC_SIG_LOCAL_ORDER_RPM] = "local_order_rpm",
    [OC_SIG_LOCAL_RESET] = "local_reset",
    [OC_SIG_PROP_HEAVY_FACTOR] = "prop.heavy_factor",
    [OC_SIG_PROP_EMERGENCE] = "prop.emergence",
    [OC_SIG_FAULT_LUBE_OIL_PUMPS] = "fault.lube_oil_pumps",
    [OC_SIG_FAULT_COOLANT_C] = "fault.coolant_c",
    [OC_SIG_FAULT_START_AIR_LOST] = "fault.start_air_lost",
    [OC_SIG_LINK_ENGINE3] = OTK_LINK_SIGNAL_NAMES("engine3"),
    [OC_SIG_ENGINE3_KEY_ON] = "engine3.key_on",
    [OC_SIG_ENGINE3_START] = "engine3.start",
    [OC_SIG_ENGINE3_FAULT_ENGINE_TX_LOST] = "engine3.fault.engine_tx_lost",
    [OC_SIG_ENGINE3_FAULT_ENGINE_DTC_RED] = "engine3.fault.engine_dtc_red",
    [OC_SIG_ENGINE3_FAULT_ENGINE_DTC_AMBER] = "engine3.fault.engine_dtc_amber",
    [OC_SIG_LINK_ENGINE4] = OTK_LINK_SIGNAL_NAMES("engine4"),
    [OC_SIG_ENGINE4_KEY_ON] = "engine4.key_on",
    [OC_SIG_ENGINE4_START] = "engine4.start",
    [OC_SIG_ENGINE4_FAULT_ENGINE_TX_LOST] = "engine4.fault.engine_tx_lost",
    [OC_SIG_ENGINE4_FAULT_ENGINE_DTC_RED] = "engine4.fault.engine_dtc_red",
    [OC_SIG_ENGINE4_FAULT_ENGINE_DTC_AMBER] = "engine4.fault.engine_dtc_amber",
    [OC_SIG_ELEC_ESSENTIAL_KW] = "elec.essential_kw",
    [OC_SIG_ELEC_NONESSENTIAL_KW] = "elec.nonessential_kw",
    [OC_SIG_ELEC_SHED] = "elec.shed",
    [OC_SIG_ELEC_GEN1_CLOSE] = "elec.gen1.close",
    [OC_SIG_ELEC_GEN2_CLOSE] = "elec.gen2.close",
    [OC_SIG_ELEC_GEN3_CLOSE] = "elec.gen3.close",
    [OC_SIG_ELEC_GEN4_CLOSE] = "elec.gen4.close",
    [OC_SIG_FAULT_SWITCHBOARD_TX_LOST] = "fault.switchboard_tx_lost",
    [OC_SIG_LINK_SWITCHBOARD] = OTK_LINK_SIGNAL_NAMES("switchboard"),
    [OC_SIG_CRANE_HOIST] = "crane.hoist",
    [OC_SIG_CRANE_LUFF] = "crane.luff",
    [OC_SIG_CRANE_TELE] = "crane.tele",
    [OC_SIG_CRANE_SLEW] = "crane.slew",
    [OC_SIG_CRANE_HOOK_T] = "crane.hook_t",
    [OC_SIG_CRANE_REEVING] = "crane.reeving",
    [OC_SIG_CRANE_POSE_ROPE_M] = "crane.pose.rope_m",
    [OC_SIG_CRANE_POSE_LUFF_DEG] = "crane.pose.luff_deg",
    [OC_SIG_CRANE_POSE_BOOM_M] = "crane.pose.boom_m",
    [OC_SIG_CRANE_POSE_SLEW_DEG] = "crane.pose.slew_deg",
};

/* Engines B to D: the first of each one's link signals and of its five own
 * signals (key_on, start, fault.engine_tx_lost, fault.engine_dtc_red,
 * fault.engine_dtc_amber, in that order), by bench index. Index 0 is engine A's,
 * handled by name below. */
static const OcSignalId ENGINE_LINK[OC_SIG_MAX_ENGINES] = {
    OC_SIG_LINK_ENGINE, OC_SIG_LINK_ENGINE2, OC_SIG_LINK_ENGINE3, OC_SIG_LINK_ENGINE4
};
static const OcSignalId ENGINE_FIRST[OC_SIG_MAX_ENGINES] = {
    OC_SIG_KEY_ON, OC_SIG_ENGINE2_KEY_ON, OC_SIG_ENGINE3_KEY_ON, OC_SIG_ENGINE4_KEY_ON
};
#define ENGINE_OWN_SIGNALS 5

/* Sets one of engines B to D's own signals; false if id is none of them. */
static bool set_engine_signal(OcSignals *s, OcSignalId id, bool on) {
    for (size_t i = 1U; i < OC_SIG_MAX_ENGINES; i++) {
        const int k = (int)id - (int)ENGINE_FIRST[i];
        if (k < 0 || k >= ENGINE_OWN_SIGNALS) {
            continue;
        }
        OcEngineSignals *e = &s->engine[i];
        switch (k) {
        case 0:
            e->key_on = on;
            break;
        case 1:
            e->start = on;
            break;
        case 2:
            e->fault_engine_tx_lost = on;
            break;
        case 3:
            e->fault_engine_dtc_red = on;
            break;
        default:
            e->fault_engine_dtc_amber = on;
            break;
        }
        return true;
    }
    return false;
}

const OtkSignalTable OC_SIGNAL_TABLE = { NAMES, OC_SIG_END };

bool oc_signal_from_name(const char *name, OcSignalId *id) {
    OtkSignalId otk;
    if (!otk_signal_find(&OC_SIGNAL_TABLE, name, &otk)) {
        return false;
    }
    *id = (otk == OTK_SIGNAL_END) ? OC_SIG_END : (OcSignalId)otk;
    return true;
}

const char *oc_signal_name(OcSignalId id) {
    if (id == OC_SIG_END) {
        return OTK_SIGNAL_END_NAME;
    }
    return ((int)id >= 0 && id < OC_SIG_END) ? NAMES[id] : "?";
}

void oc_signals_set(OcSignals *s, OcSignalId id, double value) {
    const bool on = value != 0.0;
    if (otk_link_signal(&s->link_mc, (OtkSignalId)OC_SIG_LINK_MC, (OtkSignalId)id, value) ||
        otk_link_signal(&s->link_engine, (OtkSignalId)ENGINE_LINK[0], (OtkSignalId)id, value) ||
        otk_link_signal(&s->link_switchboard, (OtkSignalId)OC_SIG_LINK_SWITCHBOARD, (OtkSignalId)id, value)) {
        return; /* fault.link.*: applied to the links by the bench each step */
    }
    for (size_t i = 1U; i < OC_SIG_MAX_ENGINES; i++) {
        if (otk_link_signal(&s->engine[i].link, (OtkSignalId)ENGINE_LINK[i], (OtkSignalId)id, value)) {
            return;
        }
    }
    if (set_engine_signal(s, id, on)) {
        return;
    }
    switch (id) {
    case OC_SIG_KEY_ON:
        s->key_on = on;
        break;
    case OC_SIG_START:
        s->start = on;
        break;
    case OC_SIG_TARGET_RPM:
        s->target_rpm = value;
        break;
    case OC_SIG_HOIST_DEMAND_PCT:
        s->hoist_demand_pct = value;
        break;
    case OC_SIG_HOIST_LOAD_BAR:
        s->hoist_load_bar = value;
        break;
    case OC_SIG_FAULT_RESET:
        s->fault_reset = on;
        break;
    case OC_SIG_FAULT_MC_TX_LOST:
        s->fault_mc_tx_lost = on;
        break;
    case OC_SIG_FAULT_ENGINE_TX_LOST:
        s->fault_engine_tx_lost = on;
        break;
    case OC_SIG_FAULT_ECU_IGNORES_TSC1:
        s->fault_ecu_ignores_tsc1 = on;
        break;
    case OC_SIG_FAULT_OVERRUN_TORQUE_NM:
        s->fault_overrun_torque_nm = value;
        break;
    case OC_SIG_FAULT_ENGINE_DTC_RED:
        s->fault_engine_dtc_red = on;
        break;
    case OC_SIG_FAULT_ENGINE_DTC_AMBER:
        s->fault_engine_dtc_amber = on;
        break;
    case OC_SIG_TEST_DUT_HANG:
        s->test_dut_hang = on;
        break;
    case OC_SIG_FAULT_CRANK_TEETH_LOST:
        s->fault_crank_teeth_lost = value;
        break;
    case OC_SIG_TEST_MC_ADDRESS_CLAIM:
        s->test_mc_address_claim = on;
        break;
    case OC_SIG_LEVER_RPM:
        s->lever_rpm = value;
        break;
    case OC_SIG_BRIDGE_RESET:
        s->bridge_reset = on;
        break;
    case OC_SIG_LOCAL_CONTROL:
        s->local_control = on;
        break;
    case OC_SIG_LOCAL_ORDER_RPM:
        s->local_order_rpm = value;
        break;
    case OC_SIG_LOCAL_RESET:
        s->local_reset = on;
        break;
    case OC_SIG_PROP_HEAVY_FACTOR:
        s->prop_heavy_factor = value;
        break;
    case OC_SIG_PROP_EMERGENCE:
        s->prop_emergence = value;
        break;
    case OC_SIG_FAULT_LUBE_OIL_PUMPS:
        s->fault_lube_oil_pumps = on;
        break;
    case OC_SIG_FAULT_COOLANT_C:
        s->fault_coolant_c = value;
        break;
    case OC_SIG_FAULT_START_AIR_LOST:
        s->fault_start_air_lost = on;
        break;
    case OC_SIG_ELEC_ESSENTIAL_KW:
        s->elec_essential_kw = value;
        break;
    case OC_SIG_ELEC_NONESSENTIAL_KW:
        s->elec_nonessential_kw = value;
        break;
    case OC_SIG_ELEC_SHED:
        s->elec_shed = on;
        break;
    case OC_SIG_ELEC_GEN1_CLOSE:
    case OC_SIG_ELEC_GEN2_CLOSE:
    case OC_SIG_ELEC_GEN3_CLOSE:
    case OC_SIG_ELEC_GEN4_CLOSE:
        s->elec_close[(int)id - (int)OC_SIG_ELEC_GEN1_CLOSE] = on;
        break;
    case OC_SIG_CRANE_HOIST:
    case OC_SIG_CRANE_LUFF:
    case OC_SIG_CRANE_TELE:
    case OC_SIG_CRANE_SLEW:
        s->crane_lever[(int)id - (int)OC_SIG_CRANE_HOIST] = value;
        break;
    case OC_SIG_CRANE_HOOK_T:
        s->crane_hook_t = value;
        break;
    case OC_SIG_CRANE_REEVING:
        s->crane_reeving = value;
        break;
    case OC_SIG_CRANE_POSE_ROPE_M:
    case OC_SIG_CRANE_POSE_LUFF_DEG:
    case OC_SIG_CRANE_POSE_BOOM_M:
    case OC_SIG_CRANE_POSE_SLEW_DEG:
        s->crane_pose[(int)id - (int)OC_SIG_CRANE_POSE_ROPE_M] = value;
        break;
    case OC_SIG_FAULT_SWITCHBOARD_TX_LOST:
        s->fault_switchboard_tx_lost = on;
        break;
    case OC_SIG_END:
    case OC_SIG_COUNT:
    default:
        break;
    }
}
