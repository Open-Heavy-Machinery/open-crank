/* SPDX-License-Identifier: Apache-2.0 */
/**
 * @file dbc_vectors.c
 * @brief Frames from open-crank's own encoders, for tools/check_dbc.py.
 *
 * open-crank.dbc is the bus contract (docs/bus-interface.md) in machine-
 * readable form. To keep the two from drifting apart, this program encodes
 * frames with the code that really puts them on the bus, decodes them with
 * open-crank's own decoders, and prints, for each frame:
 *
 *     frame,<MESSAGE>,<29-bit id, hex>,<data, hex>,<Signal>=<value>,...
 *
 * where each value is what open-crank means by that field (a decoded
 * physical value, or the raw field for enumerations and bit fields). It also
 * prints the periods the bench and the controller really use:
 *
 *     cycle,<MESSAGE>,<ms>
 *
 * tools/check_dbc.py decodes the same frames with the DBC (cantools) and
 * requires every signal to match, and every period to be the DBC's
 * GenMsgCycleTime.
 */

#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <opencrank/j1939.h>
#include <opencrank/j1939_81.h>
#include <opencrank/j1939_diag.h>
#include <opencrank/j1939_diag_tx.h>
#include <opencrank/machine_ctrl.h>
#include <opencrank/oc_crane_msgs.h>
#include <opencrank/oc_ep_msgs.h>
#include <opencrank/oc_me_msgs.h>
#include <opencrank/oc_msgs.h>
#include <opencrank/propulsion_ctrl.h>
#include <opencrank/runtime/bench.h>
#include <opencrank/runtime/crane_bus.h>
#include <opencrank/runtime/loop.h>

static void frame_head(const char *name, const J1939Frame *f) {
    printf("frame,%s,%08lX,", name, (unsigned long)f->id);
    for (uint8_t i = 0U; i < f->dlc; i++) {
        printf("%02X", (unsigned)f->data[i]);
    }
}

static void sig(const char *name, double v) {
    printf(",%s=%.6f", name, v);
}

static void end(void) {
    printf("\n");
}

static void tsc1(J1939OverrideMode mode, float rpm, float torque, uint8_t counter, uint8_t prio) {
    const J1939Tsc1 m = {
        .override_mode = mode,
        .speed_conditions = 1U,
        .mode_priority = prio,
        .requested_speed_valid = true,
        .requested_speed_rpm = rpm,
        .requested_torque_valid = true,
        .requested_torque_pct = torque,
        .message_counter = counter,
    };
    J1939Frame f;
    j1939_encode_tsc1(&m, OC_ADDR_MACHINE_CTRL, J1939_ADDR_ENGINE_1, &f);
    J1939Tsc1 d;
    if (!j1939_decode_tsc1(&f, &d) || !d.checksum_valid) {
        fprintf(stderr, "dbc_vectors: TSC1 does not decode\n");
        return;
    }
    frame_head("TSC1", &f);
    sig("OverrideControlMode", (double)d.override_mode);
    sig("RequestedSpeedControlConditions", (double)d.speed_conditions);
    sig("OverrideControlModePriority", (double)d.mode_priority);
    sig("RequestedSpeed", (double)d.requested_speed_rpm);
    sig("RequestedTorque", (double)d.requested_torque_pct);
    sig("MessageCounter", (double)d.message_counter);
    sig("MessageChecksum", (double)j1939_tsc1_checksum(&f, d.message_counter));
    end();
}

static void eec1(uint8_t mode, float demand, float actual, float rpm, uint8_t ctrl) {
    const J1939Eec1 m = { mode, true, demand, true, actual, true, rpm, ctrl };
    J1939Frame f;
    j1939_encode_eec1(&m, J1939_ADDR_ENGINE_1, &f);
    J1939Eec1 d;
    (void)j1939_decode_eec1(&f, &d);
    frame_head("EEC1", &f);
    sig("EngineTorqueMode", (double)d.torque_mode);
    sig("DriversDemandEngineTorque", (double)d.driver_demand_torque_pct);
    sig("ActualEngineTorque", (double)d.actual_torque_pct);
    sig("EngineSpeed", (double)d.engine_speed_rpm);
    sig("SourceAddressOfControllingDevice", (double)d.controlling_address);
    end();
}

static void et1(float c) {
    const J1939Et1 m = { true, c };
    J1939Frame f;
    j1939_encode_et1(&m, J1939_ADDR_ENGINE_1, &f);
    J1939Et1 d;
    (void)j1939_decode_et1(&f, &d);
    frame_head("ET1", &f);
    sig("EngineCoolantTemperature", (double)d.coolant_temp_c);
    end();
}

static void eflp1(float kpa) {
    const J1939Eflp1 m = { true, kpa };
    J1939Frame f;
    j1939_encode_eflp1(&m, J1939_ADDR_ENGINE_1, &f);
    J1939Eflp1 d;
    (void)j1939_decode_eflp1(&f, &d);
    frame_head("EFLP1", &f);
    sig("EngineOilPressure", (double)d.oil_pressure_kpa);
    end();
}

static void operator_frame(float rpm, float lever, bool reset) {
    const OcOperator m = { true, rpm, true, lever, reset };
    J1939Frame f;
    oc_encode_operator(&m, OC_ADDR_BENCH, &f);
    OcOperator d;
    (void)oc_decode_operator(&f, &d);
    frame_head("OC_OPERATOR", &f);
    sig("TargetEngineSpeed", (double)d.target_speed_rpm);
    sig("HoistLever", (double)d.hoist_demand_pct);
    sig("FaultResetButton", d.fault_reset_pressed ? 1.0 : 0.0);
    end();
}

static void pump(float pct) {
    const OcPumpCmd m = { true, pct };
    J1939Frame f;
    oc_encode_pump_cmd(&m, OC_ADDR_MACHINE_CTRL, &f);
    OcPumpCmd d;
    (void)oc_decode_pump_cmd(&f, &d);
    frame_head("OC_PUMP_CMD", &f);
    sig("PumpDisplacementCommand", (double)d.displacement_pct);
    end();
}

/* One single-frame DM1, signal by signal. */
static void dm1_frame(const char *name, const J1939Frame *f) {
    J1939Dm1 d;
    (void)j1939_decode_dm1(f->data, 8U, &d);
    frame_head(name, f);
    sig("ProtectLampStatus", (double)d.protect);
    sig("AmberWarningLampStatus", (double)d.amber_warning);
    sig("RedStopLampStatus", (double)d.red_stop);
    sig("MalfunctionIndicatorLampStatus", (double)d.mil);
    const uint32_t spn = (d.n_dtc > 0U) ? d.dtc[0].spn : 0U;
    sig("DTC1_SPN_Low", (double)(spn & 0xFFFFU));
    sig("DTC1_SPN_High", (double)((spn >> 16U) & 0x07U));
    sig("DTC1_FMI", (double)((d.n_dtc > 0U) ? d.dtc[0].fmi : 0U));
    sig("DTC1_OccurrenceCount", (double)((d.n_dtc > 0U) ? d.dtc[0].oc : 0U));
    sig("DTC1_ConversionMethod", 0.0);
    end();
}

/* The controller's own DM1, as mc_step() sends it: outside FAULT, and in
 * FAULT after a watchdog restart (SPN 520192 + 5). */
static void mc_dm1(bool fault) {
    McCtx c;
    J1939Frame out[4];
    if (fault) {
        mc_init_after_watchdog(&c, &MC_DEFAULT_PARAMS);
    } else {
        mc_init(&c, &MC_DEFAULT_PARAMS);
    }
    const size_t n = mc_step(&c, 0U, out, 4U);
    for (size_t i = 0U; i < n; i++) {
        if (j1939_id_pgn(out[i].id) == J1939_PGN_DM1) {
            dm1_frame("DM1_MC", &out[i]);
        }
    }
}

/* A DM1 the way the engine sends it: one frame, or a BAM with two codes. */
static void dm1(uint8_t red, uint8_t amber, uint8_t n_dtc) {
    J1939Dm1 m;
    memset(&m, 0, sizeof(m));
    m.red_stop = red;
    m.amber_warning = amber;
    m.n_dtc = n_dtc;
    m.dtc[0] = (J1939Dtc){ 100U, 1U, 1U };       /* SPN 100, FMI 1 */
    m.dtc[1] = (J1939Dtc){ 524287U, 16U, 126U }; /* largest SPN, FMI 16 */
    uint8_t bytes[J1939_DM1_MAX_LEN];
    const size_t len = j1939_encode_dm1(&m, bytes, sizeof(bytes));
    J1939Dm1 d;
    (void)j1939_decode_dm1(bytes, len, &d);
    if (len <= 8U) {
        J1939Frame f;
        f.id = j1939_make_id(J1939_PRIORITY_INFO, J1939_PGN_DM1, J1939_ADDR_GLOBAL, J1939_ADDR_ENGINE_1);
        f.dlc = 8U;
        memcpy(f.data, bytes, 8U);
        dm1_frame("DM1", &f);
        return;
    }
    J1939Frame bam[J1939_TP_MAX_PACKETS + 1U];
    const size_t n = j1939_bam_encode(J1939_PGN_DM1, bytes, len, J1939_ADDR_ENGINE_1, bam, J1939_TP_MAX_PACKETS + 1U);
    frame_head("TP_CM_BAM", &bam[0]);
    sig("ControlByte", (double)J1939_TP_CM_BAM);
    sig("TotalMessageSize", (double)len);
    sig("TotalNumberOfPackets", (double)(n - 1U));
    sig("Reserved", 255.0);
    sig("PGNOfPacketedMessage", (double)J1939_PGN_DM1);
    end();
    for (size_t k = 1U; k < n; k++) {
        frame_head("TP_DT", &bam[k]);
        sig("SequenceNumber", (double)k);
        uint64_t packed = 0U; /* bytes 1-7, little endian; 56 bits do not fit a double exactly */
        for (int i = 7; i >= 1; i--) {
            packed = (packed << 8U) | bam[k].data[i];
        }
        printf(",PacketData=%llu", (unsigned long long)packed);
        end();
    }
}

static void bench_only(const char *name, uint32_t id, uint32_t seq) {
    J1939Frame f;
    f.id = id;
    f.dlc = 8U;
    memset(f.data, 0xFF, sizeof(f.data));
    if (seq != 0xFFFFFFFFUL) {
        for (unsigned i = 0U; i < 4U; i++) {
            f.data[i] = (uint8_t)(seq >> (8U * i));
        }
    }
    frame_head(name, &f);
    if (seq != 0xFFFFFFFFUL) {
        sig("Sequence", (double)seq);
    }
    end();
}

/* Address Claimed (J1939-81): every NAME field, decoded by open-crank's own codec. */
static void address_claimed(const char *name, uint8_t src, const J1939Name *n) {
    J1939Frame f;
    j1939_encode_address_claimed(j1939_name_pack(n), src, &f);
    uint64_t raw = 0U;
    uint8_t from = 0U;
    J1939Name d;
    (void)j1939_decode_address_claimed(&f, &raw, &from);
    j1939_name_unpack(raw, &d);
    frame_head(name, &f);
    sig("IdentityNumber", d.identity_number);
    sig("ManufacturerCode", d.manufacturer_code);
    sig("ECUInstance", d.ecu_instance);
    sig("FunctionInstance", d.function_instance);
    sig("Function", d.function);
    sig("VehicleSystem", d.vehicle_system);
    sig("VehicleSystemInstance", d.vehicle_system_instance);
    sig("IndustryGroup", d.industry_group);
    sig("ArbitraryAddressCapable", d.arbitrary_address_capable ? 1.0 : 0.0);
    end();
}

static void request(uint32_t pgn) {
    J1939Frame f;
    j1939_encode_request(pgn, OC_ADDR_MACHINE_CTRL, J1939_ADDR_GLOBAL, &f);
    uint32_t got = 0U;
    (void)j1939_decode_request(&f, &got);
    frame_head("RequestAddressClaimed_MC", &f);
    sig("RequestedPGN", got);
    end();
}

/* The two-stroke engine's interface (v0.6): signed speeds, flags, counter and checksum. */
static void me_telegraph(float rpm, bool reset, uint8_t counter) {
    const OcMeTelegraph m = { .order_valid = true, .speed_order_rpm = rpm, .reset = reset, .counter = counter };
    J1939Frame f;
    oc_encode_me_telegraph(&m, OC_ADDR_MACHINE_CTRL, &f);
    OcMeTelegraph d;
    (void)oc_decode_me_telegraph(&f, &d);
    frame_head("OC_ME_TELEGRAPH", &f);
    sig("SpeedOrder", (double)d.speed_order_rpm);
    sig("FaultReset", d.reset ? 1.0 : 0.0);
    sig("MessageCounter", d.counter);
    sig("MessageChecksum", (double)(f.data[7] >> 4));
    end();
}

static void me_status(const OcMeStatus *m) {
    J1939Frame f;
    oc_encode_me_status(m, J1939_ADDR_ENGINE_1, &f);
    OcMeStatus d;
    (void)oc_decode_me_status(&f, &d);
    frame_head("OC_ME_STATUS", &f);
    sig("EngineSpeed", (double)d.speed_rpm);
    sig("FuelIndex", (double)d.fuel_index_pct);
    sig("StartingAirPressure", (double)d.receiver_bar);
    sig("EngineState", d.state);
    sig("LocalControl", d.local_control ? 1.0 : 0.0);
    sig("AuxiliaryBlowers", d.blowers ? 1.0 : 0.0);
    sig("Shutdown", d.shutdown ? 1.0 : 0.0);
    sig("Slowdown", d.slowdown ? 1.0 : 0.0);
    sig("RemoteControlLost", d.remote_lost ? 1.0 : 0.0);
    sig("StartBlocked", d.start_blocked ? 1.0 : 0.0);
    sig("ShutdownCause", d.shutdown_cause);
    sig("SlowdownCause", d.slowdown_cause);
    end();
}

static void me_bridge(float rpm, bool reset) {
    const OcMeBridge m = { .lever_valid = true, .lever_rpm = rpm, .reset_pressed = reset };
    J1939Frame f;
    oc_encode_me_bridge(&m, OC_ADDR_BENCH, &f);
    OcMeBridge d;
    (void)oc_decode_me_bridge(&f, &d);
    frame_head("OC_ME_BRIDGE", &f);
    sig("LeverOrder", (double)d.lever_rpm);
    sig("FaultResetButton", d.reset_pressed ? 1.0 : 0.0);
    end();
}

/* The power management interface (v0.7): orders, states, events, signed powers, slip and angle. */
static void ep_breaker(OcEpOrder g1, OcEpOrder g2, OcEpOrder g3, OcEpOrder g4, OcEpOrder shed,
                       const OcEpOrder set[OC_EP_MAX_GENERATORS], uint8_t counter) {
    const OcEpBreaker m = { .breaker = { g1, g2, g3, g4 }, .shed = shed,
                            .set = { set[0], set[1], set[2], set[3] }, .counter = counter };
    J1939Frame f;
    oc_encode_ep_breaker(&m, OC_ADDR_MACHINE_CTRL, &f);
    OcEpBreaker d;
    (void)oc_decode_ep_breaker(&f, &d);
    frame_head("OC_EP_BREAKER", &f);
    sig("Gen1BreakerOrder", d.breaker[0]);
    sig("Gen2BreakerOrder", d.breaker[1]);
    sig("Gen3BreakerOrder", d.breaker[2]);
    sig("Gen4BreakerOrder", d.breaker[3]);
    sig("ShedOrder", d.shed);
    sig("Set1Order", d.set[0]);
    sig("Set2Order", d.set[1]);
    sig("Set3Order", d.set[2]);
    sig("Set4Order", d.set[3]);
    sig("MessageCounter", d.counter);
    sig("MessageChecksum", (double)(f.data[7] >> 4));
    end();
}

static void ep_status(const OcEpStatus *m, uint8_t src) {
    J1939Frame f;
    oc_encode_ep_status(m, src, &f);
    OcEpStatus d;
    (void)oc_decode_ep_status(&f, &d);
    frame_head("OC_EP_STATUS", &f);
    sig("BusFrequency", (double)d.bus_hz);
    sig("Gen1Breaker", d.breaker[0]);
    sig("Gen2Breaker", d.breaker[1]);
    sig("Gen3Breaker", d.breaker[2]);
    sig("Gen4Breaker", d.breaker[3]);
    sig("Blackout", d.blackout ? 1.0 : 0.0);
    sig("Shed", d.shed ? 1.0 : 0.0);
    sig("Overload", d.overload ? 1.0 : 0.0);
    sig("Load", (double)d.load_kw);
    sig("Gen1Event", d.event[0]);
    sig("Gen2Event", d.event[1]);
    sig("Gen3Event", d.event[2]);
    sig("Gen4Event", d.event[3]);
    end();
}

static void ep_gen(const OcEpGen *m, uint8_t src) {
    J1939Frame f;
    oc_encode_ep_gen(m, src, &f);
    OcEpGen d;
    (void)oc_decode_ep_gen(&f, &d);
    frame_head("OC_EP_GEN", &f);
    sig("Generator", d.generator);
    sig("ActivePower", (double)d.kw);
    sig("Slip", (double)d.slip_hz);
    sig("PhaseAngle", (double)d.angle_deg);
    sig("ClosePermitted", d.close_permitted ? 1.0 : 0.0);
    end();
}

/* The crane's messages (v0.9): signed levers and spools, 12-bit fields across byte boundaries. */
static void crane_levers(float h, float l, float t, float s) {
    const OcCraneLevers m = { .valid = { true, true, true, true }, .lever_pct = { h, l, t, s } };
    J1939Frame f;
    oc_encode_crane_levers(&m, OC_ADDR_BENCH, &f);
    OcCraneLevers d;
    (void)oc_decode_crane_levers(&f, &d);
    frame_head("OC_CRANE_LEVERS", &f);
    sig("HoistLever", (double)d.lever_pct[0]);
    sig("LuffLever", (double)d.lever_pct[1]);
    sig("TelescopeLever", (double)d.lever_pct[2]);
    sig("SlewLever", (double)d.lever_pct[3]);
    end();
}

static void crane_valves(float h, float l, float t, float s, float util, OcCraneLmbState lmb) {
    const OcCraneValves m = { .valid = { true, true, true, true }, .spool_pct = { h, l, t, s },
                              .utilisation_valid = true, .utilisation_pct = util, .lmb = lmb };
    J1939Frame f;
    oc_encode_crane_valves(&m, OC_ADDR_MACHINE_CTRL, &f);
    OcCraneValves d;
    (void)oc_decode_crane_valves(&f, &d);
    frame_head("OC_CRANE_VALVES", &f);
    sig("HoistSpool", (double)d.spool_pct[0]);
    sig("LuffSpool", (double)d.spool_pct[1]);
    sig("TelescopeSpool", (double)d.spool_pct[2]);
    sig("SlewSpool", (double)d.spool_pct[3]);
    sig("LoadMomentUtilisation", (double)d.utilisation_pct);
    sig("LoadMomentState", d.lmb);
    end();
}

static void crane_sensors(float slew, float luff, float boom, float rope, float cyl) {
    const OcCraneSensors m = { true, slew, true, luff, true, boom, true, rope, true, cyl };
    J1939Frame f;
    oc_encode_crane_sensors(&m, OC_ADDR_BENCH, &f);
    OcCraneSensors d;
    (void)oc_decode_crane_sensors(&f, &d);
    frame_head("OC_CRANE_SENSORS", &f);
    sig("SlewAngle", (double)d.slew_deg);
    sig("LuffAngle", (double)d.luff_deg);
    sig("BoomLength", (double)d.boom_m);
    sig("RopePaidOut", (double)d.rope_m);
    sig("LuffCylinderPressure", (double)d.cylinder_bar);
    end();
}

int main(void) {
    tsc1(J1939_OVERRIDE_SPEED, 1500.0f, 0.0f, 0U, 3U);
    tsc1(J1939_OVERRIDE_DISABLED, 850.125f, -125.0f, 7U, 0U);
    tsc1(J1939_OVERRIDE_SPEED, 2100.0f, 125.0f, 15U, 2U);
    eec1(J1939_TORQUE_MODE_LOW_IDLE, 37.0f, -12.0f, 1499.875f, OC_ADDR_MACHINE_CTRL);
    eec1(J1939_TORQUE_MODE_NA, 0.0f, 100.0f, 0.0f, 0xFFU);
    et1(-40.0f);
    et1(88.0f);
    eflp1(0.0f);
    eflp1(412.0f);
    operator_frame(1500.0f, 85.2f, false);
    operator_frame(0.0f, 0.0f, true);
    pump(85.2f);
    pump(100.0f);
    dm1(J1939_LAMP_OFF, J1939_LAMP_OFF, 0U);
    dm1(J1939_LAMP_ON, J1939_LAMP_OFF, 1U);
    dm1(J1939_LAMP_ON, J1939_LAMP_ON, 2U); /* a BAM: TP.CM and TP.DT */
    mc_dm1(false);
    mc_dm1(true);
    bench_only("BENCH_ECHO_REQUEST", 0x18FF2EFCUL, 123456789UL);
    bench_only("BENCH_ECHO", 0x18FF2F27UL, 42UL);
    bench_only("BENCH_HANG_TEST", 0x18FF2DFCUL, 0xFFFFFFFFUL);
    {
        /* every field away from zero and from its maximum, and every field at its maximum */
        const J1939Name some = { 0x12345U, 0x5A5U, 5U, 0x11U, 0x81U, 0x55U, 0x0AU, 3U, false };
        const J1939Name full = { 0x1FFFFFU, 0x7FFU, 7U, 0x1FU, 0xFFU, 0x7FU, 0x0FU, 7U, true };
        address_claimed("AddressClaimed", J1939_ADDR_ENGINE_1, &some);
        address_claimed("AddressClaimed", J1939_ADDR_ENGINE_1, &full);
        address_claimed("AddressClaimed_MC", OC_ADDR_MACHINE_CTRL, &some);
        request(J1939_PGN_ADDRESS_CLAIMED);
        request(0x1FECAU); /* a PGN in data page 1, so that byte 2 counts */
    }

    /* The two-stroke engine's interface (v0.6). */
    me_telegraph(127.0f, false, 0U);
    me_telegraph(-63.5f, true, 9U);
    me_telegraph(0.0f, false, 15U);
    {
        const OcMeStatus running = { .speed_valid = true, .speed_rpm = 80.25f, .fuel_valid = true,
                                     .fuel_index_pct = 42.0f, .receiver_valid = true, .receiver_bar = 28.4f,
                                     .state = OC_ME_STATE_RUNNING, .blowers = true };
        const OcMeStatus alarmed = { .speed_valid = true, .speed_rpm = -45.5f, .fuel_valid = true,
                                     .fuel_index_pct = 0.0f, .receiver_valid = true, .receiver_bar = 14.2f,
                                     .state = OC_ME_STATE_SHUTDOWN, .local_control = true, .shutdown = true,
                                     .slowdown = true, .remote_lost = true, .start_blocked = true,
                                     .shutdown_cause = OC_ME_SHUTDOWN_LUBE_OIL,
                                     .slowdown_cause = OC_ME_SLOWDOWN_COOLANT };
        me_status(&running);
        me_status(&alarmed);
    }
    me_bridge(101.0f, false);
    me_bridge(-80.0f, true);

    /* The power management interface (v0.7), from the machine power's switchboard. */
    const OcSwitchboardBus *msb = oc_bench_machine("power")->switchboard;
    const OcEpOrder no_sets[OC_EP_MAX_GENERATORS] = { OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE,
                                                       OC_EP_ORDER_NONE };
    const OcEpOrder start_stop[OC_EP_MAX_GENERATORS] = { OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_OFF,
                                                          OC_EP_ORDER_ON };
    const OcEpOrder stop_start[OC_EP_MAX_GENERATORS] = { OC_EP_ORDER_OFF, OC_EP_ORDER_ON, OC_EP_ORDER_NONE,
                                                          OC_EP_ORDER_OFF };
    ep_breaker(OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_OFF, OC_EP_ORDER_NONE, OC_EP_ORDER_NONE, no_sets, 0U);
    ep_breaker(OC_EP_ORDER_NONE, OC_EP_ORDER_ON, OC_EP_ORDER_NONE, OC_EP_ORDER_OFF, OC_EP_ORDER_ON, start_stop, 9U);
    ep_breaker(OC_EP_ORDER_OFF, OC_EP_ORDER_OFF, OC_EP_ORDER_ON, OC_EP_ORDER_ON, OC_EP_ORDER_OFF, stop_start, 15U);
    {
        const OcEpStatus live = { .bus_hz_valid = true, .bus_hz = 59.73f,
                                  .breaker = { OC_EP_BREAKER_CLOSED, OC_EP_BREAKER_CLOSING, OC_EP_BREAKER_OPEN,
                                               OC_EP_BREAKER_CLOSED },
                                  .shed = true, .overload = true, .load_valid = true, .load_kw = 2017.5f,
                                  .event = { OC_EP_EVENT_NONE, OC_EP_EVENT_REFUSED, OC_EP_EVENT_REVERSE_POWER,
                                             OC_EP_EVENT_OVERLOAD } };
        const OcEpStatus dead = { .bus_hz_valid = true, .bus_hz = 0.0f,
                                  .breaker = { OC_EP_BREAKER_OPEN, OC_EP_BREAKER_OPEN, OC_EP_BREAKER_NA,
                                               OC_EP_BREAKER_NA },
                                  .blackout = true, .load_valid = true, .load_kw = 0.0f,
                                  .event = { OC_EP_EVENT_POLE_SLIP, OC_EP_EVENT_NONE, OC_EP_EVENT_NA,
                                             OC_EP_EVENT_NA } };
        ep_status(&live, msb->address);
        ep_status(&dead, msb->address);
        const OcEpGen driving = { .generator = 2U, .kw_valid = true, .kw = 903.5f, .slip_valid = true,
                                  .slip_hz = -0.047f, .angle_valid = true, .angle_deg = 7.25f,
                                  .close_permitted = true };
        const OcEpGen motoring = { .generator = 4U, .kw_valid = true, .kw = -74.0f, .slip_valid = true,
                                   .slip_hz = 31.5f, .angle_valid = true, .angle_deg = -179.5f };
        ep_gen(&driving, msb->address);
        ep_gen(&motoring, msb->address);
    }

    /* The crane's messages (v0.9). */
    crane_levers(100.0f, -100.0f, 37.25f, -0.01f);
    crane_levers(0.0f, 12.5f, -64.0f, 99.99f);
    crane_valves(100.0f, -100.0f, 33.35f, -0.05f, 97.5f, OC_CRANE_LMB_WARNING);
    crane_valves(0.0f, 0.0f, -12.4f, 55.55f, 125.0f, OC_CRANE_LMB_STOP);
    crane_valves(-1.0f, 2.0f, 0.0f, 0.0f, 0.0f, OC_CRANE_LMB_NORMAL);
    crane_sensors(359.99f, 81.975f, 60.0f, 249.9f, 280.3f);
    crane_sensors(0.0f, 1.2f, 12.7f, 2.0f, 0.0f);

    /* The periods the bench and the controller really use. */
    const OcBenchConfig *c = &OC_BENCH_SINGLE;
    static OcLoop loop; /* large: keep it off the stack */
    oc_loop_init(&loop, c, &MC_DEFAULT_PARAMS, NULL);
    printf("cycle,EEC1,%u\n", (unsigned)c->eec1_period_ms);
    printf("cycle,ET1,%u\n", (unsigned)c->et1_period_ms);
    printf("cycle,EFLP1,%u\n", (unsigned)c->eflp1_period_ms);
    printf("cycle,OC_OPERATOR,%u\n", (unsigned)c->operator_period_ms);
    printf("cycle,DM1,%u\n", (unsigned)c->dm1_period_ms);
    printf("cycle,TSC1,%u\n", (unsigned)loop.mc_period_ms);        /* one TSC1 per controller step */
    printf("cycle,OC_PUMP_CMD,%u\n", (unsigned)loop.mc_period_ms); /* one OC_PUMP_CMD per controller step */
    printf("cycle,DM1_MC,%u\n", (unsigned)MC_DM1_PERIOD_MS);
    printf("cycle,OC_ME_TELEGRAPH,%u\n", (unsigned)PC_TELEGRAPH_PERIOD_MS); /* the propulsion controller, v0.6 */
    const OcVesselConfig *vessel = oc_bench_machine("vessel")->vessel; /* the machine vessel's bench, v0.6 */
    printf("cycle,OC_ME_STATUS,%u\n", (unsigned)vessel->status_period_ms);
    printf("cycle,OC_ME_BRIDGE,%u\n", (unsigned)vessel->bridge_period_ms);
    printf("cycle,OC_EP_STATUS,%u\n", (unsigned)msb->status_period_ms); /* the machine power's switchboard, v0.7 */
    printf("cycle,OC_EP_GEN,%u\n", (unsigned)msb->gen_period_ms);
    const OcBenchConfig *crane = oc_bench_machine("crane"); /* the machine crane, v0.9 */
    printf("cycle,OC_CRANE_LEVERS,%u\n", (unsigned)crane->operator_period_ms);
    printf("cycle,OC_CRANE_VALVES,%u\n", (unsigned)loop.mc_period_ms); /* one per controller step */
    printf("cycle,OC_CRANE_SENSORS,%u\n", (unsigned)crane->crane->sensors_period_ms);
    return 0;
}
