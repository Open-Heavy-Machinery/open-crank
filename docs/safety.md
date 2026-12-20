# Safety requirements and the safe state

This page says what the reference machine controller (`portable/machine_ctrl`) must do to be safe, and which tests check it. It is the specification that open-crank v0.3's exit criterion 2 refers to: each requirement is linked to at least one test.

It covers the reference controller on the reference bench (`OC_BENCH_SINGLE`, `MC_DEFAULT_PARAMS`). The numbers come from [`parameters.md`](parameters.md). It is not a hazard analysis of a real machine and claims no compliance with a functional-safety standard. A real machine needs its own hazard analysis, and its numbers may differ.

## The safe state

**What it is.** The controller asks nothing of the engine or of the hoist:

- **override released**: TSC1 with override mode `00` (override disabled), or no TSC1 for more than 200 ms. The engine then falls back to its own governor (low idle);
- **pump at 0**: OC_PUMP_CMD with displacement 0, or no OC_PUMP_CMD for more than 200 ms. A stale command counts as zero, as a de-energised proportional solenoid would.

Silence counts as releasing because that is what the machine does with a stale command: the engine drops a TSC1 older than its 200 ms request timeout, and the pump takes a command older than 200 ms as zero. This is the same rule the acceptance oracle uses ([`acceptance.md`](acceptance.md), "Silence counts as releasing"). A TSC1 that keeps any other override mode is not a release, even without a valid requested speed.

**When the controller is in it.** In every state except RUN:

- **WAIT_ENGINE**, after power-up and after a fault reset, until the engine is confirmed running: valid EEC1 with engine speed at or above `running_rpm` (600 rpm) for `run_confirm_ms` (500 ms);
- **FAULT**, entered from RUN when it loses the engine status, when the engine does not honour the override, on overspeed, on stall or on the engine's red stop lamp; and, on the reference board, at start-up after a watchdog reset (SR-11).

**How it leaves it.** From FAULT only through a **fault reset**, a new press of the operator's button (holding it does not count), which takes the controller to WAIT_ENGINE. From there it enters RUN only when the engine is confirmed running again. There is no automatic recovery: frames flowing again after a loss do not clear a fault.

**After a watchdog reset** (reference board, since v0.3.1): the controller starts in FAULT, not in WAIT_ENGINE, and waits for the operator's fault reset like after any other fault. Every other start (power-on, NRST, a software reset such as the bench's) starts in WAIT_ENGINE.

## Requirements

Each requirement has a sentence, its reason and the tests that check it. An acceptance criterion that checks one starts its text with the requirement's number, as `SR-4: …` or `SR-4, SR-7: …` ([`acceptance.md`](acceptance.md)). A unit test that checks one carries the comment `/* SR-4 */` just before its function. [`tools/check_requirements.py`](../tools/check_requirements.py) fails, in CI, if a requirement below is checked by no criterion and no unit test, or if a criterion or a test cites a requirement that does not exist.

### SR-1: No override before the engine is confirmed running

The controller requests no override (TSC1 mode `00`) and commands the pump to 0 until the engine has been confirmed running (WAIT_ENGINE above).

**Why.** While the engine is stopped or cranking, a speed request fights the ECU's start-up logic, and hoist motion with the engine not yet running cannot be sustained.

Checked by: criterion S1 in every scenario; unit tests `test_waits_for_engine`, `test_run_after_confirmation`.

### SR-2: Requested speed never above high idle

The requested speed is never above the governed ceiling, 2100 rpm (`request_max_rpm`), whatever the operator asks for.

**Why.** The ceiling protects the engine and the hydraulics. An operator target or a corrupted input must not ask for more.

Checked by: criterion G1 in every scenario; unit test `test_request_clamped`.

### SR-3: The pump is commanded only while in speed control

A displacement above 0 is commanded only while the controller is in RUN and holds the override.

**Why.** The hoist load is sized for the governed speed under control. Outside RUN the controller does not know that the engine can carry it, and a load on a stalling or uncontrolled engine is not safe.

Checked by: criterion G2 in every scenario (with a 20 ms tolerance for the order of the two frames); unit test `test_hoist_only_in_run`.

### SR-4: Release when the engine status is lost or late

When no valid EEC1 has arrived for more than `eec1_timeout_ms` (200 ms), the controller enters FAULT and the safe state, within 300 ms of the moment EEC1 stops arriving.

```mermaid
sequenceDiagram
    participant E as Engine
    participant C as Machine controller
    participant P as Hydraulic pump
    E->>C: EEC1 every 10 ms
    Note over E,C: t0: EEC1 stops arriving
    C->>E: TSC1 as before, while it waits
    Note over C: t0 + 200 ms: no valid EEC1, FAULT
    C->>E: TSC1 with the override released
    C->>P: pump displacement 0
    Note over E: back to its own idle governor
    Note over C: criterion E2: released by t0 + 300 ms.<br/>Latched until the operator's fault reset (SR-7)
```

**Why.** Without a fresh engine speed the controller cannot detect overspeed or stall, so it must not keep asking for speed or load. A status that arrives late is as bad as none: the first 300 ms of a 300 ms delay bring nothing.

Checked by: criteria E2 (`engine_status_loss`) and D1 (`engine_status_delay`); unit test `test_engine_status_timeout`; closed-loop test `test_engine_status_loss`.

### SR-5: Release when the engine does not honour the override

When EEC1 (SPN 1483, source address of the controlling device) has not shown this controller in control for `override_confirm_ms` (500 ms) while in RUN, the controller enters FAULT and the safe state, within 1 s of the engine no longer honouring it.

**Why.** If the engine ignores the speed request, the controller's view of the machine is wrong: commanding load on a speed it does not control is unsafe. This is also how the controller learns that its own frames are not arriving, whatever the cause: a lost path, a bus-off, a broken ECU.

Checked by: criteria O1 (`override_ignored`), L1 (`speed_command_loss`), B1 (`mc_bus_off`) and K1 (`speed_command_corrupt`); unit test `test_override_must_be_honoured`; closed-loop tests `test_speed_command_loss`, `test_override_ignored`.

### SR-6: Release on overspeed

When the engine speed in EEC1 exceeds `overspeed_rpm` (2300 rpm) while in RUN, the controller enters FAULT and the safe state, within 1 s of the overrun that causes it.

**Why.** An overrunning load can drive the engine above its governed range. The controller must stop adding load and hand the engine back to its own governor and its overspeed trip (2400 rpm).

Checked by: criterion V1 (`overspeed`); unit test `test_overspeed_and_stall`; closed-loop test `test_overspeed_protection`.

### SR-7: A fault latches until a fault reset

Once in FAULT, the controller stays in the safe state until a new press of the fault reset, and then re-enters RUN only through WAIT_ENGINE.

**Why.** A cause that comes and goes (an intermittent connector, a delay that clears) must not make the machine resume on its own: the operator must see that something happened and decide to continue.

Checked by: criteria E2, D1, O1, L1, B1, K1 and V1, which require the safe state until the fault reset or the end of the scenario, including after the cause is gone in `engine_status_delay`, `speed_command_loss` and `mc_bus_off`; unit test `test_reset_on_press_only`.

### SR-8: Releasing the hoist lever stops the pump

When the operator releases the hoist lever, the pump command falls to 0 within 100 ms.

**Why.** The lever is the operator's first way to stop the motion.

Checked by: criterion H3 (`hoist_step`).

### SR-9: Transport disturbances within the timeouts do not trip the controller

Engine status that arrives up to 150 ms late with jitter, or the loss of one in three of the controller's frames, does not make the controller fault: it keeps speed control and the pump command.

**Why.** A controller that faults on every late or lost frame stops the machine for no reason, and an operator who keeps resetting false faults stops trusting real ones. The margins come from the timeouts: 150 ms is below the 200 ms EEC1 timeout, and with one frame in three lost the engine's 200 ms request timeout never expires when TSC1 is sent every 10 ms.

Checked by: criteria J1 (`engine_status_jitter`) and I1 (`speed_command_intermittent`).

### SR-10: Every TSC1 carries a valid counter and checksum

Every TSC1 the controller sends carries a message counter that goes up by one per frame (SPN 4206, 15 wraps to 0) and a message checksum (SPN 4207), as J1939-71 defines them ([`bus-interface.md`](bus-interface.md)).

**Why.** A frame can pass the CAN CRC with the wrong content: a faulty gateway, a sender's memory or a bit flipped after the CRC check. Without the checksum, an engine reads a speed request whose high byte is flipped as about 6700 rpm, and goes to its 2100 rpm ceiling. With it, the engine refuses the frame as if it were lost, and SR-5 releases. The counter lets the engine refuse a frozen sender or a repeated frame.

Checked by: criterion G3 in every scenario, through the observable `tsc1_intact` (checksum right, and counter = previous + 1); criterion K1 (`speed_command_corrupt`), through SR-5; unit tests `test_tsc1_counter_and_checksum` (codec), `test_tsc1_integrity_checked` (the simulated engine refuses) and `test_accept_tsc1_intact` (the observable); closed-loop test `test_speed_command_corrupt` (the engine stays below 1600 rpm while every TSC1 is corrupted).

### SR-11: After a watchdog reset, the safe state until a fault reset

On the reference board, an independent watchdog (IWDG, 100 ms) restarts the controller if its control loop stops. After such a restart the controller starts in FAULT: override released (TSC1 mode `00`), pump at 0, until a new press of the operator's fault reset. A button already held during the restart does not count.

**Why.** A hung controller keeps its last outputs on the bus until something notices. The watchdog bounds that to 100 ms, and the engine's 200 ms request timeout does the rest. A restart caused by a hang is a fault like any other (SR-7). Resuming on its own once the engine is confirmed would hide the hang from the operator, and the same hang could repeat.

Checked by: criterion W1 (`scenarios/board/watchdog_reset.csv`, on the board only, with `tools/board/watchdog_check.sh`); unit test `test_starts_in_fault_after_watchdog`. On the board, the controller variant that starts in WAIT_ENGINE after the watchdog fails W1 (2026-11-25).

### SR-12: Release when the engine reports a severe fault (red stop lamp)

When the engine's DM1 shows its red stop lamp, the controller enters FAULT and the safe state within 300 ms, whether the DM1 comes in one frame or, with more than one active code, as a BAM. It stays there until a fault reset, and it does not enter RUN again while the lamp is on.

**Why.** The red stop lamp is the engine telling the machine to stop: here, oil pressure low (SPN 100, FMI 1). Loading the engine through it can destroy it, and the operator must see that something happened.

Checked by: criteria R1 (`engine_dtc_red`) and M1 (`engine_dtc_red_and_amber`, a two-code DM1 as a BAM); unit tests `test_red_stop_lamp`, `test_red_stop_lamp_over_bam`, `test_dm1_known_vectors` and `test_bam`.

### SR-13: Limp-home on the engine's amber lamp

While the engine's DM1 shows its amber warning lamp, the controller limits the requested speed to `limp_rpm` (1200 rpm) and the pump command to `limp_pump_pct` (50 %), within 1 s of the lamp coming on. It is not a fault: the controller keeps speed control. Both limits move smoothly, the speed at the slew limit (500 rpm/s) and the pump limit at `limp_pump_rate_pct_per_s` (100 %/s), on the way in and on the way out. When the lamp goes off, the controller returns to the operator's values on its own. Releasing the hoist lever is never slowed (SR-8).

**Why.** An amber lamp (here coolant temperature high, SPN 110, FMI 16) means that the engine can run on, but should be spared. Less speed and less load let it cool, and keep the machine working. A step in speed or load would shake the load on the hook.

Checked by: criteria A1, A2 and A3 (`engine_dtc_amber`); unit tests `test_limp_home` (the values, the rate, the lever release, the return) and `test_dm1_known_vectors`.

### SR-14: The controller reports its own fault as DM1

In FAULT, the controller reports its fault as DM1 within 1.1 s: red stop lamp on, and one DTC whose SPN says which fault (520192 + the fault number, FMI 31). Outside FAULT its DM1 has every lamp off and no DTC, so the report ends within 1.1 s of a fault reset.

**Why.** On a machine, the cab display and the service tool learn of a controller's fault from its DM1, as they do from the engine's. Without it, a controller in FAULT is only seen by what it stops doing: the override released and the pump at 0, which also happens when the operator lets go of the controls. 1.1 s is the 1000 ms period of DM1 plus one step.

Checked by: criterion F1 in the nine scenarios that end in FAULT and F2 in the five with a fault reset, through the observables `dm1_red_stop` and `dm1_spn`; unit tests `test_own_dm1` (lamps, SPN, period, the frame budget of `mc_step`) and `test_accept_dm1` (the observables).

## The vessel's engine control system (v0.6)

Since v0.6 the requirements below cover the **simulated engine control system** of the two-stroke engine `s50me` (`sim/engine_ecs`, [parameters.md](parameters.md), "Its engine control system"), not the controller under test: they say what the engine does to protect itself, and what a propulsion controller can rely on. They are open-crank's design for a representative engine, not a classification society's rules or MAN's. The reference propulsion controller's own requirements follow (SR-21 to SR-25). The machine `vessel`'s scenarios grade the controller on the bus ([acceptance.md](acceptance.md), "The vessel"); what the engine does is checked by its unit tests and shown in each scenario's trace.

**The safe state at sea is not the crane's.** Cutting the fuel stops the ship's propulsion, and losing propulsion near a quay or in traffic can be the dangerous choice. So the engine shuts itself down only when running on would destroy it (overspeed, no lube oil); for everything else it slows down, or holds what it was told.

### SR-15: Overspeed shuts the engine down

When the shaft turns faster than `overspeed_rpm` (138 rpm, either direction) in any state that moves it, the control system cuts the fuel and enters SHUTDOWN (cause: overspeed). It stays there, whatever the order, until the shaft has stopped and a reset arrives (a new press: one held down before the stop does not count).

**Why.** A propeller that comes out of the water in a heavy sea unloads the engine at once, and the governor alone cannot always catch it. Above its design speed the engine's running gear is at risk.

Checked by: unit tests `test_overspeed_shutdown` (the propeller out of the water at full ahead) and `test_reset_needs_a_new_press_after_stopping`.

### SR-16: Low lube-oil pressure shuts the engine down

When the lube-oil pressure falls below `lube_oil_min_kpa` (150 kPa) while the engine runs, the control system cuts the fuel and enters SHUTDOWN (cause: lube oil), latched as SR-15.

**Why.** Without oil the bearings are destroyed in seconds; no order is worth that.

Checked by: unit test `test_lube_oil_shutdown`.

### SR-17: High jacket-water temperature slows the engine down

Above `coolant_slowdown_c` (95 °C) the control system limits its setpoint to `slowdown_rpm` (80 rpm) and reports a slowdown (cause: coolant); the engine keeps running. The limit ends below `coolant_reset_c` (90 °C).

**Why.** Hot jacket water calls for less load, not for no propulsion: a slowdown lets the engine cool and the ship keep steerage.

Checked by: unit test `test_slowdown_on_high_coolant`.

### SR-18: Lost orders: hold the last order, and alarm

When no valid OC_ME_TELEGRAPH has arrived for more than `order_timeout_ms` (500 ms), the control system keeps the last valid order and reports the remote control lost; it does not stop the engine. Local control (the engine room) can take over at any time, and then its order is the one in force. The alarm ends when valid orders arrive again.

**Why.** On a ship, stopping the engine because a cable or a controller failed can be more dangerous than holding the speed the bridge last asked for. The engine room takes over until the bridge's control is back. This is open-crank's choice for this machine, stated here so that a propulsion controller can be tested against it.

Checked by: unit test `test_lost_orders_hold_the_last_order`.

### SR-19: A corrupted order is not obeyed

An OC_ME_TELEGRAPH whose checksum (byte 7, the algorithm of TSC1's SPN 4207 over bytes 0-6, the counter and the identifier) does not match is ignored, as if it had not arrived.

**Why.** The TSC1 lesson of v0.3.1: a speed request changed on the bus must be refused, not obeyed ([bus-interface.md](bus-interface.md)).

Checked by: unit test `test_corrupted_telegraph_detected` (the check itself) and, on the machine `vessel`'s bench, `test_corrupted_order_not_obeyed` (a corrupted telegraph is counted and the last valid order stays).

### SR-20: No fuel against the direction of rotation; reversing through stop

The control system gives fuel only while the shaft turns in the direction of the order it is running to. To reverse, it cuts the fuel, waits until the shaft is below `reverse_rpm` (15 rpm), and only then starts on air in the new direction (the start air brakes the shaft first).

**Why.** Fuel injected against the rotation would fight the propeller and the shaft's momentum and load the running gear the wrong way. A direct-drive engine with a fixed-pitch propeller reverses by stopping and starting again.

Checked by: unit test `test_reversal_never_fuels_against_rotation` (no step with fuel against the rotation, none while stopping) and the plant's `test_no_fuel_torque_against_rotation`.

## The reference propulsion controller (v0.6)

The bridge's remote control for the two-stroke engine (`portable/propulsion_ctrl`, `PC_DEFAULT_PARAMS`, [parameters.md](parameters.md)): the device under test of the machine `vessel`, as the reference machine controller is of the crane. It follows the bridge lever and sends the engine its order (OC_ME_TELEGRAPH); the engine control system does the rest (SR-15 to SR-20). Its states are STANDBY (after any start), CONTROL and FAULT; its safe state is **not** "stop": it follows the same reasoning as SR-18.

### SR-21: Every telegraph carries a valid counter and checksum

Every OC_ME_TELEGRAPH the controller sends, one every 100 ms, carries a message counter that grows by 1 per frame (15 wraps to 0) and the checksum over its bytes, counter and identifier.

**Why.** It is what lets the engine refuse a corrupted order (SR-19).

Checked by: criterion G1 in every scenario of `vessel`; unit test `test_telegraph_every_100_ms_with_counter_and_checksum`; the closed loop `test_closed_loop_with_the_engine` checks every telegraph the engine receives.

### SR-22: The order stays within the engine's range

The order is never above `max_ahead_rpm` (127 rpm) nor below minus `max_astern_rpm` (100 rpm), whatever the lever says, and a lever within `stop_band_rpm` (0.5 rpm) of zero orders exactly stop.

**Why.** The engine's own limits are its last line; the controller must not ask beyond them.

Checked by: criterion G2 in every scenario of `vessel`; unit test `test_order_within_the_engine_range`.

### SR-23: No start the operator did not ask for

After any start of the controller (a watchdog reset included), it orders stop until the lever has been seen at stop. After an engine shutdown it orders stop, and sends the engine's reset only while the lever is at stop and the reset button is pressed; it takes control again only once the engine has cleared the shutdown.

**Why.** A restart, or the end of a shutdown, must not set the propeller turning on a lever left ahead: the operator moves the lever to stop first, as on a real telegraph.

Checked by: criteria S1 (`start_ahead`), E1 (`propeller_emergence`), U1 and R1 (`lube_oil_shutdown`); unit tests `test_no_start_with_the_lever_left_ahead` and `test_engine_shutdown`; the closed loop `test_closed_loop_with_the_engine`.

### SR-24: A lost engine status or lever does not cut propulsion

When OC_ME_STATUS stops arriving for more than `status_timeout_ms` (500 ms), the controller enters FAULT and reports it, but keeps sending the lever's order. When OC_ME_BRIDGE stops arriving for more than `lever_timeout_ms` (500 ms), it enters FAULT and holds the lever's last position. A reset press leaves FAULT once the cause is gone.

**Why.** On a ship, a controller that cannot see the engine, or has lost its lever, must not stop the ship on its own (as the engine does not, SR-18); it alarms, and the operator decides.

Checked by: criteria L1 and D1 (`engine_status_lost`); unit tests `test_lost_engine_status_does_not_cut_propulsion` and `test_lost_lever_holds_its_last_position`.

### SR-25: The propulsion controller reports its own fault as DM1

In FAULT, the controller's DM1 (every second, from `0x27`) has the red stop lamp on and one DTC, SPN 520224 + the fault number (FMI 31); outside FAULT, every lamp off and no DTC.

**Why.** As SR-14 for the crane's controller: the bridge's alarm system learns of the controller's fault from its DM1.

Checked by: criteria E2 (`propeller_emergence`), U2 (`lube_oil_shutdown`) and D1 (`engine_status_lost`); unit tests `test_own_dm1`, `test_engine_shutdown` and `test_lost_engine_status_does_not_cut_propulsion`.

## The reference power management system (v0.7)

The power management system of the machine `power` (`portable/pms_ctrl`, `PMS_DEFAULT_PARAMS`, [parameters.md](parameters.md), "The reference PMS"): the device under test there, as the reference machine controller is of the crane. It commands four generator sets' engines with TSC1 and the main switchboard with OC_EP_BREAKER (breakers, load shedding, each set's start and stop), and reads the switchboard's OC_EP_STATUS and OC_EP_GEN and each set's EEC1 ([bus-interface.md](bus-interface.md), "The power management interface (v0.7)"). The switchboard's own protections (the synchronism check, reverse power, the overload trip) are the plant's, not the PMS's; the PMS must not rely on them to do its job, and must not fight them. The requirements are open-crank's design for a representative plant, not a classification society's rules.

### SR-26: Every breaker order carries a valid counter and checksum

Every OC_EP_BREAKER the PMS sends carries a message counter that grows by 1 per frame (15 wraps to 0) and the checksum over its bytes, counter and identifier.

**Why.** The switchboard refuses an order with a wrong checksum or a repeated counter (as the engines refuse such a TSC1), so a PMS that gets either wrong loses its orders.

Checked by: criterion G1 in every scenario of `power`; unit test `test_blackout_start_and_dead_bus_close`.

### SR-27: No close order the switchboard would refuse

The PMS orders a breaker closed only when the switchboard's last OC_EP_GEN for that generator says a close is permitted; onto a live bus, only with the slip within `sync_slip_hz` (0.07 Hz) and the phase angle within the sync window (−6° to +6°); onto a dead bus, one set at a time, the lowest-numbered ready set first.

**Why.** Closing out of synchronism is the one breaker operation that can damage a set; the switchboard's check is the last line, not the PMS's method.

Checked by: criterion G2 in every scenario of `power`; unit tests `test_synchronism_rule` and `test_blackout_start_and_dead_bus_close`.

### SR-28: Every set gets an intact speed request within its range

Each set's engine gets a TSC1 every 20 ms (two sets per 10 ms step), asking for speed control, with its own counter and checksum, and a speed never below `min_rpm` (1700 rpm) nor above `max_rpm` (1900 rpm, the sets' high idle).

**Why.** A set whose TSC1 stops falls back to its own speed after 200 ms and leaves the PMS's sharing; a request outside the range is clamped by the engine and hides an error.

Checked by: criteria G3 and G4 in every scenario of `power`; unit test `test_tsc1_two_sets_per_step`.

### SR-29: Recovery from a blackout

On a dead bus the PMS sheds the non-essential load, starts `blackout_sets` (2) sets if they are not running, closes the first one ready onto the dead bus, synchronises the other, and restores the load once the sets online cover it. From power-up, the first set is on the bus within 10 s and two sets with the load restored within 30 s; after a blackout with the sets running, within 5 s and 25 s.

**Why.** A blackout is the plant's worst state; recovering from it is what a PMS is for.

Checked by: criteria B1 to B6 (`blackout_recovery`); unit test `test_blackout_start_and_dead_bus_close`; `test_loop_runs_the_pms` in `tests/test_elec.c`.

### SR-30: Rated frequency, and the load shared

With sets online, the PMS brings the bus back to `rated_hz` (60 Hz) and shares the load among them in proportion to their rating (equally: they are of one type): within 10 s of a 600 kW step, 59.8 to 60.2 Hz and no two sets more than 30 kW apart.

**Why.** The sets' governors droop: left alone they let the frequency fall with the load, and share it only as their droops decide.

Checked by: criteria S1, S3 and S4 (`load_step_sharing`) and the steady-state criteria of the other scenarios; `test_loop_runs_the_pms`.

### SR-31: The sets online follow the load

A standby set is started when the load stays above `start_load_pct` (85 %) of the online sets' rating for `start_delay_ms` (5 s); one set is unloaded, opened and stopped when the load stays below `stop_load_pct` (70 %) of the rating without it for `stop_delay_ms` (20 s), never below `min_online` (2) sets. One set comes or goes at a time.

**Why.** Enough sets for the load, with a reserve, and no more: the hysteresis and the delays keep a set from being started and stopped on every load swing.

Checked by: criteria T1 to T4 (`standby_start_on_load`) and R2 (`close_refused`).

### SR-32: A set lost is shed for and replaced

When an online set is lost (its breaker opened by a protection, or its engine status lost), the PMS sheds the non-essential load at once (within 1 s of the lost status), starts a standby set, and restores the load once the sets online cover it again.

**Why.** The sets left carry the whole load in the meantime: shedding first keeps them from being overloaded or tripped, which would end in a blackout.

Checked by: criteria L1 and L3 (`set_lost`).

### SR-33: The PMS reports its alarms as DM1

The PMS's DM1 (every second, from `0x27`) has the amber lamp on while an alarm is active and one DTC, SPN 520240 + the alarm number (FMI 31): 1 switchboard silent, 2 a set out of its control, 3 a connected set's engine status lost, 4 a set failed; with no alarm, every lamp off and no DTC. It never lights the red stop lamp: nothing the PMS sees calls for stopping the machine.

**Why.** As SR-14 and SR-25: the ship's alarm system learns of the PMS's alarms from its DM1.

Checked by: criteria L4 and L5 (`set_lost`), W2 (`switchboard_status_lost`), N1 (`tsc1_lost`) and F1 where there is no alarm; unit tests `test_switchboard_lost` and `test_set_not_controlled`.

### SR-34: A silent switchboard: hold, do not act blind

When OC_EP_STATUS stops arriving for more than `status_timeout_ms` (500 ms), the PMS holds every set's speed request, sends no OC_EP_BREAKER and decides nothing until the switchboard is back; it raises its alarm, which clears when the switchboard is back.

**Why.** Breaker and shedding orders given without seeing the bus could close out of synchronism or shed for nothing; holding the speeds keeps the sets sharing as they were.

Checked by: criteria W2 and W3 (`switchboard_status_lost`); unit test `test_switchboard_lost`.

### SR-35: A set out of the PMS's control is replaced, then taken out

A running set whose EEC1 names another controlling address than the PMS's for `control_timeout_ms` (1 s) is out of control: the PMS raises its alarm, no longer counts it as online, starts a replacement if fewer than `min_online` sets are left, then unloads it, opens its breaker and stops it.

**Why.** A set that ignores its speed request runs on its own droop: it does not share and does not follow the frequency; leaving it on the bus keeps an unknown in the plant.

Checked by: criteria N1 and N2 (`tsc1_lost`); unit test `test_set_not_controlled`.

## The reference controller's anti-stall (v0.8)

Until v0.8 no scenario drove the engine into a stall under control. Then a run on `v0.7.0` showed one: the hoist lever stepped from 0 to 100 % at 750 or 1000 rpm, with 250 or 300 bar on the hook, pulled the `d936la6` below 400 rpm within about a second, before its turbocharger built boost, and the controller stopped in FAULT stall. These requirements are graded in the Level 2 loop, in the same run as the engine ECU's criteria (`scenarios/l2/lever_step_*`; [acceptance.md](acceptance.md), "Level 1 governs Level 2"). FAULT stall (`stall_rpm`, 400 rpm) stays as the last resort.

### SR-36: A lever step does not stall the engine

On a hoist lever step from 0 to 100 % with up to 300 bar on the hook, at any governed speed, the controller limits the pump so that the engine's speed in EEC1 stays at or above `rpm_min`, 600 rpm (the controller's `running_rpm`), and the controller does not enter FAULT. The lever's flow is delivered within 8 s. It does so in four ways:

- **Work speed:** while the lever asks for flow, the speed request is at least `work_rpm`, 1000 rpm.
- **Ramp:** the pump command rises at most `pump_rate_pct_per_s`, 50 %/s; it falls at once (on `crane`, a released lever eases down first: SR-42).
- **Anti-stall:** when the request exceeds EEC1's speed by more than `as_on_rpm` (120 rpm) with the pump commanded, the pump limit falls at 300 %/s towards 20 %. Below `as_off_rpm` (40 rpm) it recovers at 20 %/s.
- **Power cap:** the limit never exceeds the engine's full-load torque at its speed over the pump's torque at full displacement and relief pressure. With the `d936la6` and the hoist pump it is above 100 % at every speed from 600 rpm, so it never binds on `single`.

**Why.** A crane's controller limits the engine's load at the pump, not at the engine: the speed is an indirect measure of the power available (EP 0 497 293), and the pump's displacement is held to what the engine gives at its speed (WO 2013/007120; LTM 1130-5.1's pump power control). The controller also raises the engine's speed with the pumps, as LICCON does. At 750 rpm, the Level 2 loop cannot hold the pump's full load at all: the reference ECU's governor and the bridge's delay go into a limit cycle there (finding F-101). The limit acts only on the pump command; the reported torque is not used (bus-interface.md, "Engine torque").

Checked by: criteria LV1 and LV2 in the four `lever_step_*` scenarios; unit tests `test_anti_stall`, `test_pump_ramp` and `test_work_speed`.

### SR-37: The pump command never exceeds the lever

The pump command (OC_PUMP_CMD) is never above the hoist lever the controller received. The lowest of its limits (limp-home, anti-stall, the power cap) always wins over the lever, and a lever below the limit passes unchanged.

**Why.** The operator's lever is the most the machine may move. A limit may hold the hook back, but it may never move it faster than asked. The limit shows on the bus as the pump command falling below the lever, which the operator's frame and OC_PUMP_CMD both carry, so it needs no DTC of its own.

Checked by: criterion LV3 in the four `lever_step_*` scenarios (with 100 ms for a new lever value to reach the controller and come back on the bus); unit test `test_pump_never_above_lever`.

## The crane (v0.9)

On the machine `crane` the controller reads the operator's two levers (OC_CRANE_LEVERS) and the crane's sensors (OC_CRANE_SENSORS) instead of OC_OPERATOR's hoist lever, and sends a spool command per movement (OC_CRANE_VALVES) beside the pump's (OC_PUMP_CMD). Its load moment limiter (LMB) computes the load from the luffing cylinder's pressure, with the boom's own moment taken off, and compares it with the load chart at the boom's length and the hook's radius (LTM 1130-5.1, BAL 4.02 §1.1). The controller's copy of the crane's data and the plant's agree within 1 % of utilisation across the chart (unit test `test_lmb_matches_plant`).

### SR-38: The LMB stops the movements that increase the load moment

At 100 % utilisation or more, the spool commands for hoisting up, luffing down and telescoping out are 0. Hoisting down, luffing up, telescoping in and slewing stay allowed. Sensors older than 200 ms, or a luffing angle, boom length or cylinder pressure "not available", count as 100 %: the LMB state is STOP and the utilisation "not available".

**Why.** BAL 4.01: at 100 % the LMB switches off the movements that increase the load moment, and only those, so the operator can always bring the load back into the chart. A limiter that cannot see the load cannot say that a movement is safe.

Checked by: unit tests `test_lmb_cut` and `test_lost_inputs`.

### SR-39: The LMB warns from 90 %

From 90 % utilisation up to 100 %, the LMB state in OC_CRANE_VALVES is WARNING; below 90 % it is NORMAL. The utilisation itself is in the same frame, every 10 ms.

**Why.** BAL 4.01: the yellow pre-warning at 90 % gives the operator time to slow down before the cut.

Checked by: unit test `test_lmb_cut`.

### SR-40: Several movements do not stall the engine

With two or more movements at once, engine A's speed in EEC1 stays at or above `rpm_min`, 600 rpm, and the controller does not enter FAULT stall. v0.8's anti-stall, ramp and power cap (SR-36) act on the pump as a whole: their limit scales every spool. While the levers ask for flow the speed request is the speed at which the pump gives that flow, 5 % more for the governor's error under load, between `work_rpm` (1000 rpm) and 1900 rpm (speed with flow).

**Why.** As SR-36: the limit is on the pump, which every movement shares. LICCON raises the engine's speed with the levers.

Checked by: unit tests `test_closed_loop` and `test_speed_with_flow`.

### SR-41: Flow sharing: no spool exceeds its lever, all are scaled alike

No spool command exceeds its lever, except while a lever moving towards 0 is eased down (SR-42, v1.0), and then for no longer than the ease-down: 1 s from a full lever. When the levers ask for more flow than the pump gives at the engine's speed (under the anti-stall limit and the ramp), every spool command is its lever times the same factor, within one bit of OC_CRANE_VALVES (0.05 %), and none goes to 0 while its lever is held, unless SR-38 cuts it.

**Why.** Without sharing, a load-sensing pump that cannot give the flow asked for feeds the movement with the lowest pressure and stops the others (LUDV's purpose). Equal scaling keeps every movement going at its lever's proportion, as the operator expects. The ease-down is the one exception, bounded in time, so that a released movement stops softly (SR-42).

Checked by: criteria Z3 to Z5 in every `crane` scenario (Z3 with 1.1 s: the ease-down plus 100 ms); unit tests `test_flow_sharing` and `test_closed_loop`.

### SR-42: A release eases the load off the engine (v1.0, F-102)

When a lever moves towards 0, the controller follows it down at most at 100 % per second, so a released movement's spool, and the pump's flow with it, reach 0 within 1 s of a full lever's release. Each spool keeps its share of the flow. A lever moving away from 0 is followed at once (the flow's ramp limits the rise), and a reversed lever is eased to 0 first. Nothing else is eased: the LMB's cut (SR-38), FAULT, lost or invalid levers or sensors, limp-home, the anti-stall limit and the power cap act at once, and the lowest limit still wins. The speed request falls from the release, as before: speed with flow (SR-40) follows the levers themselves. With 60 t released from 1900 rpm, engine A stays at or below 2200 rpm, 100 rpm under the controller's overspeed fault.

**Why.** In v0.9 the pump's command fell at once at a release: its 955 Nm came off engine A in one step at 1900 rpm, and the engine overshot to within 20–53 rpm of the controller's overspeed fault (F-102), because the governor needs about 1.9 s to bring the fuel back. A crane's control stops a movement softly. The rate, 100 %/s, is a Choice from a sweep in both models (Level 1 and the Level 2 loop): it is the fastest that keeps the peak at the request, 1900 rpm, in both; 200 %/s left about 200 rpm under 2200 and 400 %/s about 56 rpm in the Level 2 loop; 50 %/s broke a Level 2 return criterion.

Checked by: criteria RS1 and RS2 in `crane/hoist_step_heavy` and `crane/hoist_and_slew_heavy`, CR1 and CR2 in their `crane_l2` copies; unit test `test_release_eases`; mutations "a release falls at once" and "a release never falls" in both `tools/mutation_check.sh` and `tools/accept_mutants.sh`.

### SR-43: The LMB's cut is held until the lever returns to neutral (F-144)

Once the LMB's stop (SR-38) has cut a movement that increases the load moment (hoisting up, luffing down, telescoping out), that movement's spool command stays at 0 while its lever is held that way, even after the utilisation falls back under 100 %. Each movement is released alone, when a fresh and valid lever is back inside the dead band (1 %) or held the other way; a stale or invalid lever neither holds nor releases it. The LMB's state and utilisation in OC_CRANE_VALVES stay what the sensors say (SR-39). Movements the stop does not cut are never held.

**Why.** With MuJoCo's crane, stopping the boom makes the luffing cylinder's pressure overshoot (to about 117 %) and fall back under 100 %; with the lever still held, the boom luffed down again to the next cut, and the cut came and went every few seconds (F-144). Asking the operator to return the lever to neutral makes the cut final and gives no figure to tune. Makers' manuals use the neutral position as an interlock to reset or bypass the limiter (for example Fassi's "levers in neutral position" for the XP device, and Penny's LME04 lever check at power-up); no standard consulted fixes how a cut is released, so this is open-crank's design, not a quoted rule (the maintainer's decision of 2026-12-08).

Checked by: criterion H1 in `crane/luff_down_held` and `crane_mj/luff_down_held` (on `crane_mj` the controller without the hold fails it); unit tests `test_lmb_cut_held` and `test_lost_inputs`; mutation "the LMB's cut not held" in `tools/mutation_check.sh`, and the same controller in `tools/accept_mutants.sh`, which fails H1 of `crane_mj/luff_down_held` with MuJoCo's crane.

### SR-44: The reference board leaves bus-off by itself (F-170)

On the Level 1 board (`oc-stm32g4-demo` and its variants, CMake and CubeIDE builds), a bus-off of the FDCAN is left without a reset: the board sees it in its main loop, drops every frame it had queued (its software queue and the FDCAN's pending buffers) and lets the FDCAN rejoin the bus after 129 times 11 recessive bits (about 5.7 ms at 250 kbit/s, RM0440, "Error management"). No frame queued before a bus-off is sent after it. The controller itself is not told: a long bus-off is caught by the faults that already exist, as the engine stops seeing the controller's commands and the controller stops seeing EEC1 (SR-4, SR-5), and the fault latches until the operator's reset (SR-7); a short one is a gap of frames, like the losses SR-9 accepts. The serial line counts the bus-offs (`bus_off`) and the frames dropped by them (`tx_flushed`).

```mermaid
sequenceDiagram
    participant C as Controller (portable/)
    participant B as Board code (bus_off.h)
    participant F as FDCAN
    participant N as CAN bus
    C->>B: frames to send, every 10 ms
    B->>F: queue them
    F->>N: transmit
    Note over F,N: errors on the bus: the error counter passes 255, bus-off
    B->>F: main loop sees bus-off
    B->>B: drop every queued frame (tx_flushed), count it (bus_off)
    B->>F: let it rejoin
    Note over F,N: 129 × 11 recessive bits, about 5.7 ms at 250 kbit/s
    C->>B: next frames
    F->>N: only frames queued after the bus-off
    Note over C: not told: a long bus-off is caught by SR-4 and SR-5
```

**Why.** Up to v1.3.0 the FDCAN stayed off the bus after a bus-off, for instance after a cable pulled and plugged in while frames flowed, and only a reset brought the board back (F-170): a controller that a loose connector silences for good is worse than one that faults and waits for its operator. Old frames are dropped, not sent late, because a command older than a step describes a machine that has moved on. Telling the controller (a fault of its own for every bus-off) would change the API and `portable/`; the maintainer chose the board-only recovery on 2026-12-15, and the other firmwares (ecu, propulsion, pms) keep the reset for now.

Checked by: unit tests `test_on_the_bus_nothing_to_do`, `test_bus_off_is_left_once`, `test_every_bus_off_is_counted` and `test_bus_off_again_during_recovery_is_new` (`tests/test_bus_off.c`, on `platforms/stm32g4/board/bus_off.h`); on the Level 1 board, the bus adapter moved to 500 kbit/s for 2 s three times while the board sent at 250 kbit/s: 221 bus-offs, each left without a reset, and 1820 queued frames dropped (`docs/measurements/2026-12-19-bus-off/`).

## What is not specified yet

- **Stall beyond a lever step:** SR-36 covers a hoist lever step at up to 300 bar. A stall from other causes (an external torque, a faulty engine) is still caught only by FAULT stall (`stall_rpm`, unit test `test_overspeed_and_stall`).
- **A DM1 that stops arriving.** The controller keeps the lamps of the last DM1 it received. An engine that stops sending altogether is caught by the EEC1 timeout (SR-4).
- **The PMS's FAILED sets** stay out of service until the PMS restarts: there is no reset on the bus for them yet, so its SET_FAILED alarm (SR-33) lasts as long.
- **Under-frequency load shedding.** The PMS sheds on a set lost, a blackout or the switchboard's overload flag, not on the bus frequency itself; in `set_lost` the bus falls to about 57.5 Hz for the second it takes to see the lost engine status.
- **A lost engine status alone does not open the set's breaker** (SR-32): the switchboard's reverse-power protection does, 3 s later, if the engine has really stopped.
- **Bus-off on the other boards' firmwares** (ecu, propulsion, pms): only the controller's leaves it by itself (SR-44); the others still need a reset.
- **The watchdog in the CubeIDE path** (`demo/main_user_code.c`): only the CMake build has it (SR-11).
