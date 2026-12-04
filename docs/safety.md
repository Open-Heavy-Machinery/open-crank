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

## What is not specified yet

- **Stall**: the controller enters FAULT below `stall_rpm` (unit test `test_overspeed_and_stall`), but no scenario drives the engine into a stall under control, so there is no acceptance criterion and no requirement for it.
- **A DM1 that stops arriving.** The controller keeps the lamps of the last DM1 it received. An engine that stops sending altogether is caught by the EEC1 timeout (SR-4).
- **The watchdog in the CubeIDE path** (`demo/main_user_code.c`): only the CMake build has it (SR-11).
