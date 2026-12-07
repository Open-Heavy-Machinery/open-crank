# Parameters and their provenance

Every number that shapes the simulated behaviour is listed here with where it came from. The plant is **representative of its class, not calibrated against any real engine**. If you have a better source for a value, open an issue and cite it.

**Since v0.5 the machine is a set of profiles** ([`profiles/`](../profiles/), open-tick's [profile format](../external/open-tick/docs/profile-format.md)): the engines [`d936la6`](../profiles/engines/d936la6.yml) and [`d9508a7`](../profiles/engines/d9508a7.yml), the pump [`hoist`](../profiles/loads/hoist.yml) and the machines [`single`](../profiles/machines/single.yml), [`twin`](../profiles/machines/twin.yml), [`mixed`](../profiles/machines/mixed.yml) [`twin_conflict_a_wins`](../profiles/machines/twin_conflict_a_wins.yml) and [`twin_conflict_b_wins`](../profiles/machines/twin_conflict_b_wins.yml), and since v0.6 the two-stroke engine [`s50me`](../profiles/engines/s50me.yml), the propeller [`fpp`](../profiles/loads/fpp.yml) and the machine [`vessel`](../profiles/machines/vessel.yml), and since v0.7 the generator-set engine [`aux4s`](../profiles/engines/aux4s.yml), the switchboard [`msb`](../profiles/loads/msb.yml) and the machine [`power`](../profiles/machines/power.yml), and since v0.9 the pump [`ls180`](../profiles/loads/ls180.yml), the crane [`boom60`](../profiles/cranes/boom60.yml) and the machine [`crane`](../profiles/machines/crane.yml), checked against [`profiles/schema.yml`](../profiles/schema.yml). They are compiled to C at build time, and every value in them carries a provenance from the labels below. The tables between `<!-- profile:… -->` markers are generated from them: edit the profile, then run

```sh
"$(external/open-tick/tools/profile/install.sh)" -I external/open-tick/tools/profile/otk_profile.py doc \
    --schema profiles/schema.yml --doc docs/parameters.md --write \
    profiles/engines/*.yml profiles/loads/*.yml profiles/machines/*.yml profiles/cranes/*.yml
```

The test `parameters_doc` fails while a table differs from the profiles. The other tables (the reference ECU, the controller, the in-memory Level 2 loop, and numbers fixed in the code) are still written by hand.

Provenance labels:

| Label | Meaning |
|---|---|
| **Inherited** | Came with the first vertical slice; the original source was not recorded. Treat it as an estimate until a source is cited. |
| **Estimate** | Engineering judgement, with the reasoning given. |
| **Derived** | Computed from other entries in this file. |
| **Choice** | A project decision, not a property of any engine. |
| **J1939** | Fixed by the message definition; verify against your copy of SAE J1939-71. |
| **Measured** | Measured on the reference bench, with the measurement cited. |
| **Published** | Read as printed in a public document cited in the note (a class register, the maker's documents). Since v0.6. |

## Plant `d936la6` (`profiles/engines/d936la6.yml`, section `plant`)

<!-- profile:d936la6.plant -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `name` | "d936la6 (D936L A6-class, representative)" | Choice | The plant's name in reports. |
| `inertia_kgm2` | 1.85 kg·m² | Inherited | Engine, flywheel and pump drive together. Plausible for a 10.5 L six. |
| `full_load_brake` (rpm → Nm) | 600 → 950, 1000 → 1280, 1350 → 1450, 1600 → 1380, 1900 → 1200 | Inherited | Read as **brake** torque: 1200 Nm at 1900 rpm is 239 kW, matching the "~240 kW" class figure in the README. Earlier code treated this table as indicated torque and subtracted friction again, so the engine delivered about 207 kW. |
| `full_load_brake` (rpm → Nm) | 2100 → 1090 | Estimate | Constant power (≈240 kW) extended to the governed ceiling. The old 2200 rpm → 300 Nm entry was a governor break-off curve and was removed: the ceiling belongs to the ECU. |
| `reference_torque_nm` | 1600 Nm | Choice | J1939 reference torque (SPN 544) used for percent-torque values. Chosen just above peak indicated torque (1450 + 126 ≈ 1576 Nm). |
| `friction_c0_nm` | 45 Nm | Inherited | Coulomb part of friction and pumping losses. Also the static breakaway torque at standstill. |
| `friction_c1_nm_per_rpm` | 0.06 Nm/rpm | Inherited | Speed-dependent part. 159 Nm at 1900 rpm (13 % of full-load torque), a plausible share. |
| `boost_floor_frac` | 0.45 | Estimate | Share of full-load torque available with no boost, roughly a naturally aspirated engine of the same size. |
| `boost_tau_s` | 1.2 s | Estimate | Turbocharger lag. From zero boost at full fuel the effective time constant is `boost_tau / boost_floor` ≈ 2.7 s, within the 1–5 s load-acceptance range typical of heavy-duty turbo-diesels. |
| `starter_stall_torque_nm` | 300 Nm | Estimate | Referred to the crankshaft. Chosen with the next entry so that the starter alone cranks the engine at ≈200 rpm (typical heavy-diesel cranking: 100–250 rpm). |
| `starter_no_load_rpm` | 250 rpm | Estimate | See above. Above this speed the starter freewheels. |
| `coolant_initial_c` | 20 °C | Choice | Ambient at start. |
| `coolant_warm_c` | 75 °C | Inherited | Placeholder thermal model, with the next entry: settled temperature 75–100 °C with fuel. |
| `coolant_gain_c_per_pct` | 0.25 °C/% | Inherited | See above. |
| `coolant_tau_s` | 100 s | Inherited | Placeholder. |
| `oil_min_rpm` | 50 rpm | Inherited | Placeholder, with the next three entries: 285 kPa at idle, 450 kPa at 1500 rpm, relief at 550 kPa. |
| `oil_base_kpa` | 120 kPa | Inherited | See above. |
| `oil_kpa_per_rpm` | 0.22 kPa/rpm | Inherited | See above. |
| `oil_max_kpa` | 550 kPa | Inherited | See above. |
| `oil_tau_s` | 0.5 s | Inherited | Placeholder. |
<!-- /profile -->

Below the curve's first point the model holds it: under 600 rpm the full-load torque is clamped to 950 Nm (Choice; `sim/core/src/plant.c`). The ECU limits fuel at these speeds (start fuel), so the exact shape matters little.

## Simulated engine ECU for `d936la6` (`profiles/engines/d936la6.yml`, section `ecu`)

<!-- profile:d936la6.ecu -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `low_idle_rpm` | 750 rpm | Inherited | Was `idle_rpm` in the plant. |
| `high_idle_rpm` | 2100 rpm | Inherited | Was `max_rpm` in the plant. Highest accepted speed request. |
| `overspeed_trip_rpm` | 2400 rpm | Estimate | About 15 % above the governed ceiling. |
| `fuel_enable_rpm` | 100 rpm | Estimate | Speed by which a real ECU has crank and cam synchronisation. |
| `running_rpm` | 500 rpm | Estimate | Starter released and governor in control above this speed. |
| `stall_rpm` | 300 rpm | Estimate | A running engine below this speed is declared stalled; fuel is cut. |
| `start_fuel_pct` | 30 % | Estimate | Gives run-up from cranking to idle in about 0.5 s with a small overshoot. |
| `max_crank_s` | 15 s | Estimate | Typical starter duty limit. |
| `kp_pct_per_rpm` | 0.1 %/rpm | Derived | With the next entry: tuned for ≈5 rad/s closed-loop bandwidth with ζ ≈ 0.9 at 1500 rpm (≈15 Nm per % fuel, J = 1.85 kg·m²). |
| `ki_pct_per_rpm_s` | 0.3 %/(rpm·s) | Derived | See above. |
| `droop_pct` | 0 % | Choice | Isochronous by default. Droop exists for generator-set load sharing (v0.7). |
| `request_timeout_ms` | 200 ms | Choice | 20 missed TSC1 periods. Verify against the behaviour of the engine you target. |
| `fallback_rpm` | 750 rpm | Choice | Low idle, the setpoint without a fresh speed request since v0.1. A generator set's engine holds its rated speed instead (v0.7). |
| `source_address` | 0x00 | J1939 | Preferred address of Engine #1. |
<!-- /profile -->

## Level 2 plant for `d936la6` (`profiles/engines/d936la6.yml`, section `level2`; `sim/l2/`, v0.4)

The Level 2 plant is the same `d936la6` plant above, stepped every 1 ms, with a crank angle and fuel from captured injector pulses ([ARCHITECTURE.md §4.1](../ARCHITECTURE.md#41-plant-core-simcore-simplants)). These are its own numbers.

<!-- profile:d936la6.level2 -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `injector_dead_us` | 200 µs | Estimate | A pulse this short delivers no fuel. Of the order of a common-rail solenoid injector's opening delay. |
| `injector_full_us` | 1600 µs | Estimate | Width above the dead time for 100 % fuel, so full load is a 1.8 ms pulse: about 16° at 1500 rpm and 26° at 2400 rpm, plausible for a heavy-duty diesel at full load. The model is linear: fuel_pct = 100 × (width − dead) / full. |
| `window_before_deg` | 40 ° | Choice | With the next entry: an injection counts for a cylinder when it begins between 40° before and 20° after that cylinder's compression TDC. Wide enough for any sensible start of injection, narrow enough that an injection on the wrong cylinder, or 360° off, never counts. The windows of two cylinders never overlap (one TDC every 120°). |
| `window_after_deg` | 20 ° | Choice | See above. |
| `capture_delay_steps` | 40 steps | Choice | 40 ms at 1 ms steps. How long a window waits for its injection before it is judged a misfire. Above the DUT-to-plant delay a capture can have on a hard run with H = 16: (H + 1) steps, two of the BL616's 6 ms forwarding cycles and a 2.2 ms round trip, 31.2 ms (open-tick `otk_hard_dut_to_plant_ns()`, `docs/bridge-protocol.md` §2); 29–30 ms measured on the board (2026-11-28). Was 20 until the board showed the delay (the maintainer's decision, 2026-11-28). |
<!-- /profile -->

Fixed in the code (`sim/l2/`):

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| step | 1 ms | Choice | Level 2's step (`ROADMAP.md` v0.4): 27 000 ticks of the bridge's 27 MHz clock. |
| wheel | 60−2; the first tooth after the gap begins 60° before TDC 1 | Choice | TDC 1 is the start of tooth 10; the gap lies 48°–60° after the previous TDC, away from every window. |
| cam | high from 90° to 120° of the 720° cycle | Choice | One pulse per cycle, in its first revolution, away from the gap. |
| firing order | 1-5-3-6-2-4 | Choice | The usual inline-six order: TDCs at 0°, 120°, 240°, 360°, 480°, 600° for cylinders 1, 5, 3, 6, 2, 4. |

## In-memory Level 2 loop (`sim/l2/src/l2_loop.c`, `OC_L2_LOOP_D936LA6`, v0.4)

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `hsi_bias` | −2658 ppm | Measured | The reference board's HSI against a host clock: 29 677 TSC1 frames over 297.5 s on the bus (2026-11-26); the harness check reads 1503 rpm for 1500 (2026-11-27). The ECU's timer runs that much slow, so it reads speeds 0.27 % high and injector widths come out 0.27 % long. |
| `capture_delay_steps` | 30 steps | Measured | The DUT-to-plant delay the board's captures had in the hard runs of 2026-11-28 (29–30 steps, `capture_lag_max`), within open-tick's bound of 31.2 ms. Was 17 (H + a round trip) until those runs showed that a capture also waits for the next exchange and that the plant runs up to a cycle further ahead (the maintainer's decision, 2026-11-28). |
| ECU and controller periods | 10 ms each; TSC1 and EEC1 one period apart | Choice | As the Level 1 loop (`sim/runtime/loop.c`). |
| operator panel | every 20 ms | Derived | As the Level 1 bench. |
| pump command timeout | 200 ms | Derived | As the Level 1 bench. |
| dip limit (`hoist_step`) | 1207 rpm | Derived | The loop's dip with the 30-step delay, 244 rpm below 1500 (to 1255.8 rpm), plus 20 % (decision 13 of the Level 2 design). With 17 steps it was 227 rpm and 1227. |
| overshoot limit (`hoist_step`) | 1865 rpm | Derived | The loop's overshoot on release with the 30-step delay, 304 rpm (to 1804.4 rpm), plus 20 %. With 17 steps it was 281 rpm and 1837. |

## Reference engine ECU, Level 2 (`portable/engine_ecu/src/ecu.c`, `ECU_DEFAULT_PARAMS`, v0.4)

The reference engine-ECU logic that runs on the board at Level 2. Its wheel and injector numbers are the Level 2 plant's above, and its governor is the simulated ECU's (`tests/test_ecu.c` checks both), in `float`.

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `tick_hz` | 170 MHz | Choice | TIM2 on the reference board, clocked from the 170 MHz system clock (HSI through the PLL; about −0.27 % against a host clock). |
| `tooth0_deg`, `cam_deg`, `tdc_deg` | −60°; 90°; 0, 480, 240, 600, 120, 360 | Derived | The Level 2 plant's wheel and firing order (above). |
| `cam_window_deg` | ±30° | Choice | Five teeth either side of the cam's edge: wide enough for any speed change within a revolution, narrow enough that a cam in the wrong revolution is never accepted. |
| `soi_btdc_deg` | 10° | Estimate | A fixed start of injection, in the usual range for a heavy-duty diesel near rated speed. No timing map: the plant does not model its effect (Level 2 design, decision 8). |
| `injector_dead_us`, `injector_full_us` | 200 µs, 1600 µs | Derived | The Level 2 plant's injector model, inverted by the ECU. |
| `no_tooth_ms` | 100 ms | Choice | Below the slowest cranking tooth period by far (about 33 ms per tooth at 30 rpm), so only a stop triggers it. |
| `low_idle_rpm` … `request_timeout_ms`, `source_address` | as the simulated ECU | Derived | `ENGINE_ECU_D936LA6` above: 750, 2100, 2400, 500 rpm, 30 %, kp 0.10, ki 0.30, 200 ms, address 0x00. |
| gap ratio | > 1.5 × the previous period, confirmed by the next < 0.5 × it | Choice | The 60−2 gap is three pitches; the margins leave room for acceleration within one tooth. |
| speed | over the last 20 tooth positions (120°) | Choice | One firing interval of a six-cylinder engine: no cylinder ripple, a new value every tooth. |
| EEC1 torque | SPN 512 and 513: the fuel % times the full-load indicated torque at the wheel's speed, over `reference_torque_nm` | J1939 | v1.0 (F-99): the simulated ECU's meaning (`sim/runtime/src/engine_four_stroke.c`). Until v0.9 it was the fuel % in both. SPN 513 is the ECU's estimate from the fuel it injects: with no boost sensor it does not see the turbocharger's lag, which the simulated ECU's plant adds. |
| `reference_torque_nm` | 1600 Nm | Derived | v1.0: the `d936la6`'s `reference_torque_nm` (above). 0 reports SPN 512 and 513 as not available. |
| `full_load_rpm`, `full_load_nm` | 600–2100 rpm, 950–1450 Nm (six points) | Derived | v1.0: the `d936la6`'s `full_load_brake` (above), flat beyond the ends as the plant reads it. |
| `friction_c0_nm`, `friction_c1_nm_per_rpm` | 45 Nm, 0.06 Nm/rpm | Derived | v1.0: the `d936la6`'s friction (above); brake plus friction is the indicated torque. `tests/test_ecu.c` checks the four against the plant's own data. |
| `address_claiming` | false | Choice | v0.9: J1939-81, claim `source_address` with `name` at power-on, wait 250 ms before EEC1, answer a Request for Address Claimed, and give the address up to a lower NAME (Cannot Claim, then silent until restarted). Off by default, so `single`, Level 2's runs and `oc-stm32g4-ecu` are unchanged. On in the firmware `oc-stm32g4-ecu-claim` and in the Level 2 loop with a machine that has a second engine (`--machine`). |
| `name` | 0; `0x30000000FFE00001` (`MC_ENGINE_NAME_DEFAULT`) when it claims | Choice | Engine A's NAME in every machine that claims, the one the controller follows (below). |

## Reference propulsion controller (`portable/propulsion_ctrl/src/propulsion_ctrl.c`, `PC_DEFAULT_PARAMS`, v0.6)

The bridge's remote control for the two-stroke engine `s50me` ([safety.md](safety.md), SR-21 to SR-25).

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `source_address` | 0x27 | Choice | The device under test's address, as the machine controller's on the other machines. |
| `engine_address` | 0x00 | Choice | The engine control system's address on the machine `vessel`. |
| `status_timeout_ms` | 500 ms | Choice | Five missed OC_ME_STATUS periods (100 ms). |
| `lever_timeout_ms` | 500 ms | Choice | Five missed OC_ME_BRIDGE periods (100 ms). |
| `max_ahead_rpm` | 127 rpm | Derived | The engine control system's `max_ahead_rpm` (`s50me`, the rated speed). |
| `max_astern_rpm` | 100 rpm | Derived | The engine control system's `max_astern_rpm` (an Estimate there). |
| `stop_band_rpm` | 0.5 rpm | Choice | A lever this close to zero is at stop. |
| telegraph period (`PC_TELEGRAPH_PERIOD_MS`) | 100 ms | Choice | OC_ME_TELEGRAPH's period in `docs/bus-interface.md`. |
| DM1 period (`PC_DM1_PERIOD_MS`) | 1000 ms | J1939 | As the machine controller's. |

## Reference PMS (`portable/pms_ctrl/src/pms_ctrl.c`, `PMS_DEFAULT_PARAMS`, v0.7)

The power management system for the machine `power` ([safety.md](safety.md), SR-26 to SR-35; [bus-interface.md](bus-interface.md#the-reference-pms-portablepms_ctrl-since-v07-step-4)). No source read gives a PMS's settings: Cummins ("Basics of Paralleling") describes load demand, synchronising and sharing without numbers. Every figure here is a **Choice** or an **Estimate**, with its reasoning; the gains were tuned on the bench, in memory, against the scenarios in `scenarios/power/`.

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `source_address` | 0x27 | Choice | The device under test's address, as on every machine. |
| `switchboard_address` | 0x50 | Derived | The switchboard `msb`'s address. |
| `n_sets`, `set_address` | 4; 0x00–0x03 | Derived | The machine `power`'s engines; generator N is set N's. |
| `status_timeout_ms` | 500 ms | Choice | Five missed OC_EP_STATUS periods (100 ms). |
| `gen_timeout_ms` | 300 ms | Choice | Three missed OC_EP_GEN periods: a synchronising set does not act on a slip older than that. |
| `eec1_timeout_ms` | 500 ms | Choice | As `status_timeout_ms`: fifty EEC1 periods (10 ms), so that a few late frames do not count a running set as lost. The machine controller uses 200 ms for its one engine. |
| `rated_kw`, `rated_hz`, `rated_rpm` | 924 kW, 60 Hz, 1800 rpm | Derived | The switchboard `msb`'s figures (1,155 kVA × 0.8). |
| `min_rpm`, `max_rpm` | 1700, 1900 rpm | Derived | `max_rpm` is `aux4s`'s high idle; `min_rpm` as far below rated. SR-28 judges the requests against them. |
| `ready_band_pct` | 3 % | Choice | A set within 54 rpm of rated is up to speed: inside the switchboard's 5 % dead-bus rule. |
| `blackout_sets`, `min_online` | 2, 2 | Choice | Two sets on a blackout and at all times: one set lost leaves one carrying the essential load. |
| `start_load_pct`, `start_delay_ms` | 85 %, 5 s | Estimate | A standby set starts when the load stays above 85 % of the online rating for 5 s: common load-demand settings, not read in a source. |
| `stop_load_pct`, `stop_delay_ms` | 70 %, 20 s | Estimate | A set stops when the others would carry the load below 70 % of their rating, for 20 s: hysteresis against the start setting, so a set does not cycle. |
| `shed_overload_ms` | 2000 ms | Choice | Shedding on the switchboard's overload flag well before its 10 s overload trip. |
| `restore_pct`, `restore_delay_ms` | 85 %, 5 s | Choice | Restored when the online rating times 85 % covers the load before the shed, for 5 s: the same margin as the start setting. |
| `start_timeout_ms` | 20 s | Choice | Longer than `aux4s`'s `max_crank_s` (15 s) plus its run-up. |
| `sync_timeout_ms` | 40 s | Choice | Synchronising takes about 10 s on the bench; four times that before the set is failed. |
| `close_timeout_ms`, `close_attempts` | 1 s, 3 | Choice | Ten times the switchboard's closing time (100 ms); three tries before a set is failed. |
| `control_timeout_ms` | 1000 ms | Choice | A running set's EEC1 naming another controller for this long is not under the PMS's control (SR-35). |
| `sync_slip_hz` | 0.07 Hz | Choice | Inside the switchboard's 0.1 Hz, so a close the PMS orders is not refused for a slip that moved on the way. |
| `sync_angle_min_deg`, `sync_angle_max_deg` | −6°, 6° | Choice | Inside the switchboard's 10°: at 0.07 Hz the angle moves 2.5° in one OC_EP_GEN period. |
| `sync_angle_span_deg` | 30° | Choice | An angle 30° or more from the window's middle aims at the largest slip; closer, in proportion. |
| `sync_kp_rpm_per_hz`, `sync_ki_rpm_per_hz_s` | 100, 60 | Choice | The slip loop's gains, tuned on the bench. |
| `freq_ki_rpm_per_hz_s` | 20 | Choice | The common trim back to 60 Hz: the bus within 0.2 Hz within 10 s of a 600 kW step (SR-30). |
| `share_ki_rpm_per_pu_s` | 50 | Choice | Each online set's share: within 30 kW of the others within 10 s (SR-30). |
| `unload_rpm_per_s`, `unload_pct`, `unload_timeout_ms` | 10 rpm/s, 10 %, 15 s | Choice | An unloading set's request falls at 10 rpm/s; opened below 92 kW, or after 15 s if the others can carry the load. |
| TSC1 per set | every 20 ms | Choice | The v0.7 design: two sets per 10 ms step, so a step's frames fit the reference board's three transmit buffers. |
| DM1 period (`PMS_DM1_PERIOD_MS`) | 1000 ms | J1939 | As the machine controller's. |
| DM1 SPN (`PMS_DM1_SPN_BASE`) | 520240 + alarm | Choice | In the proprietary SPN range, after the propulsion controller's. |

## Hydraulic hoist pump (`profiles/loads/hoist.yml`; the model is `sim/loads/src/hydraulic_pump.c`)

<!-- profile:hoist.pump -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `displacement_max_cc_rev` | 140 cm³/rev | Inherited | Mobile-crane-sized open-circuit pump. |
| `gear_ratio` | 1 | Choice | Pump on the crankshaft speed. |
| `hm_efficiency` | 0.9 | Inherited |  |
| `standby_pressure_bar` | 20 bar | Inherited |  |
| `ls_margin_bar` | 20 bar | Estimate | Load-sensing margin, typically 15–30 bar. |
| `relief_pressure_bar` | 300 bar | Inherited | Was `max_pressure_bar`. |
| `standby_displacement_frac` | 0.03 | Estimate | A destroked pump still covers leakage. The old model held full displacement at standby (≈50 Nm at idle); this gives ≈1.5 Nm. |
| `active_threshold_pct` | 1 % | Choice | Below this command no function is active. |
| `displacement_tau_s` | 0.1 s | Estimate | Swash-plate response. |
| `pressure_tau_s` | 0.25 s | Inherited | Was the hard-coded pressure ramp. |
<!-- /profile -->

## Reference machine controller (`portable/machine_ctrl/src/machine_ctrl.c`, `MC_DEFAULT_PARAMS`)

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `source_address` | 0x27 | Choice | A supervisory-controller address from the J1939 preferred-address table. Not 0x03, which is the preferred address of Transmission #1. Verify against J1939 (Table B2) and change it if your network uses 0x27. |
| `engine_address` | 0x00 | J1939 | Engine #1. Unused with `address_claiming`: the engine is then found by NAME. |
| `address_claiming` | false | Choice (David, 2026-12-03) | J1939-81: claim `source_address` and follow the engine by NAME. Off in `MC_DEFAULT_PARAMS`, as the machine `single` expects (its engine does not claim), so `single`'s traces stay as before v0.5. On for the two-engine machines (`oc_loop_mc_params()`, `open-crank-mc --claim`, `oc-stm32g4-demo-claim`). |
| `name` | `0x30001E00FFE00003` (`MC_NAME_DEFAULT`) | Choice | The controller's NAME: identity 3, manufacturer code 2047, function 30, industry group 3 ([bus-interface.md](bus-interface.md), "Address claiming"). |
| `engine_name` | `0x30000000FFE00001` (`MC_ENGINE_NAME_DEFAULT`) | Choice | Engine A's NAME in every machine that claims; `tests/test_two_engines.c` checks it against the profiles. |
| claim wait (`MC_CLAIM_WAIT_MS`) | 250 ms | J1939 (ISO 11783-5 wording, quoted by Linux) | Nothing but answers to a Request for 250 ms after its Address Claimed; the maintainer's decision that every claim waits (2026-12-03). |
| `eec1_timeout_ms` | 200 ms | Choice | 20 missed EEC1 periods. |
| `operator_timeout_ms` | 200 ms | Choice | 10 missed operator messages; then target falls to idle and the hoist command to zero. |
| `run_confirm_ms` | 500 ms | Choice | Engine speed must stay above `running_rpm` this long before RUN. |
| `override_confirm_ms` | 500 ms | Choice | Time allowed for EEC1 SPN 1483 to show this controller in control. |
| `limp_rpm` | 1200 rpm | Choice (David, 2026-11-25) | Limp-home on the engine's amber lamp: requested speed at most this. Reached at the slew limit. |
| `limp_pump_pct` | 50 % | Choice (David, 2026-11-25) | Limp-home: pump command at most this. |
| `limp_pump_rate_pct_per_s` | 100 %/s | Choice | How fast the pump limit moves into and out of limp-home: 85 % to 50 % in 0.35 s, no step. |
| `work_rpm` | 1000 rpm | Choice (David, 2026-12-05) | v0.8: while the hoist lever asks for flow, the speed request is at least this, as a crane's control raises the diesel's speed with the pumps (LTM 1130-5.1, LICCON). The lowest speed at which the Level 2 loop holds the pump's full 743 Nm: below it the reference ECU's governor and the bridge's delay go into a limit cycle (F-101). |
| `pump_rate_pct_per_s` | 50 %/s | Choice | v0.8: the pump command rises at most this fast, and falls at once (on `crane` the levers ease down at a release: `release_pct_per_s`). Full flow in 2 s. Swept on the lever steps: at 100 %/s the 1000 rpm steps still stall; at 50 %/s they dip to 887–906 rpm, and the dip at 1500 rpm (86 rpm) stays under `as_on_rpm`. |
| `as_on_rpm` | 120 rpm | Choice | v0.8 anti-stall: engaged when the request exceeds EEC1's speed by more than this, with the pump commanded. Above the ramp's dip at 1000 and 1500 rpm, so the limit engages only where it must (SR-36). |
| `as_off_rpm` | 40 rpm | Choice | Released below this deficit: 80 rpm of hysteresis. |
| `as_down_pct_per_s` | 300 %/s | Choice | The anti-stall limit falls from 100 % to its floor in about 0.27 s, within the turbocharger's lag (`boost_tau_s` 1.2 s). |
| `as_up_pct_per_s` | 20 %/s | Choice | It recovers as boost builds; with the work speed, the 750 rpm steps reach full flow in 4.5–5.4 s in the Level 2 loop. |
| `as_floor_pct` | 20 % | Choice | Some flow is always kept. |
| `pump_full_torque_nm` | 743 Nm | Derived | The hoist pump at full displacement and relief: 140 cm³ × 300 bar / (2π × 0.90) (`profiles/loads/hoist.yml`). The power cap's denominator; the pressure is not on the bus, so the worst case. |
| `full_load_rpm`, `full_load_nm` | 600–2100 rpm, 950–1450 Nm (six points) | Derived | The `d936la6`'s full-load brake torque (`profiles/engines/d936la6.yml`), copied into the controller for the power cap. Over 743 Nm it is above 100 % at every speed from 600 rpm, so the cap never binds on `single`. |
| watchdog timeout (`OC_WDG_TIMEOUT_MS`, reference board) | 100 ms | Choice | 10 control periods. Below the engine's 200 ms request timeout, so a hung controller is restarted before its last TSC1 would expire on its own. LSI 32 kHz / 32, reload 99 (`platforms/stm32g4/board/watchdog.c`). |
| `running_rpm` | 600 rpm | Choice | Between the ECU's running threshold (500) and low idle (750). |
| `stall_rpm` | 400 rpm | Choice | Above the ECU's own stall threshold (300), so the controller notices first. |
| `overspeed_rpm` | 2300 rpm | Choice | Above the governed ceiling (2100), below the ECU trip (2400). |
| `request_min_rpm`, `request_max_rpm` | 750, 2100 rpm | Derived | The ECU's governed range. |
| `slew_rpm_per_s` | 500 rpm/s | Choice | Idle to 1500 rpm in 1.5 s. |
| control period | 10 ms | Choice | Platform loop period; TSC1 and OC_PUMP_CMD are sent every period. 10 ms is the TSC1 rate commonly given for engines; verify against J1939-71. |
| `crane` | false | Choice | v0.9: the crane's controller (the levers, flow sharing, speed with flow, the load moment limiter, OC_CRANE_VALVES), with the calibration below. On for the machine `crane` (`oc_loop_mc_params()`, `open-crank-mc --crane`). |

### Its crane calibration (`MC_CRANE`, v0.9)

The controller's own copy of the crane `boom60` and its pump `ls180` (below), as a crane's load moment limiter carries its crane's data: it is not read from the profiles. `tests/test_crane_ctrl.c` checks that its flows and its utilisation agree with the plant's.

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `full_lpm` | hoist 338.8, luffing 328.18, telescoping 87.32, slew 188.5 L/min | Derived | Each movement's flow at its full speed: `boom60`'s published speeds times its displacements (110 m/min × 3.08 L/m, 1.2431 °/s × 4.4 L/°, 0.12128 m/s × 12 L/m, 1.45 rpm × 130 L/rev). |
| `pump_cc_rev` | 180 cm³/rev | Derived | `ls180`: the flow it gives at a speed. |
| `pump_full_torque_nm` | 955 Nm | Derived | `ls180` at full displacement and relief: 180 cm³ × 300 bar / (2π × 0.90). The power cap's denominator on `crane`. Under the `d936la6`'s steady full-load torque from 1000 rpm (1280 Nm), so the cap does not bind in steady state; the turbocharger's lag at a lever step is held by the ramp and anti-stall. |
| `flow_rpm_max` | 1900 rpm | Choice | Speed with flow: the highest speed it asks for, where the pump gives 342 L/min, the hoist's full flow. |
| `flow_rpm_margin` | 1.05 | Choice | It asks for 5 % more speed than the flow needs: the governor's droop under the load leaves the engine short of its request, and without the margin the slew alone reached 97 % of its published speed (`scenarios/crane/movements_light`, M5). |
| `deadband_pct` | 1 % | Choice | A lever closer to 0 asks for nothing: the lever's own noise moves no spool. |
| `release_pct_per_s` | 100 %/s | Choice (sweep, v1.0) | F-102, SR-42: a lever moving towards 0 is followed down at most this fast, so a full lever's release takes 1 s. From a sweep of 400, 200, 133, 100, 67 and 50 %/s on `crane/hoist_step_heavy` and `hoist_and_slew_heavy`, at Level 1 and in the Level 2 loop: the fastest that keeps engine A's peak at its request (1900 rpm) in both, against 2157–2160 rpm at Level 1 and 2277–2280 rpm in the loop with v0.9's fall at once. 200 %/s peaked at 1972–1992 rpm in the loop, 400 %/s at 2143–2145 rpm; 50 %/s brought engine A back to 1000 rpm too late for criterion R2 in the loop. |
| `luff_m3_per_rad` | 0.2521 m³/rad | Derived | `boom60`'s 4.4 L/°: the luffing cylinder's moment per bar, from which the load is computed. |
| `boom_t`, `boom_cg`, `pivot_offset_m` | 25 t, 0.4, −1 m | Derived | `boom60`: the boom's own moment, taken off the cylinder's, and the radius from the boom's angle and length. |
| `chart_boom_m`, `chart_moment_tm`, `chart_most_t` | 12.7, 30, 45, 60 m; 400, 330, 250, 160 t·m; 120, 60, 40, 15 t | Derived | `boom60`'s load chart. The allowed load is the lower of the moment over the radius and the largest load, linear between lengths. |
| `warn_pct`, `stop_pct` | 90 %, 100 % | Published | BAL 4.01: the warning light yellow above 90 % utilisation, red with "LMB-Stop" at 100 % (SR-39, SR-38). |
| `sensors_timeout_ms` | 200 ms | Choice | Ten missed OC_CRANE_SENSORS: then the utilisation is unknown and the limiter stops, as at 100 %. |

## Bench, machine `single` (`profiles/machines/single.yml`, `OC_BENCH_SINGLE`; the model is `sim/runtime/src/bench.c`)

The machine of every scenario before v0.5: one engine, which does not claim its address. Its NAME is the one engine A has in the two-engine machines below.

<!-- profile:single.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the one the device under test commands. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the hoist pump. |
| `address_claiming` | false | Choice | No J1939-81: the engine transmits from key-on, as every scenario before v0.5 expects. |
| `pump` | `hoist` | Choice |  |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

Fixed in the code (`sim/runtime/src/bench.c`):

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| bench source address | 0xFC | Choice | Operator panel and environment. Chosen from the top of the address range, away from common preferred addresses; verify it is free on your network. |

## Engine `d9508a7` (`profiles/engines/d9508a7.yml`, v0.5)

Engine B of the machine `mixed`: a 16.2 L V8, **representative of the D9508 A7 class, not calibrated against any real engine**, in SIL only (it has no Level 2 section, so the Level 2 runner refuses `mixed`). It uses the same plant model as `d936la6`, with new numbers. The only published figures used are those on [Liebherr's D9508 page](https://www.liebherr.com/en-de/solutions/combustion-engines/product-portfolio-diesel-engines/d9508-defense-9173525) (read 2026-12-03): 16.2 l, eight cylinders in V, bore 128 mm, stroke 157 mm, 600–736 kW, rated speed 2300 rpm. That page lists the D9508 for defence, and no page read names an A7 variant. Everything else is an Estimate or Derived, with its reasoning: mostly `d936la6`'s numbers scaled by displacement (16.2 / 10.5).

<!-- profile:d9508a7.plant -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `name` | "d9508a7 (D9508 A7-class, representative)" | Choice | The plant's name in reports. |
| `inertia_kgm2` | 2.85 kg·m² | Estimate | d936la6's 1.85 kg·m² scaled by displacement (16.2 / 10.5 = 1.54), rounded. |
| `full_load_brake` (rpm → Nm) | 726 → 1972, 1211 → 2657, 1634 → 3010, 1937 → 2865 | Estimate | No torque curve is published. d936la6's curve shape, its speeds scaled so that its last point lands on the rated speed (2300 / 1900) and its torques so that it lands on the rated torque (2491 / 1200), rounded to whole rpm and Nm. |
| `full_load_brake` (rpm → Nm) | 2300 → 2491 | Derived | 600 kW at 2300 rpm, the lower end of Liebherr's published 600-736 kW at its rated speed: 600 000 W / (2π × 2300 / 60) = 2491 Nm. The page does not say which rating goes with which application. |
| `reference_torque_nm` | 3300 Nm | Choice | J1939 reference torque (SPN 544), just above peak indicated torque (3010 + 221 ≈ 3231 Nm), as d936la6's. |
| `friction_c0_nm` | 69.4 Nm | Estimate | d936la6's 45 Nm scaled by displacement (the same friction mean effective pressure). |
| `friction_c1_nm_per_rpm` | 0.0926 Nm/rpm | Estimate | d936la6's 0.06 Nm/rpm scaled by displacement. |
| `boost_floor_frac` | 0.45 | Estimate | As d936la6, a turbocharged diesel of the same kind. |
| `boost_tau_s` | 1.2 s | Estimate | As d936la6. |
| `starter_stall_torque_nm` | 463 Nm | Estimate | d936la6's 300 Nm scaled by displacement, so that the starter cranks it at about the same speed against the larger friction. |
| `starter_no_load_rpm` | 250 rpm | Estimate | As d936la6. |
| `coolant_initial_c` | 20 °C | Choice | Ambient at start. |
| `coolant_warm_c` | 75 °C | Estimate | d936la6's placeholder thermal model, unchanged. |
| `coolant_gain_c_per_pct` | 0.25 °C/% | Estimate | As above. |
| `coolant_tau_s` | 100 s | Estimate | As above. |
| `oil_min_rpm` | 50 rpm | Estimate | d936la6's placeholder oil model, unchanged. |
| `oil_base_kpa` | 120 kPa | Estimate | As above. |
| `oil_kpa_per_rpm` | 0.22 kPa/rpm | Estimate | As above. |
| `oil_max_kpa` | 550 kPa | Estimate | As above. |
| `oil_tau_s` | 0.5 s | Estimate | As above. |
<!-- /profile -->

<!-- profile:d9508a7.ecu -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `low_idle_rpm` | 750 rpm | Estimate | As d936la6; no idle speed is published. |
| `high_idle_rpm` | 2300 rpm | Derived | Liebherr's rated speed, as the governed ceiling. |
| `overspeed_trip_rpm` | 2650 rpm | Estimate | About 15 % above the governed ceiling, as d936la6. |
| `fuel_enable_rpm` | 100 rpm | Estimate | As d936la6. |
| `running_rpm` | 500 rpm | Estimate | As d936la6. |
| `stall_rpm` | 300 rpm | Estimate | As d936la6. |
| `start_fuel_pct` | 30 % | Estimate | As d936la6. |
| `max_crank_s` | 15 s | Estimate | As d936la6. |
| `kp_pct_per_rpm` | 0.074 %/rpm | Derived | d936la6's 0.10 scaled to keep its closed-loop bandwidth: by the inertia (× 1.54) and by the torque per percent of fuel (÷ 2.08, the torque scale above). |
| `ki_pct_per_rpm_s` | 0.223 %/(rpm·s) | Derived | d936la6's 0.30, scaled as above. |
| `droop_pct` | 0 % | Choice | Isochronous. |
| `request_timeout_ms` | 200 ms | Choice | As d936la6. |
| `fallback_rpm` | 750 rpm | Choice | Low idle, the setpoint without a fresh speed request since v0.1. A generator set's engine holds its rated speed instead (v0.7). |
| `source_address` | 0x01 | Choice | Replaced by the machine's address for the engine (profiles/machines/*.yml). |
<!-- /profile -->

## Machines with two engines (v0.5)

Each engine claims its address at key-on (J1939-81) and waits 250 ms before anything else ([bus-interface.md](bus-interface.md), "Address claiming"). Engine A is the one the device under test commands, and it drives the pump. Engine B idles on its own governor.

### `twin` (`profiles/machines/twin.yml`)

<!-- profile:twin.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the one the device under test commands. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the hoist pump. |
| `engines[1].plant` | `d936la6` | Choice | Engine B: runs on its own low-idle governor; the device under test does not command it. |
| `engines[1].ecu` | `d936la6` | Choice |  |
| `engines[1].level2` | `d936la6` | Choice |  |
| `engines[1].address` | 0x01 | Choice | The address after engine A's. Unverified as J1939's preferred address for a second engine. |
| `engines[1].name.identity_number` | 2 | Choice |  |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 1 | Choice |  |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 3 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice | Engine B turns no load. |
| `address_claiming` | true | Choice | Every engine claims its address at key-on and waits 250 ms before anything else (docs/bus-interface.md, Address claiming). |
| `pump` | `hoist` | Choice |  |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

### `mixed` (`profiles/machines/mixed.yml`), SIL only

<!-- profile:mixed.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the one the device under test commands. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the hoist pump. |
| `engines[1].plant` | `d9508a7` | Choice | Engine B: runs on its own low-idle governor; the device under test does not command it. |
| `engines[1].ecu` | `d9508a7` | Choice |  |
| `engines[1].level2` | `d9508a7` | Choice | d9508a7 has no Level 2 section: NULL, so the Level 2 runner refuses this machine (SIL only). |
| `engines[1].address` | 0x01 | Choice | The address after engine A's. Unverified as J1939's preferred address for a second engine. |
| `engines[1].name.identity_number` | 2 | Choice |  |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 1 | Choice |  |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 3 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice | Engine B turns no load. |
| `address_claiming` | true | Choice | Every engine claims its address at key-on and waits 250 ms before anything else (docs/bus-interface.md, Address claiming). |
| `pump` | `hoist` | Choice |  |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

### `twin_conflict_a_wins` (`profiles/machines/twin_conflict_a_wins.yml`)

`twin`, except that engine B also prefers `0x00`.

<!-- profile:twin_conflict_a_wins.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the one the device under test commands. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the hoist pump. |
| `engines[1].plant` | `d936la6` | Choice | Engine B: runs on its own low-idle governor; the device under test does not command it. |
| `engines[1].ecu` | `d936la6` | Choice |  |
| `engines[1].level2` | `d936la6` | Choice |  |
| `engines[1].address` | 0x00 | Choice | Engine B prefers 0x00 as well: a conflict, which engine A's lower NAME wins. |
| `engines[1].name.identity_number` | 2 | Choice |  |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 1 | Choice |  |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 3 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice | Engine B turns no load. |
| `address_claiming` | true | Choice | Every engine claims its address at key-on and waits 250 ms before anything else (docs/bus-interface.md, Address claiming). |
| `pump` | `hoist` | Choice |  |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

### `twin_conflict_b_wins` (`profiles/machines/twin_conflict_b_wins.yml`)

`twin`, except that engine B also prefers `0x00` and its NAME is the lower: when it is keyed on, it takes `0x00` from engine A.

<!-- profile:twin_conflict_b_wins.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the one the device under test commands. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the hoist pump. |
| `engines[1].plant` | `d936la6` | Choice | Engine B: runs on its own low-idle governor; the device under test does not command it. |
| `engines[1].ecu` | `d936la6` | Choice |  |
| `engines[1].level2` | `d936la6` | Choice |  |
| `engines[1].address` | 0x00 | Choice | Engine B prefers 0x00 as well: a conflict, which engine B's lower NAME wins. |
| `engines[1].name.identity_number` | 0 | Choice | Below engine A's 1, so engine B's NAME is the lower and wins 0x00. |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 0 | Choice | As engine A's: with 1, engine B's NAME would be the higher whatever its identity number. |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 3 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice | Engine B turns no load. |
| `address_claiming` | true | Choice | Every engine claims its address at key-on and waits 250 ms before anything else (docs/bus-interface.md, Address claiming). |
| `pump` | `hoist` | Choice |  |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

## Engine `s50me` (`profiles/engines/s50me.yml`, v0.6)

The main engine of the RO-RO ship SHUREI II (RKK Line, IMO 9801990), a **Mitsui-MAN B&W 9S50ME-C** built by Mitsui under MAN's licence: modelled on it, **not calibrated against it**, and not affiliated with RKK Line, Mitsui E&S or MAN Energy Solutions. A two-stroke plant of its own, `sim/plants/s50me/src/two_stroke.c`, built beside the four-stroke one on purpose (ROADMAP v0.6): signed speed, air start from a receiver, auxiliary blowers. Level 1 only.

Sources read: the ClassNK Register of Ships' entry for the SHUREI II (class no. 173234): one two-stroke, single-acting engine of nine cylinders, bore × stroke 500.0 × 2,000.0 mm, 13,470 kW at 127.0 rpm, built by Mitsui Engineering & Shipbuilding's Tamano Works. MAN's (Everllence's) project guide sections 199 07 85-8.4 "ME Engine description, General" (2025-06-23) and 199 06 11-0.1 "Engine layout and load diagram" (2025-06-16), and Service Letter SL2021-715/PRP (August 2021). The engine's inertia, its friction, its blower thresholds and its receiver size were in none of them: those are estimates, with their reasons. Nor was its Mark; the model does not need it, so none is given.

<!-- profile:s50me.plant -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `name` | "s50me (the SHUREI II's Mitsui-MAN B&W 9S50ME-C, modelled)" | Choice | The plant's name in reports. |
| `inertia_kgm2` | 150000 kg·m² | Estimate | Engine, shafting and propeller with its entrained water. No figure was found; it would come from the shafting's torsional vibration calculation. With it the rated torque alone takes the unloaded shaft from rest to 127 rpm in about 2 s (150 000 × 13.30 rad/s / 1 012 827 Nm = 1.97 s). |
| `full_load_brake` (rpm → Nm) | 0 → 1012827 | Estimate | Rated torque held at every speed up to the rated one. MAN's load diagram bounds the engine with a torque/speed limit "limited mainly by the thermal load" (199 06 11, line 4), whose shape is not given in what was read; a flat line is assumed. |
| `full_load_brake` (rpm → Nm) | 127 → 1012827 | Derived | The rated torque: 13,470 kW at 127.0 rpm (ClassNK register) is 13 470 000 W / (2π × 127 / 60 rad/s) = 1 012 827 Nm. |
| `full_load_brake` (rpm → Nm) | 133.35 → 964597 | Estimate | Constant power above the rated speed, up to 105 % of it (133.35 rpm). MAN allows up to 105 % of L1 speed for continuous running (199 06 11); this engine's L1 is not known, so 105 % of its rated speed is used. 13 470 000 W / (2π × 133.35 / 60) = 964 597 Nm. |
| `friction_c0_nm` | 20000 Nm | Estimate | Coulomb part of the mechanical losses, about 2 % of the rated torque; also the breakaway torque at standstill. No published figure was read. |
| `friction_c1_nm_per_rpm` | 321 Nm/rpm | Estimate | With the entry above, losses of about 6 % of the rated torque at 127 rpm (20 000 + 321 × 127 = 60 767 Nm), a plausible mechanical efficiency for a crosshead engine. |
| `boost_floor_frac` | 0.2 | Estimate | Air with neither turbocharger boost nor blowers. A two-stroke cannot scavenge itself without them, which is why MAN's engines start their blowers before the engine is started (199 07 85). |
| `boost_tau_s` | 5 s | Estimate | Turbocharger lag, longer than d936la6's 1.2 s for a much larger turbocharger. No figure read. |
| `blower_air_frac` | 0.5 | Estimate | Air the auxiliary blowers alone provide: enough to start and to run at low load, not enough for full load. MAN's thresholds for starting and stopping them are in the project guide's Chapter 14, which was not read. |
| `air_start_torque_nm` | 253000 Nm | Estimate | A quarter of the rated torque at standstill. With the next entry and the heavy propeller curve it turns the engine to about 28 rpm (27.8 settled), above the 15–20 % of L1 speed (19–25 rpm here, taking 127 rpm as L1) that MAN gives as an ME engine's minimum running speed (199 06 11). |
| `air_start_cut_rpm` | 40 rpm | Estimate | Speed at which start air no longer adds torque; see above. |
| `receiver_max_bar` | 30 bar | Published | The "30 bar starting air pressure" of MAN B&W two-stroke engines (Service Letter SL2021-715/PRP, August 2021). |
| `receiver_min_bar` | 15 bar | Estimate | Below this the start valves are assumed not to give enough torque. No figure read. |
| `air_use_bar_per_s` | 0.42 bar/s | Estimate | About 12 starts of about 3 s each between full and minimum (15 bar / 36 s). Classification rules set how many consecutive starts the receivers must give a reversible engine; they were not read, and 12 is an assumption. |
| `compressor_bar_per_s` | 0.0042 bar/s | Estimate | From minimum to full in about one hour (15 bar / 3600 s). No figure read. |
| `coolant_initial_c` | 20 °C | Choice | Ambient at start. |
| `coolant_warm_c` | 80 °C | Estimate | Placeholder thermal model, with the next entry; no figure read. |
| `coolant_gain_c_per_pct` | 0.1 °C/% | Estimate | 90 °C settled at full fuel index. |
| `coolant_tau_s` | 600 s | Estimate | A large engine's jacket water warms slowly. |
| `oil_nominal_kpa` | 250 kPa | Estimate | Lube-oil pressure with the pumps running. The main lube-oil pumps are assumed to be electric, separate from the engine, so the pressure does not follow its speed; neither that nor a pressure was read in a source. |
| `oil_tau_s` | 2 s | Estimate | Time constant of the lube-oil pressure. |
<!-- /profile -->

### Its engine control system (`profiles/engines/s50me.yml`, section `ecs`; `sim/engine_ecs/`, v0.6)

The ME-style counterpart of the engine ECU: starts on air, fires, governs, reverses, runs the blowers, and shuts down or slows down the engine ([safety.md](safety.md), SR-15 to SR-20). Its numbers are estimates, except those taken from the plant or the register.

<!-- profile:s50me.ecs -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `firing_rpm` | 20 rpm | Estimate | Start air off and fuel on above this speed. MAN gives an ME engine's minimum running speed as about 15–20 % of L1 speed (199 06 11): 19–25 rpm here, taking 127 rpm as L1. Below the 27.8 rpm start air reaches on the heavy propeller curve. |
| `max_start_s` | 10 s | Estimate | A start that has not fired in 10 s is abandoned and blocked until the order returns to stop. |
| `start_fuel_pct` | 25 % | Estimate | Fuel index the governor starts from when the engine fires. |
| `start_air_min_bar` | 15 bar | Derived | The plant's `receiver_min_bar`, below which start air gives no torque. |
| `reverse_rpm` | 15 rpm | Estimate | Below this speed, with the order reversed, start air in the new direction brakes the shaft and turns it the other way. No figure read. |
| `stopped_rpm` | 0.5 rpm | Choice | The shaft counts as stopped below this speed. |
| `min_order_rpm` | 25 rpm | Estimate | Lowest running setpoint ("dead slow"), above the firing speed and at the top of MAN's 15–20 % of L1. |
| `max_ahead_rpm` | 127 rpm | Derived | The rated speed (ClassNK register). |
| `max_astern_rpm` | 100 rpm | Estimate | Astern speeds are lower than ahead on most ships; about 80 % of the rated speed is assumed. No figure read. |
| `ramp_rpm_per_s` | 2 rpm/s | Estimate | Load programme: the setpoint rises or falls 2 rpm a second, about a minute from dead slow to full. A real load programme is slower near full load; this one is linear. No figure read. |
| `barred_low_rpm` | 50 rpm | Estimate | A barred speed range, never held: a real one comes from the shafting's torsional vibration calculation, which was not found. 50–60 rpm is a placeholder that makes the behaviour testable. |
| `barred_high_rpm` | 60 rpm | Estimate | See above. |
| `kp_pct_per_rpm` | 1 %/rpm | Estimate | Governor proportional gain, tuned on the plant and the heavy propeller curve (tests/test_engine_ecs.c). |
| `ki_pct_per_rpm_s` | 0.5 %/(rpm·s) | Estimate | Governor integral gain, tuned with the entry above. |
| `blowers_on_below_pct` | 25 % | Estimate | Blowers on below this fuel index while running. MAN's thresholds are in the project guide's Chapter 14, which was not read. |
| `blowers_off_above_pct` | 35 % | Estimate | Blowers off above this fuel index; the gap keeps them from cycling. |
| `overspeed_rpm` | 138 rpm | Estimate | Shutdown above this speed, about 9 % above the rated speed and above the 105 % that MAN allows for continuous running (199 06 11). The engine's real setting was not read. |
| `lube_oil_min_kpa` | 150 kPa | Estimate | Shutdown below this lube-oil pressure while running; 60 % of the plant's 250 kPa. No figure read. |
| `coolant_slowdown_c` | 95 °C | Estimate | Slowdown above this jacket-water temperature, 5 °C above the plant's 90 °C at full load. No figure read. |
| `coolant_reset_c` | 90 °C | Estimate | The slowdown ends below this temperature. |
| `slowdown_rpm` | 80 rpm | Estimate | Highest setpoint during a slowdown, about 63 % of the rated speed. No figure read. |
| `order_timeout_ms` | 500 ms | Choice | Five periods of OC_ME_TELEGRAPH (100 ms); an order older than this counts as lost. |
<!-- /profile -->

## Propeller `fpp` (`profiles/loads/fpp.yml`, v0.6)

A fixed-pitch propeller on the direct drive, `sim/loads/src/propeller.c`: torque as the square of speed (the propeller law, MAN 199 06 11), opposing motion, with a heavy-running factor and an emergence fraction from the scenario. **There is no ship speed:** the hull's momentum is not modelled. No public source gives the SHUREI II's propeller, its type included: a fixed-pitch propeller matched to the engine's rated point is an **Estimate**, and the model's, not the ship's.

<!-- profile:fpp.propeller -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `rated_power_kw` | 13470 kW | Published | The engine's rated power (ClassNK register, SHUREI II, class no. 173234), taken as the specified MCR, which lies on the heavy propeller curve (MAN 199 06 11, line 2). |
| `rated_rpm` | 127 rpm | Published | The engine's rated speed, same source. |
| `light_running_margin` | 0.05 | Estimate | The rpm margin between the heavy and the light propeller curves (defined in MAN 199 06 11). Its recommended range was not read in a source; 5 % is assumed. |
<!-- /profile -->

## Machine `vessel` (`profiles/machines/vessel.yml`, `OC_VESSEL_VESSEL`, v0.6)

One `s50me` on the propeller `fpp`, with its engine control system; the device under test is the bridge's remote control (the reference: `PC_DEFAULT_PARAMS`, in its section above). Level 1 only. The bench's own `OC_BENCH_VESSEL` (`sim/runtime/src/machines.c`) has no engines and no pump, and its step is this profile's (`tests/test_vessel.c` checks it).

<!-- profile:vessel.vessel -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `plant` | `s50me` | Choice | The two-stroke engine (profiles/engines/s50me.yml). |
| `ecs` | `s50me` | Choice | Its engine control system's calibration, in the same profile. |
| `propeller` | `fpp` | Choice | The fixed-pitch propeller (profiles/loads/fpp.yml), an Estimate of the ship's. |
| `engine_address` | 0x00 | Choice | The engine control system's source address on the vessel's bus (docs/bus-interface.md). |
| `step_ms` | 10 ms | Choice | The physics step, as the other machines'. Checked for the slow engine in step 4 of v0.6: at 127 rpm a 10 ms step is 7.6° of crank angle, and the control system's tests and the machine's scenarios settle within their tolerances at it; the mean-value model needs no finer step. |
| `status_period_ms` | 100 ms | Choice | OC_ME_STATUS's period in docs/bus-interface.md. |
| `bridge_period_ms` | 100 ms | Choice | OC_ME_BRIDGE's period in docs/bus-interface.md. |
<!-- /profile -->

## Engine `aux4s` (`profiles/engines/aux4s.yml`, v0.7)

The four-stroke diesel of one generator set of the machine `power`. No public source read names the SHUREI II's generator engines: this is the `d936la6` scaled to the generator's rating (torque × 4.30, inertia from an inertia constant, the governor's gains for the same bandwidth), an **Estimate**, not a model of any real engine. Its ECU holds the rated speed without a speed request (`fallback_rpm`) and shares load by droop.

<!-- profile:aux4s.plant -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `name` | "aux4s (generator-set diesel, the d936la6 scaled)" | Choice | The plant's name in reports. |
| `inertia_kgm2` | 65 kg·m² | Derived | Engine and generator together, from an inertia constant H = 1.0 s on the generator's 1,155 kVA (J = 2·H·S/ω², ω = 188.5 rad/s at 1800 rpm: 65.0 kg·m²). H = 1.0 s is an Estimate, at the low end of the range usually quoted for high-speed generator sets; it was not read in a source. |
| `full_load_brake` (rpm → Nm) | 600 → 4085, 1000 → 5504, 1350 → 6235, 1600 → 5934, 1900 → 5160, 2100 → 4687 | Derived | The d936la6's curve × 4.30, the ratio that puts 5,160 Nm at 1900 rpm: the generator's 973 kW of shaft power at 1800 rpm (1,155 kVA × 0.8 / 0.95, the msb profile). At 1800 rpm the curve gives 5,418 Nm, 1,021 kW, a 5 % margin over the generator's rating. |
| `reference_torque_nm` | 6880 Nm | Derived | The d936la6's 1600 Nm × 4.30. |
| `friction_c0_nm` | 193.5 Nm | Derived | The d936la6's 45 Nm × 4.30. |
| `friction_c1_nm_per_rpm` | 0.258 Nm/rpm | Derived | The d936la6's 0.06 Nm/rpm × 4.30; 658 Nm at 1800 rpm with the entry above, 12 % of full load. |
| `boost_floor_frac` | 0.45 | Estimate | As the d936la6's. |
| `boost_tau_s` | 1.2 s | Estimate | As the d936la6's. |
| `starter_stall_torque_nm` | 1290 Nm | Derived | The d936la6's 300 Nm × 4.30. |
| `starter_no_load_rpm` | 250 rpm | Estimate | As the d936la6's. |
| `coolant_initial_c` | 20 °C | Choice | Ambient at start. |
| `coolant_warm_c` | 75 °C | Inherited | As the d936la6's placeholder thermal model. |
| `coolant_gain_c_per_pct` | 0.25 °C/% | Inherited | As the d936la6's. |
| `coolant_tau_s` | 100 s | Inherited | As the d936la6's. |
| `oil_min_rpm` | 50 rpm | Inherited | As the d936la6's placeholder oil model. |
| `oil_base_kpa` | 120 kPa | Inherited | As the d936la6's. |
| `oil_kpa_per_rpm` | 0.22 kPa/rpm | Inherited | As the d936la6's. |
| `oil_max_kpa` | 550 kPa | Inherited | As the d936la6's. |
| `oil_tau_s` | 0.5 s | Inherited | As the d936la6's. |
<!-- /profile -->

### Its simulated engine ECU (`profiles/engines/aux4s.yml`, section `ecu`)

<!-- profile:aux4s.ecu -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `low_idle_rpm` | 750 rpm | Estimate | As the d936la6's. A generator set runs at its rated speed (fallback_rpm); this only bounds the requests. |
| `high_idle_rpm` | 1900 rpm | Estimate | Highest accepted speed request, 5.6 % above rated: room for a PMS to raise a set's speed reference against its 4 % droop at full load. |
| `overspeed_trip_rpm` | 2070 rpm | Estimate | 115 % of the rated 1800 rpm; not read in a source. |
| `fuel_enable_rpm` | 100 rpm | Estimate | As the d936la6's. |
| `running_rpm` | 500 rpm | Estimate | As the d936la6's. |
| `stall_rpm` | 300 rpm | Estimate | As the d936la6's. |
| `start_fuel_pct` | 30 % | Estimate | As the d936la6's. |
| `max_crank_s` | 15 s | Estimate | As the d936la6's. |
| `kp_pct_per_rpm` | 0.817 %/rpm | Derived | The d936la6's 0.10 scaled for the same closed-loop bandwidth: × 35.1 for the inertia (65 / 1.85), ÷ 4.30 for the torque per % fuel. |
| `ki_pct_per_rpm_s` | 2.45 %/(rpm·s) | Derived | The d936la6's 0.30, scaled as the entry above. |
| `droop_pct` | 4 % | Choice | Speed droop from no fuel to full fuel, so that sets in parallel share the load (Cummins, "Basics of Paralleling": load sharing by droop). 4 % is a common setting; not read as a number in that source. |
| `request_timeout_ms` | 200 ms | Choice | 20 missed TSC1 periods of 10 ms, as the d936la6's; the PMS sends every 20 ms, so 10 missed. |
| `fallback_rpm` | 1800 rpm | Choice | Without a fresh speed request the set holds its rated speed, 60 Hz with four poles (msb profile), so that the bus does not collapse when the PMS falls silent (ROADMAP v0.7). |
| `source_address` | 0x00 | J1939 | Preferred address of Engine #1. The machine power gives each set its own (profiles/machines/power.yml). |
<!-- /profile -->

## Switchboard `msb` (`profiles/loads/msb.yml`, v0.7)

The main switchboard and its four generators, `sim/elec/src/elec.c`: one bus, active power only (the voltage regulators are taken as ideal: no voltage, no reactive power), each closed generator held to the bus by a linearised synchronising power and a damping power, a breaker per generator behind a synchronism check, reverse-power and pole-slip trips, overload reported and, above its setting for its delay, tripped. Only the generators' total, 4,620 kVA, is read from a source (the ClassNK register); every other figure is an **Estimate** or a **Choice**, with its reasoning.

<!-- profile:msb.switchboard -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `rated_kva` | 1155 kVA | Derived | 4,620 kVA / 4. The ClassNK Register of Ships (SHUREI II, class no. 173234) gives "4 AC generators 4,620 kVA", read by the maintainer as the total (the register refuses automated fetches). |
| `power_factor` | 0.8 | Estimate | The usual rated power factor of a ship's generator; not read for these sets. Rated active power 924 kW. |
| `efficiency` | 0.95 | Estimate | A generator of about 1 MW; not read in a source. 973 kW of shaft power at the rated 924 kW. |
| `rated_hz` | 60 Hz | Estimate | A ship built in Japan in 2017 (Saiki Heavy Industries, the register); the bus frequency was not read. |
| `rated_rpm` | 1800 rpm | Choice | Four poles at 60 Hz, the speed of a high-speed generator set. The engine profile aux4s matches it. |
| `sync_pu_per_rad` | 2.5 pu/rad | Estimate | Synchronising power, per unit of rated kW per electrical radian: about E'·V/X'd with a transient reactance near 0.4 pu, on the kW base. Not read in a source. A set slips a pole (90°) only at about 3.9 times its rated kW, far beyond what its engine gives. Two sets swing against each other at 19.9 rad/s (3.2 Hz) with the aux4s's inertia, 0.2 rad a 10 ms step. |
| `damping_pu` | 8.7 pu | Choice | Damping power, per unit of rated kW per unit of speed difference: the damper windings, lumped. Not read in a source. With the entry above, two sets' swing as bare inertias has ζ ≈ 0.09; the governors add to it. tests/test_elec.c checks that a swing dies out within 5 s. |
| `breaker_close_ms` | 100 ms | Estimate | From an accepted close order to the main contacts closed; a typical air circuit breaker is faster. Not read in a source. |
| `sync_max_slip_hz` | 0.1 Hz | Estimate | The synchronism check's window. Cummins ("Basics of Paralleling") names the check's conditions but gives no numbers; 0.1 Hz, 10° are common settings, not read in a source. |
| `sync_max_angle_deg` | 10 ° | Estimate | See above. |
| `dead_bus_max_dev_pct` | 5 % | Estimate | A close onto a dead bus needs the set within 5 % of rated frequency (Cummins's "first start" permission, without a number). |
| `reverse_power_pct` | 8 % | Estimate | Reverse power above 8 % of rated kW for the time below opens the breaker; a common setting for diesel sets, not read in a source. |
| `reverse_power_ms` | 3000 ms | Estimate | See above. |
| `overload_pct` | 102 % | Estimate | The overload trip: a load above 102 % of the closed sets' rated kW for the time below opens the most loaded set's breaker. Not read in a source. It sits below what the sets can carry: an aux4s at full fuel gives at most about 960 kW (104 % of its generator's 924 kW) on the bench, at 57.6 Hz, and a larger load pulls the frequency down, and the load with it (tests/test_switchboard.c). The 110 % of the v0.7 design's example could never be reached in steady state. Shedding before it trips is the PMS's job. |
| `overload_ms` | 10000 ms | Estimate | See above. Long enough for a PMS to shed non-essential load first; not read in a source. |
| `load_freq_factor` | 1 | Estimate | The load's relative change per relative change of frequency: 1 % less frequency, 1 % less load, as a mix of motors and resistive loads gives roughly. Not read in a source. |
<!-- /profile -->

The switchboard on the bus (v0.7 step 3, `sim/runtime/src/switchboard.c`): its address and how often it sends `OC_EP_STATUS` and each generator's `OC_EP_GEN` ([bus-interface.md](bus-interface.md#the-power-management-interface-v07)).

<!-- profile:msb.bus -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `address` | 0x50 | Choice | The switchboard's source address: no other node of open-crank uses it. Unverified as a J1939 preferred address; no public source read assigns one to a switchboard. |
| `status_period_ms` | 100 ms | Choice | OC_EP_STATUS, the bus and the breakers, as the v0.7 design set it. Ten times the physics step. |
| `gen_period_ms` | 100 ms | Choice | Each generator's OC_EP_GEN, one step apart after the status, so the switchboard sends at most one frame a step. At the synchronism check's 0.1 Hz slip the phase angle moves 3.6° between two frames, inside its 10° window. |
<!-- /profile -->

## Machine `power` (`profiles/machines/power.yml`, `OC_BENCH_POWER`, v0.7)

Four `aux4s` sets on the switchboard `msb`, generator N on engine N. Its device under test is a PMS, the reference one below (since v0.7 step 4). The scenario sets the load (`elec.essential_kw`, `elec.nonessential_kw`) and may work the switchboard by hand (`elec.genN.close`, `elec.shed`), beside the PMS. Each set's local panel holds a start order until the engine runs or its ECU's `max_crank_s` passes (15 s on `aux4s`), and a stop order takes its key off.

<!-- profile:power.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `aux4s` | Choice | Generator set 1: engine and generator 1 of the switchboard msb. |
| `engines[0].ecu` | `aux4s` | Choice |  |
| `engines[0].level2` | none | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | As every machine (single.yml). |
| `engines[0].name.ecu_instance` | 0 | Choice |  |
| `engines[0].name.function_instance` | 0 | Choice | Tells the four sets apart: set 1 is 0, set 4 is 3. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 4 | J1939 | Marine (AgIsoStack++ IndustryGroup::Marine). |
| `engines[0].name.arbitrary_address_capable` | false | Choice |  |
| `engines[0].drives_pump` | false | Choice | No hoist pump: the load is the generator (elec). |
| `engines[1].plant` | `aux4s` | Choice | Generator set 2: engine and generator 2 of the switchboard msb. |
| `engines[1].ecu` | `aux4s` | Choice |  |
| `engines[1].level2` | none | Choice |  |
| `engines[1].address` | 0x01 | Choice | The address after the previous set. Unverified as a J1939 preferred address. |
| `engines[1].name.identity_number` | 2 | Choice |  |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 1 | Choice |  |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 4 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice |  |
| `engines[2].plant` | `aux4s` | Choice | Generator set 3: engine and generator 3 of the switchboard msb. |
| `engines[2].ecu` | `aux4s` | Choice |  |
| `engines[2].level2` | none | Choice |  |
| `engines[2].address` | 0x02 | Choice | The address after the previous set. Unverified as a J1939 preferred address. |
| `engines[2].name.identity_number` | 3 | Choice |  |
| `engines[2].name.manufacturer_code` | 2047 | Choice |  |
| `engines[2].name.ecu_instance` | 0 | Choice |  |
| `engines[2].name.function_instance` | 2 | Choice |  |
| `engines[2].name.function` | 0 | J1939 |  |
| `engines[2].name.vehicle_system` | 0 | Choice |  |
| `engines[2].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[2].name.industry_group` | 4 | J1939 |  |
| `engines[2].name.arbitrary_address_capable` | false | Choice |  |
| `engines[2].drives_pump` | false | Choice |  |
| `engines[3].plant` | `aux4s` | Choice | Generator set 4: engine and generator 4 of the switchboard msb. |
| `engines[3].ecu` | `aux4s` | Choice |  |
| `engines[3].level2` | none | Choice |  |
| `engines[3].address` | 0x03 | Choice | The address after the previous set. Unverified as a J1939 preferred address. |
| `engines[3].name.identity_number` | 4 | Choice |  |
| `engines[3].name.manufacturer_code` | 2047 | Choice |  |
| `engines[3].name.ecu_instance` | 0 | Choice |  |
| `engines[3].name.function_instance` | 3 | Choice |  |
| `engines[3].name.function` | 0 | J1939 |  |
| `engines[3].name.vehicle_system` | 0 | Choice |  |
| `engines[3].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[3].name.industry_group` | 4 | J1939 |  |
| `engines[3].name.arbitrary_address_capable` | false | Choice |  |
| `engines[3].drives_pump` | false | Choice |  |
| `address_claiming` | true | Choice | Every engine claims its address at key-on, as on the two-engine machines (docs/bus-interface.md, Address claiming). |
| `pump` | none | Choice | No hoist pump. |
| `elec` | `msb` | Choice | The main switchboard; generator N is engine N's. |
| `switchboard` | `msb` | Choice | The switchboard on the bus: it takes the PMS's OC_EP_BREAKER and sends OC_EP_STATUS and OC_EP_GEN (docs/bus-interface.md). |
| `crane` | none | Choice | No crane (v0.9's machine crane has one). |
| `step_ms` | 10 ms | Choice | Physics step, as every machine's. tests/test_elec.c checks the synchronising coupling is stable at it. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | Unused (no pump); kept at every machine's value. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 0 ms | Choice | No operator panel (0 is never sent). |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). |
<!-- /profile -->

## Pump `ls180` (`profiles/loads/ls180.yml`, v0.9)

The crane's one load-sensing pump, for its four movements. Every entry is the hoist pump's but its displacement, 180 cm³: the published single-line pull at the published rope speed needs 339 L/min at 280 bar (computed), which 180 cm³ gives at 1900 rpm.

<!-- profile:ls180.pump -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `displacement_max_cc_rev` | 180 cm³/rev | Estimate | Computed: the published single-line pull (19,400 lbs, 86.3 kN; Liebherr TD 205.00.US10.2012) at the published 110 m/min (LTM 1130-5.1 operating instructions, BAL 1.03 §8.3) needs 339 L/min at 280 bar; 180 cm³ gives 342 L/min at 1900 rpm. The hoist's 140 cm³ would reach 86 m/min. Every other entry is the hoist pump's. |
| `gear_ratio` | 1 | Choice | Pump on the crankshaft speed. |
| `hm_efficiency` | 0.9 | Inherited |  |
| `standby_pressure_bar` | 20 bar | Inherited |  |
| `ls_margin_bar` | 20 bar | Estimate | Load-sensing margin, typically 15–30 bar. |
| `relief_pressure_bar` | 300 bar | Inherited | Was `max_pressure_bar`. |
| `standby_displacement_frac` | 0.03 | Estimate | A destroked pump still covers leakage. The old model held full displacement at standby (≈50 Nm at idle); this gives ≈1.5 Nm. |
| `active_threshold_pct` | 1 % | Choice | Below this command no function is active. |
| `displacement_tau_s` | 0.1 s | Estimate | Swash-plate response. |
| `pressure_tau_s` | 0.25 s | Inherited | Was the hard-coded pressure ramp. |
<!-- /profile -->

## Crane `boom60` (`profiles/cranes/boom60.yml`, `sim/crane/`, v0.9)

A mobile crane's superstructure behind the load port (`OC_LOAD_CRANE`, [`sim/crane/include/opencrank/crane.h`](../sim/crane/include/opencrank/crane.h)): its geometry, its published speeds, one displacement per movement and our own load chart. The sources are cited in the profile, and no manufacturer data is in it beyond the published speeds and limits. Each size is checked against what the model reaches in `tests/test_crane.c`: each movement alone reaches its published speed with a light hook at 1900 rpm, every full-speed flow fits the pump at 1900 rpm, the published pull lifts at relief minus the margin, and the boom rises with a load at the chart's limit at every length from 30° (findings F-88, F-89).

<!-- profile:boom60.crane -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `pivot_height_m` | 3 m | Estimate | The boom's pivot on a five-axle carrier's superstructure, about the carrier's deck height plus the turntable. |
| `pivot_offset_m` | -1 m | Estimate | The pivot sits behind the slewing axis, as on telescopic cranes with the luffing cylinder in front of it. |
| `luff_min_deg` | 1.2 ° | Published | BAL 1.03 §8.3 (luffing from 1.2° to 82°). |
| `luff_max_deg` | 82 ° | Published | BAL 1.03 §8.3. |
| `boom_min_m` | 12.7 m | Published | BAL 1.02 §2.10 (one pivot section and five telescopic sections, 12.7 m to 60 m). |
| `boom_max_m` | 60 m | Published | BAL 1.02 §2.10. |
| `rope_max_m` | 250 m | Published | TD, hoist rope 7/8" × 820 ft (250 m). |
| `hook_min_hang_m` | 2 m | Estimate | The shortest the hook block hangs below the boom's head before the two-block limit. |
| `boom_mass_t` | 25 t | Estimate | The boom with its six sections. The design gave 25–40 t; 25 t lets the luffing cylinder hold the boom extended at moderate angles within relief with this file's cylinder size. |
| `boom_cg_frac` | 0.4 | Estimate | The heavier lower sections put the centre of gravity below mid-length. |
| `base_inertia_kgm2` | 200000 kg·m² | Estimate | The superstructure (counterweight, engine, cab) about the slewing axis, without the boom and the hook. |
| `hoist_full_mpm` | 110 m/min | Published | BAL 1.03 §8.3, rope speed 0–110 m/min on a single line (TD gives 360 ft/min, another edition). |
| `luff_full_deg_s` | 1.2431 °/s | Derived | BAL 1.03 §8.3, luffing from 1.2° to 82° in about 65 s. |
| `tele_full_m_s` | 0.12128 m/s | Derived | BAL 1.03 §8.3, telescoping from 12.7 m to 60 m in about 390 s (TD gives 511 s, another edition). |
| `slew_full_rpm` | 1.45 rpm | Published | BAL 1.03 §8.3, 0–1.45 rpm (TD gives 1.5 rpm, another edition). |
| `hoist_l_per_m` | 3.08 L/m | Estimate | Computed: the published single-line pull, 86.3 kN (TD), at 280 bar (relief minus the pump's margin) is 3.08 L per metre of rope; at 110 m/min, 339 L/min. The drum, its gear and its fixed-displacement motor (BAL 1.02 §2.5) are this one number. |
| `luff_l_per_deg` | 4.4 L/° | Estimate | The differential luffing cylinder (BAL 1.02 §2.6) as one number: 4.4 L per degree is 0.252 m³ per radian, 7.1 MN·m at 280 bar, and 328 L/min at the full luffing speed. Sized so that the boom rises with a load at the chart's limit at every length from 30° (tests/test_crane.c); 4.0 L per degree could not at 60 m below 40°. |
| `tele_l_per_m` | 12 L/m | Estimate | The telescoping cylinder, 12 L per metre of boom; 87 L/min at the full telescoping speed. |
| `slew_l_per_rev` | 130 L/rev | Estimate | The slewing motor through its planetary gear (BAL 1.02 §2.7), 130 L per revolution: 189 L/min at 1.45 rpm, and about 580 kN·m at 280 bar, which accelerates a heavy hook at 21 m to full speed in about 3 s. |
| `tele_friction_kn` | 20 kN | Estimate | The sections' slide pads. |
| `slew_friction_knm` | 20 kN·m | Estimate | The three-row roller ring. |
| `lowering_bar` | 40 bar | Estimate | An overrunning load (hoist down, luffing down, telescoping in, a slew braking) needs only the brake valve's pilot pressure (BAL 1.02 §2.6). |
| `start_luff_deg` | 40 ° | Choice | The pose at the start, unless a scenario sets crane.pose.*. |
| `start_boom_m` | 12.7 m | Choice |  |
| `start_rope_m` | 10 m | Choice |  |
| `chart_moment_tm` (m → t·m) | 12.7 → 400, 30 → 330, 45 → 250, 60 → 160 | Estimate | Our own load chart, coarse: the largest load moment at each boom length (the lower of the boom's strength and the crane's stability, as one number), linear between the lengths. Compared by hand with TD's chart for its order of magnitude (within about a factor of 1.5 at the same length and radius), and not copied from it. |
| `chart_max_t` (m → t) | 12.7 → 120, 30 → 60, 45 → 40, 60 → 15 | Estimate | Our own: the largest load at each boom length, at short radii. |
| `sensors_period_ms` | 20 ms | Choice | OC_CRANE_SENSORS, as often as the levers. |
<!-- /profile -->

## Machine `crane` (`profiles/machines/crane.yml`, `OC_BENCH_CRANE`, v0.9)

Built from `mixed`: the superstructure's `d936la6` (engine A, `0x00`) turns the pump `ls180` behind the crane `boom60`, and the chassis' `d9508a7` (engine B, `0x01`) idles beside it on its own governor, with no load and no TSC1. Both claim their addresses.

<!-- profile:crane.bench -->
| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `engines[0].plant` | `d936la6` | Choice | Engine A, the superstructure's: it turns the crane's pump and the device under test commands it. A representative class, not the D 934 of BAL 1.02 §2.2. |
| `engines[0].ecu` | `d936la6` | Choice |  |
| `engines[0].level2` | `d936la6` | Choice |  |
| `engines[0].address` | 0x00 | J1939 | Preferred address of Engine #1. |
| `engines[0].name.identity_number` | 1 | Choice | Unique among the nodes of a machine. |
| `engines[0].name.manufacturer_code` | 2047 | Choice | The field's largest value. Unverified: it must be assigned to no real manufacturer; SAE J1939DA lists the codes (docs/bus-interface.md). |
| `engines[0].name.ecu_instance` | 0 | Choice | One ECU per engine. |
| `engines[0].name.function_instance` | 0 | Choice | Tells the engines of one machine apart: engine A 0, engine B 1. In a conflict over one address, engine A's lower NAME wins. |
| `engines[0].name.function` | 0 | J1939 | Engine (function 0; AgIsoStack++ Function::Engine, docs/bus-interface.md). |
| `engines[0].name.vehicle_system` | 0 | Choice | Unverified: no public source read sets it (docs/bus-interface.md). |
| `engines[0].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[0].name.industry_group` | 3 | J1939 | Construction equipment, a crane (AgIsoStack++ IndustryGroup::ConstructionEquipment). |
| `engines[0].name.arbitrary_address_capable` | false | Choice | No engine in v0.5 picks another address. |
| `engines[0].drives_pump` | true | Choice | Engine A turns the crane's pump. |
| `engines[1].plant` | `d9508a7` | Choice | Engine B, the chassis': it runs on its own low-idle governor with no load and no TSC1 (travel and outriggers come after v1.0). A representative class, not the D 856 of BAL 1.02 §1.3. |
| `engines[1].ecu` | `d9508a7` | Choice |  |
| `engines[1].level2` | `d9508a7` | Choice | d9508a7 has no Level 2 section: at Level 2 engine B stays simulated on the host beside engine A on the board. |
| `engines[1].address` | 0x01 | Choice | The address after engine A's. Unverified as J1939's preferred address for a second engine. |
| `engines[1].name.identity_number` | 2 | Choice |  |
| `engines[1].name.manufacturer_code` | 2047 | Choice |  |
| `engines[1].name.ecu_instance` | 0 | Choice |  |
| `engines[1].name.function_instance` | 1 | Choice |  |
| `engines[1].name.function` | 0 | J1939 |  |
| `engines[1].name.vehicle_system` | 0 | Choice |  |
| `engines[1].name.vehicle_system_instance` | 0 | Choice |  |
| `engines[1].name.industry_group` | 3 | J1939 |  |
| `engines[1].name.arbitrary_address_capable` | false | Choice |  |
| `engines[1].drives_pump` | false | Choice | Engine B turns no load. |
| `address_claiming` | true | Choice | Every engine claims its address at key-on and waits 250 ms before anything else (docs/bus-interface.md, Address claiming). |
| `pump` | `ls180` | Choice | The crane's pump, 180 cm³ (profiles/loads/ls180.yml). |
| `elec` | none | Choice | No electrical plant (v0.7's machine power has one). |
| `switchboard` | none | Choice | No switchboard on the bus. |
| `crane` | `boom60` | Choice | The crane's plant behind the load port (OC_LOAD_CRANE): its pump is the one above, on engine A. |
| `step_ms` | 10 ms | Choice | Physics step (explicit Euler). Matches the fastest message period. |
| `pump_cmd_timeout_ms` | 200 ms | Choice | A stale pump command counts as zero, as a de-energised proportional solenoid would. |
| `eec1_period_ms` | 10 ms | J1939 | EEC1 rate given for engine speed. |
| `eflp1_period_ms` | 500 ms | J1939 |  |
| `et1_period_ms` | 1000 ms | J1939 |  |
| `operator_period_ms` | 20 ms | Choice | Typical CAN joystick rate. |
| `dm1_period_ms` | 1000 ms | J1939 | DM1 once a second, and at once when the active codes change (J1939-73). With two codes it is a BAM, packets 50 ms apart (J1939-21: 50 to 200 ms). |
<!-- /profile -->

## Machine `crane_mj` (`sim/runtime/src/machines.c`, `crane_mj()`, v1.1)

`crane` with its crane's mechanics owned by a peer (`OC_LOAD_EXTERNAL`, [ARCHITECTURE §4.6](../ARCHITECTURE.md)): every parameter of [`crane`](#machine-crane-profilesmachinescraneyml-oc_bench_crane-v09) and of `boom60`'s hydraulics holds as above. The joints' mechanics are the peer's: open-crane's MuJoCo crane, whose parameters are open-crane's (its `docs/cosim.md`). It has no profile of its own: `crane_mj()` is a copy of `OC_BENCH_CRANE` with the one field below.

| Parameter | Value | Provenance | Notes |
|---|---|---|---|
| `crane_external` | true | Choice | The crane load is `OC_LOAD_EXTERNAL`: the hydraulics here (`crane_hyd_step()`), the mechanics the peer's. |
| `OC_EXTERNAL_HOLD_FACTOR` | 1.5 × relief | Estimate | The force limit sent while a brake valve holds a movement (not raising its load, or stalled): a counterbalance valve holds an overrunning load up to its setting, which is above relief; 1.5 times relief (450 bar on `ls180`) is a margin above any load the pump can raise, not a published figure (`load.h`). |
| raising limit | (relief − margin) × displacement | Derived | The force limit sent while a movement raises its load: `crane_hyd_pmax_bar()` (280 bar on `ls180`) times the displacement per metre or radian (`crane_disp_m3()`), so a stall against relief happens in the peer's physics. The slew always gets it. |
| link step | 10 ms | Choice | The bench's step, declared in the link's handshake; a peer that declares another is refused. |
| step timeout | 500 ms | Choice | open-tick's (`otk_cosim`'s default): a peer that does not answer within it ends the run, exit 6 (`OC_EXIT_COSIM`). |

## Level 2's fidelity requirements (`profiles/machines/single.yml`, section `fidelity`)

What a Level 2 run asks of the bridge (open-tick `docs/bridge-protocol.md` §7). The build generates the fidelity file from the profile, and the test `fidelity_file` checks that it equals [`sim/l2/fidelity.csv`](../sim/l2/fidelity.csv), the file `open-crank-hil --fidelity` is given. An empty cell asks for nothing.

<!-- profile:single.fidelity -->
| Signal | Direction | Transport | `max_rate_hz` | `resolution_ns` | `latency_ns` | `jitter_ns` | `logic_v` | Provenance | Notes |
|---|---|---|---|---|---|---|---|---|---|
| `crank` | to_dut | rotary | 2400 | 100 |  | 1000 | 3.3 | Derived | 2400 Hz is 2400 rpm, the ECU's overspeed trip, on the 60-tooth wheel (60 tooth positions a revolution, 40 revolutions a second). 100 ns of resolution and 1 µs of jitter were chosen with Level 2's design (v0.4), against the reference ECU's tooth timing. |
| `cam` | to_dut | rotary | 20 |  |  |  | 3.3 | Derived | One cam pulse every 720°, at 2400 rpm. |
| `inj1` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
| `inj2` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
| `inj3` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
| `inj4` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
| `inj5` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
| `inj6` | from_dut | capture | 20 | 1000 | 40000000 |  | 3.3 | Choice | One injection every 720° at 2400 rpm (20 a second). 40 ms from the DUT to the plant, as the misfire judgement waits (`capture_delay_steps`), above open-tick's bound of 31.2 ms (the maintainer's decision, 2026-11-28). |
<!-- /profile -->
