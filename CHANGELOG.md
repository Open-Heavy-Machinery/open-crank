# Changelog

All notable changes to this project. From 1.0.0 the embedded control API ([docs/api.md](docs/api.md)) follows Semantic Versioning; everything outside it (the simulator, the runners, the tools) is pre-alpha and may change in any release.

## Unreleased

### Added

- **A bus heartbeat LED on the Level 1 board** (`oc-stm32g4-demo-crane` only): PB3 (D13), on while the board receives frames and off once 200 ms pass without one, so a bus that stops shows on camera (F-149's run2). Every other firmware is byte-identical to v1.3.0's ([platforms/stm32g4/README.md](platforms/stm32g4/README.md)).
- **The STM32CubeIDE variant catches up with the CMake build** (`demo/main_user_code.c`): the 16-frame transmit queue, the serial lines on the virtual COM port and, with `OC_MC_CRANE` defined, the crane with its three LEDs. It still has no watchdog (SR-11).

### Fixed

- **The CubeIDE recipe builds from a current clone again:** `portable/j1939` and `portable/machine_ctrl` are the source locations, not all of `portable`, whose `engine_ecu`, `pms_ctrl` and `propulsion_ctrl` (since v0.7) failed to compile without their include paths.

## v1.3.0: The LMB's cut held, and its LEDs on the board (2026-12-08)

Found on the board in the demo's cut 1, a person operating the crane with open-crane's virtual cab against MuJoCo's crane: with a lever held, the load moment limiter's cut came and went (F-144). The embedded control API does not change (`tools/check_api.py`: 507 entries, 0 changed; a context's fields are not contract), and `portable/` changes in `machine_ctrl` and `version.h`.

### Changed

- **The LMB's cut is held until the lever returns to neutral** (SR-43, [#101](https://github.com/Open-Heavy-Machinery/open-crank/pull/101)). A movement the stop cut (hoisting up, luffing down, telescoping out) stays cut while its lever is held that way, even once the utilisation falls back under 100 %; a fresh, valid lever in the dead band or the other way releases it, and a stale one neither holds nor releases. The STOP cut (SR-38) and the state and utilisation in OC_CRANE_VALVES (SR-39) do not change. This is open-crank's design, not a quoted rule: no standard consulted fixes how a cut is released ([docs/safety.md](docs/safety.md), SR-43).
  - The oracle keeps the same memory, so Z3 to Z5 do not count a held movement as held and not cut.
  - `crane_mj`'s references for `luff_down_overload`, `hoist_over_chart` and `tele_out_overload` were recorded again, with the same verdicts. Every other trace is byte-identical to v1.2.0's (CI's `traces` jobs on #101).
  - On the board, the nine `crane_mj` scenarios pass 113 of 113, and `luff_down_held` fails H1 on v1.2.0's firmware. With a person operating, a cut spool reopened 10 to 15 times per run without the hold and 0 times with it.

### Added

- **`luff_down_held`** (`crane`, `crane_mj`): luffing down held into the cut for 24 s. H1 (SR-43) fails the controller without the hold on `crane_mj`.
- **The LMB's LEDs on the Level 1 board** ([#100](https://github.com/Open-Heavy-Machinery/open-crank/pull/100), `oc-stm32g4-demo-crane` only): green on PB4 below 90 %, red blinking at 2 Hz from 90 %, red steady from 100 % or with the sensors stale, red steady in FAULT, both off while waiting for the engine ([platforms/stm32g4/README.md](platforms/stm32g4/README.md)). They let a video of the demo show that the board is the controller. #100 left every other firmware byte-identical; #101's controller change reaches every firmware that runs `machine_ctrl`.

## v1.2.0: Free operation, a cab on the bus (2026-12-08)

A person drives the crane from a node of their own on the bus, a cab, with no script, and the oracle grades what it sees (v1.2, [#97](https://github.com/Open-Heavy-Machinery/open-crank/pull/97); the demo's cut 1, with open-crane v0.4's virtual cab, *(planned)*). The embedded control API and the bus interface do not change, `portable/` changes only in `version.h`, and every earlier trace is byte-identical to v1.1.1's.

### Added

- **`--cab <address>`** on `open-crank-sil` and `open-crank-accept`, on `crane` and `crane_mj`: the bench sends neither OC_CRANE_LEVERS nor OC_OPERATOR, and a cab at that address does; refused at the bench's, the device under test's or an engine's address. The crane's oracle reads the levers from the cab. With `--cab`, Ctrl+C ends the run with its verdicts, every window graded up to the last step ([docs/acceptance.md](docs/acceptance.md), "Free operation"). Without `--cab`, Ctrl+C still gives no verdict.
- **`scenarios/crane_mj/free_operation.csv`**: both engines started, `luff_down_overload`'s pose and hook, no lever row, 10 minutes. Its criteria hold whatever the operator does: Z1, Z2, Z6 to Z10, and C1 to C8 (SR-42: a spool away from 0 only while the cab's levers are fresh).
- **`tools/free_vcan_check.sh` and `tools/scripted_cab.py`**: free operation on `vcan` with a scripted cab of the standard library; in CI on `crane`, and on `crane_mj` with the kinematic peer and with MuJoCo's crane.

## v1.1.1: Z6 on a real bus (2026-12-08)

A fix to the crane's oracle, found when open-crane v0.3 ran `crane_mj` against the Level 1 board ([#95](https://github.com/Open-Heavy-Machinery/open-crank/pull/95)). Nothing changes for a controller. The embedded control API and the bus interface are as in v1.1.0, `portable/` changes only in `version.h`, and every trace is byte-identical to v1.1.0's.

### Fixed

- **Z6 compares with the last two OC_CRANE_SENSORS** (`lmb_err_pct`, [docs/acceptance.md](docs/acceptance.md), "The crane"). Z6 checks the controller's utilisation against the oracle's; on a real bus the controller may send its valves before it has read the last sensors.
  - On the board, four `crane_mj` scenarios failed only Z6 against the last sensors alone, up to 20.8 % in `all_four_heavy`, where MuJoCo's utilisation moves 50 % in one 20 ms period.
  - Offline, the board's value matched the last sensors or the ones before within 0.25 %, OC_CRANE_VALVES' half bit, in every frame.
  - With the fix, all eight scenarios pass on the board, 101 of 101 criteria ([open-crane's evidence](https://github.com/Open-Heavy-Machinery/open-crane/tree/v0.3.0/docs/measurements/2026-12-08-board-cosim)).
  - `tests/test_accept.c` checks it, and fails on v1.1.0's oracle. In memory every verdict stays the same.

## v1.1.0: MuJoCo's crane behind the load port (2026-12-08)

A crane whose mechanics a physics engine not written here computes, in lockstep with the bench (v1.1, [#93](https://github.com/Open-Heavy-Machinery/open-crank/pull/93); phase b, cut 1, of the coupling with [open-crane](https://github.com/Open-Heavy-Machinery/open-crane)). The machine `crane_mj` keeps `crane`'s hydraulics, controller and calibration, and hands its joints to open-crane's MuJoCo crane over open-tick v0.6's co-simulation link. The embedded control API, `portable/` and the bus interface do not change.

- Built on open-tick v0.6.0 (the lockstep co-simulation link). Every earlier machine's traces and frame logs are byte-identical to v1.0.0's.

### Added

- **`OC_LOAD_EXTERNAL` and the machine `crane_mj`** ([ARCHITECTURE §4.6](ARCHITECTURE.md)): per movement a speed target and a force limit to the peer, positions, speeds, forces and the hook's offset back; six trace columns (the sway and the forces). `--peer <command>` on `open-crank-run`, `-sil`, `-accept` and `-accept-loop`; a peer that is missing, slow or gone ends the run with exit 6. `sil --lateness` and `accept --lateness` write how late each step woke up.
- **`scenarios/crane_mj/`**: `crane/`'s seven scenarios and `slew_stop_sway`, against open-crane's peer; O1 and L1 rewritten for the real crane's physics, with their reason ([docs/acceptance.md](docs/acceptance.md), "The crane with MuJoCo"). Reference runs in `scenarios/crane_mj/reference/`, compared within a tolerance written before measuring (`tools/cosim/compare_reference.py`).
- **`tools/cosim/crane_kinematic_peer.py`**: a peer of the standard library for the link's tests without MuJoCo.
- **CI job `crane_mj`**: open-crane's peer at a pinned commit, with MuJoCo 3.17.0 from its installer.

### Changed

- **The crane plant is split** into its hydraulics (`sim/crane/src/crane_hyd.c`: the pump, the flow sharing, relief, the stalls, the torque on engine A) and its kinematics (`crane.c`), byte-identical; `OC_LOAD_CRANE` uses both, `OC_LOAD_EXTERNAL` the hydraulics with the peer's mechanics.

### Found

- With a swinging load, a limiter that reads the luffing cylinder sees about 2 % less than the load while the boom luffs down, and stopping the boom raises the cylinder's reading to 117–118 %: on `crane_mj` the LMB stops luffing down at 53.3° where the kinematic crane stopped before 54° (SR-38; recorded, the controller is not changed in v1.1).

## v1.0.0: The embedded control API (2026-12-06)

Your firmware at both levels at once (v1.0, [#89](https://github.com/Open-Heavy-Machinery/open-crank/pull/89)). open-crank declares a public API and keeps it under Semantic Versioning from this release: the J1939 codec headers and the call pattern of its four reference units, with what may change in a minor version and what never does ([docs/api.md](docs/api.md)). It is checked in CI against a committed snapshot, and by an example built only against the installed headers. Both levels now run on boards together: the reference machine controller on a second NUCLEO-G431KB governs the reference engine ECU on the first, which open-tick's Tang Nano 20K turns, and every Level 2 scenario passes with both in the loop ([docs/measurements/2026-12-06-v10-two-boards](docs/measurements/2026-12-06-v10-two-boards/README.md)). On the crane, the pump now eases down at a release: engine A peaks at 1895 rpm on the board, where v0.9.0 reached 2247 rpm, 53 rpm under the controller's overspeed fault (F-102). The reference ECU reports torque as J1939 defines it (F-99), and every board tool picks its board by serial number (F-105).

- Built on open-tick v0.5.0 (unchanged).

### Added

- **The API** (docs/api.md): the contract open-crank keeps from 1.0.0, the codec headers and the call pattern of the four reference units. `opencrank/version.h`; `install` rules for `portable/`; `examples/api_consumer`, built only against the installed headers; `tools/check_api.py` against the snapshot `api/v1.0.0.txt`. `PC_STEP_MAX_FRAMES` for the propulsion controller, as the other units have.
- **SR-42, a release eases the load off the engine** (F-102): on `crane`, a lever moving towards 0 is followed down at 100 %/s.
- **Two NUCLEO-G431KBs on one bench** (F-105): every tool in `tools/board/` picks its board by ST-LINK serial (`--serial`, `OC_STLINK_SERIAL`; `hilrun.py --l1-serial`, `--l2-serial`) and refuses to run with two connected and none named; CTest `board_select` checks it against a fake sysfs. `hilrun.py --mc-board` runs Level 2 with the controller on the Level 1 board.
- **`oc-stm32g4-demo-crane`**, the claiming controller in crane mode, and in every controller build a 16-frame software transmit queue in front of the FDCAN's three buffers, with one line a second on the ST-LINK's virtual COM port (frames sent, the queue's high-water mark, drops, `mc_step`'s worst cycles).

### Changed

- **The reference engine ECU reports EEC1's torque as J1939 defines it** (F-99): SPN 512 and 513 in percent of a 1600 Nm reference torque, from a full-load curve and friction in `EcuParams`. Until now both carried the governor's fuel %.
- **SR-41** is bounded in time: a spool may exceed its lever only while it eases down after a release (Z3: 1.1 s).

## v0.9.0: The crane's kinematics (2026-12-06)

The machine moves (v0.9). A new machine, `crane`, has two engines, as a mobile crane does: the superstructure's `d936la6` turns one load-sensing pump of 180 cm³ for four movements (hoist, luffing, telescoping and slew), and the chassis' `d9508a7` idles beside it on the same J1939 segment. The crane's kinematics sit behind the load port and load the engine through the pump. The reference controller shares the pump's flow between the movements, raises the engine's speed with the flow asked for, keeps v0.8's anti-stall over the whole pump and limits the load moment. The reference engine ECU claims its address (J1939-81), so the crane runs on the board with its engine A at Level 2. [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) draws the crane from its trace. No manufacturer meshes and no manufacturer load chart.

- Built on open-tick v0.5.0 (unchanged).

### Added

- **The machine `crane`** (v0.9 step 1, #86), built from `mixed` with address claiming: engine A (`0x00`) turns the pump `ls180` behind the crane `boom60`; engine B (`0x01`) idles on its own governor. New profiles: the pump `ls180` (180 cm³, an Estimate: the published rope speed at full pull at 1900 rpm), the crane `boom60` (new kind `crane`) and the machine `crane`; every machine profile states `crane: none`.
- **The crane's plant** (`sim/crane`, `OC_LOAD_CRANE`), a fourth kind of load behind the load port, holding its pump: slew with inertia, luffing from 1.2° to 82°, a telescopic boom from 12.7 m to 60 m, the rope on its reeving and the hook as a point mass. The flows add up, the most loaded movement sets the pressure, and when the pump gives less than asked every movement slows alike. Its speeds and limits are the LTM 1130-5.1's; its displacements, masses and load chart are Estimates, each checked against what the model can reach (`tests/test_crane.c`). Scenario signals `crane.hoist`, `.luff`, `.tele`, `.slew`, `.hook_t`, `.reeving`, `.pose.*`, and trace columns for the joints, radius, hook height, pressure, flow and utilisation.
- **Three messages of open-crank's own** (v0.9 step 2, Proprietary B, `opencrank/oc_crane_msgs.h`): `OC_CRANE_LEVERS` (`0xFF50`, the operator's four lever axes, from the bench), `OC_CRANE_VALVES` (`0xFF51`, the controller's four spools with its load moment limiter's utilisation and state) and `OC_CRANE_SENSORS` (`0xFF52`, the slewing and luffing angles, the boom's length, the rope and the luffing cylinder's pressure, from the bench). In `docs/bus-interface.md` and the DBC (25 messages), with vectors.
- **The reference controller's crane mode** (v0.9 step 3, `McParams.crane`, `open-crank-mc --crane`):
  - flow sharing: when the levers ask for more than the pump gives, every spool is its lever times the same factor (SR-41);
  - speed with flow: the speed request rises with the flow asked for, 5 % above the speed that gives it, up to 1900 rpm;
  - v0.8's anti-stall, power cap and ramp over the whole pump (SR-40);
  - a load moment limiter with its own copy of the load chart, the load from the luffing cylinder's pressure: a warning from 90 % (SR-39), and from 100 % or with stale sensors it cuts hoisting up, luffing down and telescoping out (SR-38).
- **The reference engine ECU's address claim** (v0.9 step 4, `EcuParams.address_claiming`, off by default; firmware `oc-stm32g4-ecu-claim`): Address Claimed at power-on and EEC1 250 ms later, answers to a Request, and a Cannot Claim and silence on losing to a lower NAME.
- **Level 2 with a second engine** (`--machine` in `open-crank-l2-run` and `open-crank-hil`): engine B runs as Level 1 runs it and the crane's plant sits on engine A. Until v0.9 Level 2 refused every machine but `single`.
- **The crane's acceptance** (v0.9 step 5): seven scenarios in `scenarios/crane/` with a third observables table (`accept_crane.c`, 16 observables: the oracle computes the utilisation from the sensors itself), and two at Level 2 in `scenarios/crane_l2/`. In memory, on `vcan` (`open-crank-mc --claim --crane`) and on the board (`tools/board/hilrun.py --machine crane`).
- `viewer-crane.json`: the crane's layout for open-rig, with a `kinematics` block that describes the crane as a chain of joints, checked against the plant's radius and hook height by `tools/check_viewer.py`.
- SR-38 to SR-41; 26 mutations in `tools/mutation_check.sh` (220 in all) and five acceptance mutants (29 killed).
- Evidence on the board: [docs/measurements/2026-12-06-v09-ecu-claim/](docs/measurements/2026-12-06-v09-ecu-claim/) (the claim: EEC1 250.7 ms after it, a Request answered in 8 ms, a lower NAME answered in 3 ms) and [docs/measurements/2026-12-06-v09-crane-board/](docs/measurements/2026-12-06-v09-crane-board/) (40 of 40 criteria in seven hard runs, all `ok` at the first attempt).

### Changed

- **No trace or frame log of an earlier machine changes:** 52 runs (Level 1 traces and frame logs, Level 2 traces) are byte-identical to `v0.8.0`'s.
- The stack on its worst path grows with the crane and the claim: `mc_step` 172 bytes (132), `mc_handle_frame` 168 (160), `ecu_step` 100 (80), `ecu_handle_frame` 88 (72).
- ARCHITECTURE.md says what the crane forced to change in the core, and why.

### Known limitations

- **The power cap does not bind on `crane`:** the engine's full-load torque from 1000 rpm is above the pump's 955 Nm at relief. The turbocharger's lag is held by the ramp and anti-stall.
- **The overshoot at a release:** with 60 t released at 1900 rpm, engine A reaches 2241–2247 rpm on the board and 2277–2280 rpm in the Level 2 loop, within 20–53 rpm of the controller's overspeed fault (2300). No criterion fails; a change to the controller's law waits for the maintainer's decision.
- SR-38, SR-39 and SR-41 are graded at Level 1 only: Level 2's observables table has three free slots of open-tick's 16.
- No hook sway, boom deflection, outriggers or tipping model; the load chart is our own and coarse (one moment and one load per boom length).

## v0.8.0: Level 1 governs Level 2 (2026-12-05)

Level 1 governs Level 2 (v0.8): a machine controller and an engine ECU, each a device under test, in one loop. The reference controller gains anti-stall: on a hoist lever step at low speed, `v0.7.0`'s controller let the `d936la6` fall to 278–370 rpm and stopped in FAULT; it now holds 747 rpm at 750, 887–899 at 1000 and 1414–1422 at 1500. On the board it runs as its own process on `can0`, governing the reference ECU on the NUCLEO-G431KB (74 of 74 criteria; [docs/measurements/2026-12-05-v08-board/](docs/measurements/2026-12-05-v08-board/)). All four exit criteria of v0.8 are met.

- Built on open-tick v0.5.0 (unchanged).

### Added

- **The external-controller mode** (v0.8 step 1): the Level 2 loop with the controller and the ECU each internal or external (`oc_l2_loop_init_modes()`). In memory both stay internal and deterministic, and the frames that stay inside the loop still reach the oracle (`oc_l2_loop_monitor()`). `open-crank-l2-run --can <iface>` runs the ECU in memory against `open-crank-mc` as another process; `open-crank-hil --external-mc` runs the board loop with `open-crank-mc` on `can0`. A run where the controller sent nothing gets no verdict. `tools/l2_vcan_check.sh` checks that two processes share one interface, and `tools/accept_vcan.sh` runs `scenarios/l2` in this mode.
- **The reference controller's anti-stall** (v0.8 step 2, `portable/machine_ctrl`):
  - when its own speed request exceeds EEC1's speed by more than `as_on_rpm` (120) with the pump commanded, the pump's limit falls at 300 %/s towards 20 %, and recovers at 20 %/s below `as_off_rpm` (40);
  - a power cap: the engine's full-load torque at its speed over the pump's torque at relief (743 Nm). It never binds on `single`, and a unit test makes it bind;
  - the pump command rises at most 50 %/s and falls at once;
  - while the lever asks for flow, the speed request is at least `work_rpm` (1000), as a crane's control raises the diesel's speed with its pumps;
  - the lowest limit (limp-home, anti-stall, the power cap) wins over the lever. FAULT stall stays as the last resort, and there is no new DTC.
- **Level 1 criteria in the Level 2 loop** (v0.8 step 3): the lever steps `scenarios/l2/lever_step_750_250`, `_750_300`, `_1000_300` and `_1500_300`, graded in one run by the ECU's criteria and by the controller's (`LV1`–`LV6`), read from its frames. Six new Level 2 observables (the pump command, the lever, their difference, the speed request, the deficit, the controller's red lamp). SR-36 (a lever step does not stall the engine) and SR-37 (the pump command never above the lever) in [docs/safety.md](docs/safety.md).
- `tools/board/hilrun.py --mc`: the board loop with `open-crank-mc` as its own process, the TSC1 period measured on the bus from `candump`, and the Tang's USB hubs in `meta.txt` (F-23).
- Nine mutations in `tools/mutation_check.sh` (194 in all) and five acceptance mutants in `tools/accept_mutants.sh`, which now also grades the Level 2 scenarios (24 killed).

### Changed

- **Every scenario with a hoist lever step changes its trace** (18 of them: `single`'s eight, `twin`'s four, `mixed`'s three, one in each conflict machine, and Level 2's `hoist_step`), because the pump command now ramps at 50 %/s. The acceptance windows that timed the pump's step moved with it. Every trace with no lever step is byte-identical to `v0.7.0`'s, `vessel` and `power` among them.
- [docs/bus-interface.md](docs/bus-interface.md) states the engine ECUs' torque reporting as a known limit (F-99): the reference ECU reports its governor's fuel share in SPN 512 and 513, the simulated one torque over the reference torque.
- **DEV-001 covers `pms_ctrl`'s three public functions** (`pms_init`, `pms_handle_frame`, `pms_step`; rule 8.7), approved by the maintainer on 2026-12-05. They were already in the baseline and the table; only the deviation's status line changes.

### Known limitations

- **F-101:** in the Level 2 loop, the reference ECU's governor and the bridge's 30-step delay go into a limit cycle at low speed under a heavy pump load (at 750 rpm above about 410 Nm), with no controller law. The Level 1 SIL is stable. The controller's work speed keeps the lever steps out of it; changing `portable/engine_ecu` was not in v0.8.

## v0.7.0: Electrical plant and power management (2026-12-05)

A ship's electrical plant, and a power management system (PMS) as the device under test. The machine `power` puts four generator sets, after the SHUREI II's four 1,155 kVA AC generators (the ClassNK register), on one main switchboard. Each set is the existing four-stroke kind of engine (`aux4s`, an Estimate). The electrical plant (`sim/elec`) is mean-value: one bus, generators coupled to it by a synchronising power, load shared by the governors' droop, breakers behind a synchronism check, reverse-power and overload protection, essential and non-essential load, a blackout when no set is connected. It sits behind the load port (`opencrank/runtime/load.h`), the contract the pump and the propeller now meet too. The PMS commands the sets with TSC1 and the switchboard with open-crank's own `OC_EP_*` messages. The reference one (`portable/pms_ctrl`) recovers from a blackout, synchronises, shares the load at 60 Hz, starts and stops a standby set on load and sheds on overload or a lost set. It passes `power`'s seven scenarios in memory, on `vcan` and on the board. On the board the bus load measured 36.9 % of 250 kbit/s ([docs/measurements/2026-12-05-power-board/](docs/measurements/2026-12-05-power-board/)). ARCHITECTURE §4.6 lists what the electrical plant forced to change in the core, and why. All six exit criteria of v0.7 are met. Every earlier machine is unchanged: every trace of `single`, `twin`, `mixed`, the two conflict machines, `vessel` and Level 2 is byte-identical to `v0.6.0`'s (D19).

- Built on open-tick v0.5.0 (unchanged).

### Added

- **Machines of up to four engines** (v0.7 step 1, #73): engines C and D answer to `engine3.*` and `engine4.*`, with their own links, addresses, DM1 and trace columns after engine B's. The engine ECU's **fallback speed** (`fallback_rpm`): without a fresh speed request an engine holds it instead of low idle. Every existing engine's is its low idle, so nothing changed for them.
- **The load port** (v0.7 step 2, `opencrank/runtime/load.h`): the contract every load of a machine meets, written in ARCHITECTURE §4.6, with what an external physics engine would still need from it *(planned)*. The pump and the propeller moved behind it, and every trace of every earlier machine is byte-identical (40 scenarios).
- **The electrical plant** (v0.7 step 2, `sim/elec`), behind the load port: one bus and up to four generators, active power only.
  - Each closed generator is coupled to the bus by a linearised synchronising and damping power, integrated by a symplectic Euler step.
  - Load is shared by the governors' droop.
  - Each breaker has a synchronism check (slip, angle; near rated frequency onto a dead bus) and a closing time.
  - Reverse power trips after a delay; a pole slip (beyond 90°, the model's limit) opens the breaker at once.
  - Overload is reported; the load follows the frequency and its non-essential part can be shed.
- **The machine `power`**: four generator sets of the SHUREI II on the switchboard `msb`. New profiles: the engine `aux4s` (the `d936la6` scaled to a 1,155 kVA generator, an Estimate) and the switchboard `msb` (new kind `switchboard`). The machine kind gains an optional `elec`, its `pump` became optional, and `operator_period_ms` may be 0 (no panel). Its device under test is the PMS (step 4); the scenario sets the load and may drive the breakers by hand (`elec.gen1.close` … `elec.gen4.close`) and the load (`elec.essential_kw`, `elec.nonessential_kw`, `elec.shed`). Trace columns: `bus_hz`, `load_kw`, `blackout`, `overload`, `shed`, and `genN.kw`, `genN.breaker`, `genN.event`.
- `tests/test_elec.c`, and 20 mutations.
- **The switchboard on the bus** (v0.7 step 3): open-crank's power management interface, `OC_EP_*` (`opencrank/oc_ep_msgs.h`, in `portable/j1939`), not J1939's: no public source read gives the generator-set PGNs' resolutions.
  - `OC_EP_BREAKER` (PGN `0xFF40`), from the PMS when it has an order: close or open each breaker, shed or restore the non-essential load, with a counter and the checksum of TSC1's SPN 4207.
  - `OC_EP_STATUS` (`0xFF41`, every 100 ms): the bus frequency, each breaker's state and last event, blackout, shed, overload and the load.
  - `OC_EP_GEN` (`0xFF42`, every 100 ms per generator, one step apart): each set's power, its slip and phase angle against the bus, and whether a close would be accepted now.
  - In `docs/bus-interface.md`, with the bus load counted (34.1–40.5 % with TSC1 to each set every 20 ms), and in the DBC, with vectors and seven new DBC mutations.
  - The switchboard in the bench (`sim/runtime/src/switchboard.c`), at `0x50`, refuses an order with a wrong checksum or a repeated counter, acts on each order once, and sends through its own link (`fault.link.switchboard.*`, `fault.switchboard_tx_lost`).
  - The switchboard profile `msb` gains a section `bus` (address, periods), and the machine kind an optional `switchboard`.
- **The overload trip** (v0.7 step 3): a load above `overload_pct` of the closed sets' rated kW for `overload_ms` opens the most loaded set's breaker (event `OVERLOAD`). The settings are Estimates: 102 % and 10 s. The design's example, 110 %, could never be reached: an `aux4s` at full fuel gives at most about 104 % of its generator's rating, and a larger load pulls the frequency down and the load with it.
- `tests/test_oc_ep_msgs.c`, `tests/test_switchboard.c`, the overload trip in `tests/test_elec.c`, and 15 mutations.
- **The reference PMS** (v0.7 step 4, `portable/pms_ctrl`), the device under test of `power` in memory (`OcLoopDut`) and on `vcan` (`open-crank-mc --pms`).
  - Blackout recovery: it sheds the non-essential load, starts two sets, closes the first one up to speed onto the dead bus and synchronises the other.
  - Synchronising: each set's slip aimed at bringing its phase angle into a window inside the switchboard's, and the close ordered only within it.
  - Frequency and load sharing: one trim back to 60 Hz and each set's own share to the mean.
  - Load demand: a standby set started above 85 % of the online rating for 5 s, one stopped below 70 % of the rating without it for 20 s, after unloading.
  - Shedding: on a set lost, a blackout or 2 s of overload; restored by the PMS only when it ordered the shed.
  - Faults, in its DM1 (amber, SPN 520240 + alarm, FMI 31): the switchboard's status lost (it then holds every request and sends no order), a set not under its TSC1, a set's EEC1 lost, a set failed.
  - Its settings are Choices and Estimates in `docs/parameters.md`; no source read gives a PMS's numbers.
- **Start and stop orders on the bus** (v0.7 step 4): `OC_EP_BREAKER`'s byte 2, one two-bit order per set (`00` stop, `01` start, `11` no order), in the codec, the DBC and its vectors, and one more DBC mutation. Each set's local panel in the switchboard carries them out: a start order holds the start signal until the engine runs or its ECU's cranking limit passes; a stop order takes its key off.
- **Seven scenarios in `scenarios/power/`** (blackout recovery, load-step sharing, standby start on load, set lost, close refused, switchboard status lost, TSC1 lost), in memory and on `vcan`, and **SR-26 to SR-35** in `docs/safety.md`.
- **The oracle reads the switchboard** on `power`: a table of fifteen observables of its own (`oc_accept_init_power()`; open-tick allows sixteen per table), fed with the switchboard's frames as well as the PMS's, in memory and on `vcan` (`docs/acceptance.md`).
- **The PMS's columns in the trace** of a machine with a switchboard: `pms_alarm`, `pms_trim_rpm`, `pms_shed`, and each set's `setN.state` and `setN.request_rpm`. `power` is in CI's `traces` job and in `OC_MULTI_MACHINES`.
- `tests/test_pms_ctrl.c`, the panels in `tests/test_switchboard.c`, the power table in `tests/test_accept.c`, and 22 mutations (185 in all).
- **The reference PMS on the board** (v0.7 step 5): `oc-stm32g4-pms` (`platforms/stm32g4/pms/main.c`, `flash.sh pms`). Its frames wait in a queue of its own, because `pms_step` returns up to four frames and the FDCAN has three transmit buffers. It counts the queue's deepest point, frames dropped and received frames lost. `tools/board/bench.sh --machine power` runs `scenarios/power/` against it, reads those counters and measures each scenario's bus load. On 2026-12-05: BENCH OK, seven of seven PASS, 62 of 62 criteria, 0 late steps; 666.5 frames/s, **36.9 % of 250 kbit/s** with every set running, inside the 34.1–40.5 % counted in `docs/bus-interface.md`; worst observed `pms_step` 86.4 µs ([measurements](docs/measurements/2026-12-05-power-board/README.md)).
- `tools/board/busload.py`: the bus load of a `candump -L` log, each frame counted bit by bit (CRC, stuff bits, tail), with the mean, the largest one-second load and the frames per identifier.

### Changed

- **`power`'s traces changed** (v0.7 step 4, `behaviour-change`): the PMS now runs on it, and its trace has the PMS's columns. Every other machine's trace is byte-identical.
- **The in-memory loop always runs a device under test:** the machine controller, the propulsion controller or the PMS, chosen by the machine. `power`'s run without one is gone, and so is its test.
- **The vcan job is six jobs** instead of four: `power`'s seven scenarios add about 700 s of real time.
- `open-crank-run --help` names the PMS as `power`'s device under test.
- **CI is faster; it checks the same things.**
  - **The vcan job is four jobs**, each with its own `vcan0`. `tools/accept_vcan.sh` takes `OC_ACCEPT_SHARD=<i>/<n>` and deals the scenarios to the shards by length, longest first. The suite runs in real time, about 1220 s of scenarios, so each shard gets about 300 s.
  - **The mutation job is four jobs**, and `tools/mutation_check.sh` takes `OC_MUTATION_SHARD=<i>/<n>`.
  - **`tools/mutation_check.sh` runs `ctest` once per mutation, in parallel.** Before, it ran in serial, then again to name the tests that failed. Locally, the 124 mutations take 109 s instead of 496 s, and the output is the same line for line.
  - The host and sanitizer jobs run `ctest -j`.
- **`tools/mutation_check.sh` requires each pattern to match exactly once** in its file, and reports one that matches more often as `AMBIGUOUS`. The pattern of "plant: combustion torque on a stationary shaft" matched twice in `plant.c`. It now includes the next line, and the mutation is the same as before.
- **The tests that killed a mutation now include those that crashed** (a segfault, a timeout), not only those reported as `Failed`. Tests that did not run because their fixture failed are still left out.

### Fixed

- **`open-crank-sil` and `open-crank-accept` dropped frames** when the bench sent more than eight in one step: their buffer was `tx[8]`. On `twin` the operator frame was lost at each whole second, when the engines' ET1, EFL/P1 and DM1 fall in the same step; `power` sends up to 17. The buffer is now `OC_BENCH_TX_MAX` (32), the bench's own limit.

## v0.6.0: A marine two-stroke, and the plant interface (2026-12-04)

A second, radically different engine, and the plant interface extracted from what both engines share. `s50me` is modelled on the main engine of the RO-RO ship SHUREI II, a Mitsui-MAN B&W 9S50ME-C, from the ClassNK register and MAN's public project-guide sections; it reverses, starts on air from a receiver, has auxiliary blowers and drives a fixed-pitch propeller. Its ME-style engine control system takes open-crank's own `OC_ME_*` messages, not J1939, and holds the last order with an alarm when the orders stop. The device under test is the bridge's remote control: the reference propulsion controller passes the machine `vessel`'s criteria in memory, on `vcan` and on the board ([docs/measurements/2026-12-04-vessel-board/](docs/measurements/2026-12-04-vessel-board/)). The bench now runs any engine through `opencrank/runtime/engine.h`, and ARCHITECTURE lists what the second plant forced to change in the core, and why. All four exit criteria of v0.6 are met. Every earlier machine is unchanged: every trace of `single`, `twin`, `mixed`, the two conflict machines and Level 2 is byte-identical to `v0.5.0`'s (D19).

- Built on open-tick v0.5.0 (unchanged).


### Added

- **The two-stroke plant and the propeller** (v0.6 step 1): the engine `s50me`, modelled on the main engine of the RO-RO ship SHUREI II (RKK Line, IMO 9801990), a Mitsui-MAN B&W 9S50ME-C: 9 cylinders, 500 × 2,000 mm, 13,470 kW at 127 rpm, from the ClassNK Register of Ships. Not calibrated against that engine.
  - `sim/plants/s50me` (`two_stroke.h`), built beside the four-stroke plant on purpose: signed speed (the engine reverses), fuel acting only in the direction the engine turns, losses that never turn the shaft through zero, air start from a 30 bar receiver that each start draws down and a compressor refills, auxiliary blowers in the air path, and lube oil from the pumps rather than the engine's speed.
  - `sim/loads/propeller` (`propeller.h`): a fixed-pitch propeller on the propeller law (torque as the square of speed, reversing with the shaft), the rated point on the heavy curve and the light curve lighter by the light running margin, a heavy-running factor and an emergence fraction. No ship speed.
  - The profiles `s50me` (kind `two_stroke_engine`) and `fpp` (kind `propeller`), new kinds in `profiles/schema.yml`, and their tables in `docs/parameters.md`; a new provenance label, **Published**, for a figure read as printed in a cited public document.
  - `tests/test_two_stroke.c`, `tests/test_propeller.c`, and eight mutations (100 in all). Every earlier machine's traces are byte-identical.
- **The two-stroke engine's control system and its interface** (v0.6 step 2):
  - `sim/engine_ecs` (`engine_ecs.h`), the ME-style counterpart of the engine ECU: a signed speed order (0 stops, a non-zero order from stop starts, the opposite sign reverses through stop), starting on air with the blowers, a PI governor with a load programme that never holds the barred range, the blowers at low load, overspeed and low lube-oil shutdowns latched until stopped and reset, a slowdown on hot jacket water, and **held orders with an alarm when the remote control's orders stop**; local control can take over. Its calibration is the `ecs` section of `profiles/engines/s50me.yml`.
  - Safety requirements **SR-15 to SR-20** in `docs/safety.md`, for the simulated engine control system, each traced to its tests (`tools/check_requirements.py`: 20 requirements).
  - open-crank's own two-stroke messages (not J1939, not MAN's): **OC_ME_TELEGRAPH** (the remote control's signed order, with a counter and checksum), **OC_ME_STATUS** (the engine's state and alarms) and **OC_ME_BRIDGE** (the bridge lever), in `portable/j1939` (`opencrank/oc_me_msgs.h`), `docs/bus-interface.md` and `open-crank.dbc`, with their vectors and three more DBC mutations (seventeen in all).
  - `tests/test_engine_ecs.c` (in a closed loop with the plant and the propeller), `tests/test_oc_me_msgs.c`, and twelve mutations (112 in all).
- **The reference propulsion controller** (v0.6 step 3): `portable/propulsion_ctrl` (`opencrank/propulsion_ctrl.h`, `PC_DEFAULT_PARAMS`), the bridge's remote control for `s50me`. It follows the bridge lever (OC_ME_BRIDGE) and sends OC_ME_TELEGRAPH every 100 ms with its counter and checksum; STANDBY after any start until the lever is at stop; after an engine shutdown, stop until the lever is at stop and the reset pressed; a lost engine status or lever is a fault it reports but **does not cut propulsion**; its own DM1 (SPN 520224 + the fault). Requirements **SR-21 to SR-25** in `docs/safety.md`; `tests/test_propulsion_ctrl.c` (with a closed loop through the real frames with the engine control system and the plant) and seven mutations; OC_ME_TELEGRAPH's period checked against the DBC, with a DBC mutation. The firmware `oc-stm32g4-propulsion` is built in CI and passes on the board (step 6, below).
- **The machine `vessel`** (v0.6 step 4): one `s50me` on the propeller `fpp`, with its engine control system; the device under test is the bridge's remote control.
  - `profiles/machines/vessel.yml` (a new profile kind, `vessel`), `sim/runtime/src/vessel.c`; the bench hands a vessel's frames and steps to it (`OcBenchConfig.vessel`), sends OC_ME_STATUS through the engine link and OC_ME_BRIDGE directly, and refuses a corrupted OC_ME_TELEGRAPH (SR-19 on the bus).
  - `--machine vessel` in every Level 1 runner; the reference propulsion controller in the in-memory loop, and `open-crank-mc --propulsion` on `vcan`; the vessel's own trace columns; `open-crank-l2-run` refuses it (Level 1 only).
  - Scenario signals: `lever_rpm`, `bridge_reset`, `local_control`, `local_order_rpm`, `local_reset`, `prop.heavy_factor`, `prop.emergence`, `fault.lube_oil_pumps`, `fault.coolant_c`, `fault.start_air_lost`.
  - Nine scenarios in `scenarios/vessel/` with criteria on what the device under test sends: three new observables, `me_order_rpm`, `me_intact`, `me_reset` ([docs/acceptance.md](docs/acceptance.md), "The vessel").
  - CTest runs them in memory and twice for determinism; `tools/accept_vcan.sh` on `vcan`; CI's `traces` job now also compares every machine's scenarios (`MACHINE=` in `tools/compare_traces.sh`); `tools/check_requirements.py` reads every machine's criteria (164 criteria cite a requirement).
  - `tests/test_vessel.c` and five mutations; OC_ME_STATUS's and OC_ME_BRIDGE's periods checked against the DBC.
- **The plant interface** (v0.6 step 5): what the bench needs from any engine, extracted from the code that ran `d936la6` and `s50me` side by side, in `opencrank/runtime/engine.h` (`OcEngine`; ARCHITECTURE §4.6).
  - An engine takes orders (`oc_engine_rx()`), hears network management (`oc_engine_hear()`), decides (`oc_engine_control()`), gives its speed to the machine's loads (`oc_engine_rpm()`), moves (`oc_engine_physics()`) and sends its frames (`oc_engine_transmit()`). Two kinds: the four-stroke with its J1939 ECU (`d936la6`, `d9508a7`) and the two-stroke with its control system (`s50me`), dispatched by a tag and a union (ARCHITECTURE D20).
  - The four-stroke's TSC1 checks, frames, DM1 and J1939-81 claim moved unchanged from `bench.c` to `sim/runtime/src/engine_four_stroke.c`; `vessel.c` became `engine_two_stroke.c`; `bench.c` keeps the machine: links, loads, panels and time. `OcBench.vessel` is gone: the vessel's engine is `engine[0]`.
  - Every trace, frame log, report and verdict file of every machine and of Level 2 is byte-identical to `main` (33 Level 1 scenarios and 7 Level 2 traces compared).
  - `fault.overrun_torque_nm` now drives engine A on any machine, the vessel's included (no scenario of the vessel sets it).
  - ARCHITECTURE has the list of what the second plant forced to change in the core, and why (v0.6's exit criterion 2).
- The SHUREI II's propeller and the engine's Mark are not in any public source: the propeller is an Estimate (fixed pitch, matched to the engine's rated point), and no Mark is given.
- The engine's ID is `s50me`, not `9s50me` as ROADMAP and README said: a profile's name cannot start with a digit.
- **`mixed` on the board** ([docs/measurements/2026-12-03-mixed-board/](docs/measurements/2026-12-03-mixed-board/)): the claiming controller `oc-stm32g4-demo-claim` on a NUCLEO-G431KB passed the three scenarios of `mixed`, 26 of 26 criteria, with 0 late steps. "SIL only" for `mixed` means no Level 2, and ROADMAP and `docs/acceptance.md` now say so.
- **`vessel` on the board** (v0.6 step 6, [docs/measurements/2026-12-04-vessel-board/](docs/measurements/2026-12-04-vessel-board/)): the reference propulsion controller `oc-stm32g4-propulsion` on a NUCLEO-G431KB passed the nine scenarios of `vessel`, 42 of 42 criteria, with 0 late steps (v0.6's exit criterion 4); `single` with the reference controller stayed BENCH OK. `tools/board/bench.sh --machine vessel` programs the propulsion firmware, waits for its OC_ME_TELEGRAPH after each reset and reads its `pc_step_cycles_max`; `flash.sh propulsion`.

## v0.5.0: Two engines on one machine (2026-12-03)

Two engines on one machine. The machines are profiles: open-tick v0.5's YAML compiled to C, with the provenance of every number checked. `twin` (two `d936la6`) and `mixed` (a `d936la6` and a D9508 A7-class V8, SIL only) run two engines on one J1939 segment. The engines and the reference controller find each other by J1939-81 address claiming: the controller follows its engine by NAME, never commands the wrong one, and goes silent if it loses its own address. All four exit criteria of v0.5 are met. The reference controller with claiming passes `twin`'s criteria on the board, and so do the conflict scenarios ([docs/measurements/2026-12-03-claim-board/](docs/measurements/2026-12-03-claim-board/)). The machine `single` is unchanged: every Level 1 and Level 2 trace is byte-identical to v0.4.0.

- Built on open-tick v0.5.0 (profiles).

### Changed

- **The machine is a set of profiles** (open-tick v0.5, `v0.5.0`): the engine [`d936la6`](profiles/engines/d936la6.yml), the pump [`hoist`](profiles/loads/hoist.yml) and the machine [`single`](profiles/machines/single.yml), against [`profiles/schema.yml`](profiles/schema.yml).
  - They are compiled to C at build time. The hand-written `d936la6.c`, `d936la6_ecu.c`, `d936la6_l2.c` and the pump's and bench's initialisers are gone.
  - Every trace, acceptance report, verdict file and frame log, at Level 1 and Level 2, is byte-identical to before.
  - The Level 2 fidelity file is generated, and a test checks it against `sim/l2/fidelity.csv`.
- **`OC_BENCH_D936LA6` is now `OC_BENCH_SINGLE`**, the machine's name.
- **`docs/parameters.md`'s tables for the plant, the ECU, Level 2, the pump, the bench and the fidelity file are generated** from the profiles (one row per value), and the test `parameters_doc` fails while they differ. The `full_load_brake` curve keeps its points' provenance: Inherited up to 1900 rpm, an Estimate at 2100 rpm.
- **The build needs the profile compiler's Python:** run `external/open-tick/tools/profile/install.sh` first (README; `tools/board/setup.sh` checks and installs it).
- **ROADMAP v0.5** gets the two demonstration machines (`twin`, `mixed`) and four exit criteria.

### Added

- **J1939-81 codec** (`portable/j1939`, `opencrank/j1939_81.h`): the 64-bit NAME, Address Claimed, Cannot Claim, the Request for Address Claimed, and the arbitration rule (the lower NAME wins), with `tests/test_j1939_81.c` and seven mutations. Nothing claims an address yet.
- **Two engines on one machine** (`--machine`, default `single`):
  - the bench runs one or two engines, each with its own plant, ECU, link, DM1 and J1939-81 claim;
  - the engine `d9508a7` (a D9508 A7-class V8, from Liebherr's published figures and estimates, SIL only);
  - the machines `twin`, `mixed`, `twin_conflict_a_wins` and `twin_conflict_b_wins` as profiles;
  - engine B's signals (`engine2.key_on`, `engine2.start`, `engine2.fault.*`, `fault.link.engine2.*`) and trace columns (`engine2.*`);
  - scenarios in `scenarios/<machine>/`.

  The simulated engines claim their addresses at key-on: they wait 250 ms (the maintainer's decision, the conservative reading), the lower NAME wins, the loser sends Cannot Claim and stays silent, and they answer a Request. `single` claims nothing and is byte-identical to before.
- **The reference controller claims its address** (J1939-81, `McParams.address_claiming`) on the two-engine machines:
  - it claims `0x27` at its first step and waits 250 ms;
  - it follows its engine by NAME (`MC_ENGINE_NAME_DEFAULT`, engine A's);
  - without one, it sends no TSC1 and goes to FAULT in RUN (`ENGINE_ADDRESS_LOST`, SPN 520199);
  - it answers a Request, and after losing `0x27` to a lower NAME it sends Cannot Claim and goes silent (`OWN_ADDRESS_LOST`).

  `MC_DEFAULT_PARAMS` keeps it off, so `single` and Level 2 are byte-identical to before (the maintainer's decision). With it: `oc_loop_mc_params()`, `open-crank-mc --claim`, the firmware `oc-stm32g4-demo-claim` and `tools/board/bench.sh --machine <machine>`. Also new:
  - the machine `twin_conflict_b_wins`;
  - the scenarios `twin/mc_address_lost` and `twin_conflict_b_wins/engine_b_takes_address`;
  - the bench signal `test.mc_address_claim`;
  - the trace column `mc_engine_sa`;
  - `tests/test_mc_claim.c` and nine mutations (92 in all).

  On the two-engine machines the controller's first TSC1, pump command and DM1 now come 250 ms after its first step.
- **The oracle's `--engine`** (TSC1 to which engine counts) and a new observable, **`tsc1_dest`**, in `open-crank-accept` and `open-crank-accept-loop`. **`open-crank-l2-run --machine`** refuses a machine whose engine has no Level 2 section, and one with two engines.
- **Tests:** `tests/test_two_engines.c` (claims, and engine B idling while engine A fails), acceptance and determinism tests for every machine's scenarios, and six mutations of the claiming rules (83 in all).
- **The DBC** gets `AddressClaimed` (from the engine), `AddressClaimed_MC` and `RequestAddressClaimed_MC`, with their vectors and three more DBC mutations (fourteen in all).
- **`docs/bus-interface.md`, "Address claiming"**: the NAME's layout, the messages, the 250 ms rule and the field values open-crank will use, each with its public source (the Linux kernel's J1939 stack, AgIsoStack++). What no public source settles is marked unverified: whether addresses 0-127 may transmit at once, the controller's function code, the vehicle system and an unassigned manufacturer code.

## v0.4.0: Level 2, your firmware as the engine ECU (2026-11-28)

Level 2 is here: the device under test can be the engine's own ECU. It reads a 60−2 crank and a cam generated by open-tick's Tang Nano 20K bridge from the plant's angle, and drives six injectors whose pulses the bridge captures and the plant burns, cylinder by cylinder. The reference engine ECU (`portable/engine_ecu`, `oc-stm32g4-ecu` on a NUCLEO-G431KB) synchronises and holds a requested speed against the plant in a closed loop on the board, and a jitter budget is stated and measured in every run: v0.4's two exit criteria. Level 1 is unchanged: the fifteen scenarios' traces are byte-identical to v0.3.3.
- On the reference bench (2026-11-28, [docs/measurements/2026-11-28-hil/](docs/measurements/2026-11-28-hil/)): every scenario of `scenarios/l2` the board can play passed every criterion, 29 of 29; start of injection within 0.0264° at p99 and 0.0301° at most, against 0.1° and 0.5°.
- Built on open-tick v0.4.0 (the bridge, the hard driver, the fidelity contract).

### Known limitations

- **No analog sensors yet:** analog 1 and 2 are wired but unmeasured, 3 and 4 not wired; the ECU reads no coolant or oil (ET1, EFL/P1 are not sent).
- **A hard run at 1 ms steps is `degraded` now and then** (2 of 8 runs on the reference bench, 3 underruns each, every criterion still passed): a sender that wakes about 1 ms late costs a few steps at H = 16. `tools/board/hilrun.py` retries such a run once.
- **The Tang's BL616 resets its USB about every 15 minutes of running** on the reference bench; a hard run under way then ends `aborted` (`abort=io`). The cause is not known.
- **The DUT-to-plant delay is about 30 ms**, not the 17 ms first assumed: the plant applies an injection about 30 ms after it happened. Mean-speed control is faithful within it; per-cylinder dynamics are not.
- **The NUCLEO runs on its HSI** (−0.27 %): it reads speeds 0.27 % high, so the plant holds 0.27 % low, and widths come out 0.26 % long.
- `crank_tooth_lost` runs in memory only: the bridge has no fault that removes a tooth.

### Added

- **Level 2 on the board, in a closed loop** (`open-crank-hil`, `tools/board/hilrun.py`; v0.4 step 7): the Level 2 loop's machine side with an external ECU (`oc_l2_loop_init_external()`), one step per 1 ms through open-tick's hard loop: the plant's speed to the bridge every step, the bridge's captures into the plant by their own tick, TSC1 and the controller's DM1 out on the CAN interface at their step (bridge clock), the ECU's EEC1 back. The scenarios' own criteria on the same observables; `--fidelity` checks `sim/l2/fidelity.csv` (`side=machine`: crank 2400 Hz, cam 20 Hz, captures 20 a second within 40 ms) against the bridge's before it is opened; the trace, the frame log, the verdicts, the jitter budget and open-tick's hard-run budget. `hilrun.py` programs the ECU, loads the bridge fresh, resets the NUCLEO and keeps its USART2 rows for every scenario. `tests/test_l2_loop.c` covers the external mode.

- **The reference engine ECU on the board** (`platforms/stm32g4/ecu/`, firmware `oc-stm32g4-ecu`, `tools/board/flash.sh ecu`; v0.4 step 6): `portable/engine_ecu` on the NUCLEO-G431KB. TIM2 captures the crank and cam (32 bits, 170 MHz) and its interrupt is the wheel's context; each injection is a one-pulse timer (TIM1 CH1–3, TIM3 CH1–2, TIM4 CH1) armed one tooth ahead and started in hardware by the next crank edge through `tim2_trgo` → `tim_itr1`, so no injector edge is set by software. The governor, TSC1 and EEC1 every 10 ms, the IWDG, and a CSV row on USART2 every 100 ms with the worst cycles of the tooth interrupt and of `ecu_step()`. A test build, `oc-stm32g4-ecu-fixedfuel`, fixes the width at 20 % fuel (520 µs) for checks at a constant speed; CI fails if another firmware has it. CI also gives the worst-case stack of the ECU's interrupt handler (`tools/stack_budget.py --roots`).
- **Its check on the board, without a plant** (`tools/board/ecucheck.py`, `open-crank-ecu-check`): the Tang Nano 20K's bridge turns the Level 2 wheel at constant speeds through open-tick's hard loop; every injection's start angle comes from the bridge's own accumulator. Criteria: injections per channel, the start within 0.5° of TDC − 10° with p99 ≤ 0.1°, widths of 520 µs × 1.0027 ± 1 µs, no capture lost, sync FULL on the ECU's USART2, and EEC1 every 10 ms with the speed the HSI reads. It writes a jitter budget per speed in the format of `open-crank-l2-run --jitter`. On the reference bench (2026-11-28), at 200, 750, 1500 and 2400 rpm for 30 s each: every check ok; start of injection p99 0.003–0.007°, max 0.008° (budget 0.1° and 0.5°), a constant 0.26 µs late; widths 521.35 µs for 520 (the HSI's 0.26 %); 0 captures lost; worst tooth interrupt 21.0 µs and `ecu_step()` 32.5 µs (Debug); `TIM2_IRQHandler`'s stack 232 bytes (CI). Evidence in `docs/measurements/2026-11-28-ecu-board/`.
- **The Level 2 harness as diagrams** (`platforms/stm32g4/wiring-l2.yml`, `wiring-l2-analog.yml`, drawn by WireViz into `.gv` and `.svg`, shown in `WIRING-L2.md`): the digital lines and ground, and the analog channels (1 and 2 wired on the maintainer's bench but not yet checked, 3 and 4 planned). `tools/wireviz.sh` installs WireViz 0.4.1 pinned by SHA-256 into `~/.cache` and regenerates them; `--check` (CI job `wiring`) compares each `.gv` byte for byte, each `.svg` by content (Graphviz comes from the system and its output depends on fonts), and every signal against `WIRING-L2.md` and open-tick's `.cst` (`tools/check_wiring.py`).
- **The Level 2 loop in memory** (`sim/l2/l2_loop.h`, `open-crank-l2-run`; v0.4 step 5): the Level 2 plant, the hoist pump and the reference machine controller against the reference engine ECU's logic, through a model of the bridge's crank and cam edges (each at its gateware tick, in the ECU's timer with the HSI's −2658 ppm) and of its injector captures (30 steps late: the delay the board's captures had; first modelled as 17). Level 2 observables for the oracle (`sim/l2/l2_accept.h`), given as in-memory observation frames; seven scenarios in `scenarios/l2/` with the exit criteria of v0.4 (no misplaced injection, first injection within 3.5 revolutions, ±0.5 % speed holds, the load step's dip within 1207 rpm, its overshoot within 1865 rpm); a jitter budget per run (`--jitter`): start of injection p99 0.02°, max 0.03°, widths 0.27 % long. New signal `fault.crank_teeth_lost` (the Level 1 bench ignores it). `tests/test_l2_loop.c`; 10 mutations (70 in all); CI `traces` also compares `scenarios/l2/` (`RUNNER=open-crank-l2-run tools/compare_traces.sh`).
- **The reference engine ECU's logic** (`portable/engine_ecu/`, `opencrank/ecu.h`; v0.4 step 4), for the board and the in-memory Level 2 loop: the wheel (in the capture interrupt: the 60−2 gap, 58 teeth between gaps, the cam's phase, speed over 120°, which injector to arm one tooth ahead, with its delay and width; FULL sync within three revolutions of the first edge from any angle) and the governor (in the main loop: Level 1's PI in `float`, TSC1 with checksum and counter checks, start fuel, overspeed latched until stop, EEC1). On the board in `oc-stm32g4-ecu` (above). `tests/test_ecu.c` (a 60−2 wheel model across the timer's wrap); 20 mutations (60 in all); MISRA: DEV-001 now covers the ECU's nine public functions (approved by the maintainer), no other new finding; its stack in the STM32G4 README. `docs/porting.md` says which function runs in which context.
- **The Level 2 plant** (`sim/l2/`, v0.4 step 3), in memory: the `d936la6` plant stepped every 1 ms, with the crank angle of open-tick's bridge (the same 48-bit accumulator and quantised increment, so the angles are equal tick for tick) and fuel from captured injector pulses. A linear injector model (200 µs dead time, 1.6 ms more for full fuel); each cylinder fuelled by its last injection inside its window (−40° … +20° of its compression TDC, on its own channel); a window closed without one is a misfire; misplaced injections burn nothing. Late captures are placed by their own tick, from a 256-step history. `oc_l2_bridge_config()` gives the bridge the wheel: 60−2, TDC 1 at tooth 10, cam 90°–120°. Not used by any runner yet. `test_plant_l2`; 8 mutations (40 in all). Parameters in `docs/parameters.md`.
- **The harness check counts every capture and measures the crank's tooth period.** `tools/board/wirecheck.py --inj-hz N` asks `oc-stm32g4-wirecheck`, over its virtual COM port, for a counted series of injector bursts once the bridge is running; each channel must capture exactly that many pulses. The NUCLEO also sums the crank's tooth periods (TIM2, 170 MHz, the gap excluded), and the crank line gives their mean, standard deviation and spread. `--out DIR` keeps the raw lines. The firmware no longer sends bursts on its own: the script asks for them.

### Changed

- open-tick submodule: `v0.3.1` to `v0.4.0` (the Tang Nano 20K bridge, the hard driver and the fidelity contract; in v0.4.0 also the hard loop's 1.2 ms margin, its first exchange after the start, the DUT-to-plant delay as it is, and the cause of an abort). The fifteen Level 1 scenarios' traces are byte-identical to `v0.3.3` (CI `traces`).
- **The Level 2 loop's DUT-to-plant delay, 17 → 30 steps,** and the plant judges a cylinder's window 40 steps after it (was 20), as measured on the board (29–30 ms; open-tick's bound 31.2 ms). Every `scenarios/l2` trace changed (label `behaviour-change`); `hoist_step`'s dip and overshoot limits follow the loop's new numbers plus 20 % (1207 and 1865 rpm), and its C3 leaves out the release, where the governor's fuel cut is not a misfire.

## v0.3.3: the controller's DM1, and the Level 2 harness (2026-11-28)

The last release before Level 2: the reference controller reports its own faults as DM1 (SR-14), the board bench measures `mc_step`, and the wiring to the Tang Nano 20K is decided and checked wire by wire on the board. open-crank still pins open-tick v0.3.1; Level 2's plant and ECU firmware come in v0.4.
- #43 and #44 ran BENCH OK on the board (fifteen scenarios); the harness check passed on all eight wired lines at 1500, 3000 and 6000 rpm (2026-11-27).

### Known limitations

- **The four analog channels are not wired yet**, and the harness check does not cover them.
- **The board bench writes no frame log** (`tools/board/bench.sh --frames` *(planned)*).
- **The NUCLEO-G431KB runs on its HSI**, about −0.27 % against the host: the harness check reads 1503 rpm for 1500, and pulse widths 0.3 % long.

### Added

- **The Level 2 harness check** (`tools/board/wirecheck.py`, firmware `oc-stm32g4-wirecheck`; v0.4): wire by wire, between the Tang Nano 20K and the NUCLEO-G431KB. The NUCLEO counts the crank's teeth, gaps and speed and the cam's edges, and sends injector k pulses of k × 100 µs; open-tick's `otk-hard-probe wires` turns the crank and captures them. A crossed wire is named by the width it carries. `tools/board/flash.sh wirecheck` programs it.
- **The Level 2 wiring, Tang Nano 20K ↔ NUCLEO-G431KB** ([platforms/stm32g4/WIRING-L2.md](platforms/stm32g4/WIRING-L2.md); v0.4): one row per signal (crank and cam to TIM2, six injectors from TIM1/TIM3/TIM4, four analog inputs through a Sallen-Key filter), the Tang header positions, the pins left unused and why, the filter, and the checks on levels, ground and power-up order. Checked against UM2397 and the CubeMX pin database. The analog channels are planned.
- **The controller's own DM1** (PGN 65226, `0x18FECA27`, every 1000 ms from its first step): in FAULT, the red stop lamp and one DTC, SPN 520192 + the `McFault` number, FMI 31, occurrence count 1; outside FAULT, no lamp and no DTC. It is always one frame ([docs/bus-interface.md](docs/bus-interface.md)).
  - Requirement **SR-14** in [docs/safety.md](docs/safety.md): in FAULT, the controller reports its fault as DM1 within 1.1 s. Criteria F1 in the nine scenarios that end in FAULT, F2 in the five with a fault reset; observables `dm1_red_stop` and `dm1_spn` (held 3000 ms).
  - Three new broken controllers in `tools/accept_mutants.sh` (18 killed, 1 accepted survivor).
  - `DM1_MC` in `open-crank.dbc`, checked against the controller's own frames; two more DBC mutations in `tools/check_dbc.sh` (nine).

- **`tools/board/bench.sh` measures `mc_step` on the board:** after each scenario it reads the demo's `mc_step_cycles_max` with OpenOCD, without halting the core, into `<scenario>.mc_step.txt`; `report.md` has a column and the worst observed `mc_step`. It is a measurement, not a criterion of BENCH OK.
  - The execution times in the board README are now those of the CMake build (Debug, `-O0`), fifteen scenarios: worst observed 4200 cycles (24.7 µs, 0.25 % of the period), in `engine_dtc_amber`. v0.2's figures (CubeIDE build, six scenarios) stay as history.

### Changed

- **`portable/`:** `j1939_encode_dm1()` moved from `sim/engine_ecu` (`j1939_diag_tx.h`) to `portable/j1939` (`j1939_diag.h`). The BAM sender stays in `sim/`: the controller's DM1 never needs it.
- **`mc_step()` returns up to three frames** (TSC1, OC_PUMP_CMD and, once a second, DM1). Every platform in the repository already passes a buffer of four; [docs/porting.md](docs/porting.md) asks for a `cap` of at least 3.
- Worst-case stack of `mc_step`: 76 to 132 bytes (Cortex-M4F MinSizeRel, Arm GNU Toolchain 14.2.rel1; budget 1024 bytes).
- The traces of the fifteen scenarios are byte-identical to v0.3.2: the simulated machine does not read the controller's DM1. Frame logs and verdict files change (new frames, new criteria).

## v0.3.2: Frame logs and the bus dictionary (2026-11-26)

Every run can now write its CAN frames to a file, each with two times, and the bus contract is a DBC that CI checks against the encoders. open-rig v0.3 reads both. Nothing changes for a controller:
- the fifteen scenarios' traces, verdicts and reports are byte-identical to v0.3.1;
- the firmware's sources (`portable/`, `platforms/stm32g4/`, `cmake/`) are unchanged since v0.3.1, so v0.3.1's board evidence (BENCH OK, watchdog PASS) still applies. There is no new board run.

### Known limitations

- **The board bench writes no frame log** (`tools/board/bench.sh --frames` *(planned)*). Frame logs come from the in-memory runners and from SocketCAN.
- **On a paced run, `t_bus_s` is about one step before `t_s`** for machine frames: the loop computes each step at its start ([docs/acceptance.md](docs/acceptance.md), "Frame logs"). It is a property of the paced loop, not a transport delay.
- **`open-crank.dbc` is checked against the encoders with cantools only** (45.2.0). open-rig's CI also decodes it; other CAN tools have not been tried.

### Added

- **`--frames <file>`** in `open-crank-accept`, `open-crank-accept-loop` and `open-crank-sil`: every frame of the run in open-tick's frame log format (v0.3.1). Each frame has its logical time (`t_s`, the step) and its bus time (`t_bus_s`), its direction, its link and what the link did to it ([docs/acceptance.md](docs/acceptance.md), "Frame logs").
  - In memory (`accept-loop`), both times are simulated (`bus_clock=sim`) and two runs give the same file (`accept_frames_deterministic`).
  - Over SocketCAN, `t_bus_s` is the kernel's timestamp of the received frame, or of the socket's own copy of a sent one (`bus_clock=kernel`). On `vcan`, a machine frame is on the bus about one step before its `t_s`: the paced loop computes each step at its start. This is documented.
- **`open-crank.dbc`**: the bus contract ([docs/bus-interface.md](docs/bus-interface.md)) in machine-readable form, J1939 (`ProtocolType "J1939"`, `VFrameFormat` J1939PG), with every message, signal, value table and period, plus the bench-only frames.
  - `tests/dbc_vectors.c` encodes frames with open-crank's own encoders and `tools/check_dbc.py` (cantools 45.2.0, `tools/requirements-dbc.txt`) decodes them with the DBC. Every signal must match, and every period must be the DBC's `GenMsgCycleTime`.
  - `tools/check_dbc.sh` also requires seven deliberate errors in the DBC to be caught. CI job `dbc`; ctest `dbc_agrees_with_encoders`, skipped without cantools.
- The bench reports what the links did to each frame (`oc_bench_set_frame_log()`, `oc_bench_rx_at()`, `oc_bench_step_ex()`); so does the in-memory loop (`oc_loop_set_frame_log()`).
- **`--frames <file>` in `open-crank-run`**, the deterministic runner of the CI `traces` job: the trace and the frame log come from the same run (`bus_clock=sim`, `bus_clock_err_ns=0`, `source=open-crank-run`). Without `--frames`, nothing changes.
  - `ctest`: two runs give the same frame log (`run_frames_hoist_step`); the trace is the same with and without `--frames` (`run_trace_same_with_frames`); the frames are those of `open-crank-accept-loop` for `hoist_step`, byte for byte except the header's `source` (`run_frames_same_as_accept_loop`).
- `tools/frames_vcan_check.sh` (CI `vcan` job): `open-crank-accept --frames` on `cold_start` with the reference controller. The log must say `bus_clock=kernel`, and every frame must have a bus time.

### Changed

- open-tick submodule: `v0.3.0` to `v0.3.1` (frame logs).
- README: requirement traceability is no longer marked *(planned)*; it has existed since v0.3.1 ([docs/safety.md](docs/safety.md), `tools/check_requirements.py`).
- The bench uses `otk_link_push_ex()` and `otk_link_pop_ex()`, which behave as before: the fifteen scenarios' traces and verdicts are byte-identical to `main`.

## v0.3.1: Robustness on the board (2026-11-25)

Every injected fault now has a test of the controller's reaction, and every safety requirement is traced to its tests. The milestone v0.3 is done, in three steps:
- open-tick's links (open-tick v0.3.0);
- the fault scenarios in SIL and on `vcan` (#33);
- the board (#34 to #38).

There is no open-crank `v0.3.0`: step 2 was not released on its own.

**What changes for a user**
- **Fifteen acceptance scenarios** grade any controller by its frames:
  - transport faults: delay, jitter, lost frames, bus-off, corruption;
  - the engine's diagnostics (DM1, also as a BAM).
  
  On the reference board, `tools/board/bench.sh` runs all fifteen against board reference times.
- **`docs/safety.md`** has the safe state and thirteen numbered requirements, SR-1 to SR-13. `tools/check_requirements.py` keeps every one of them cited by a criterion or a test.
- **The bus contract changes:**
  - a controller must send the TSC1 message counter and checksum;
  - the engine sends DM1, and its red stop lamp means "release".
- **The reference board runs a watchdog.** After a watchdog reset the controller starts in FAULT. `tools/board/watchdog_check.sh` proves it on the bus.

### Known limitations

- **The watchdog test runs by hand on a board,** not in CI. The CubeIDE path (`main_user_code.c`) has no watchdog.
- **The TSC1 checksum follows J1939-71** as specified for this project; it has not been checked against a real engine ECU.
- **The DM1 lamps are held** until the next DM1. A DM1 that stops arriving is not detected by itself; a silent engine is caught by the EEC1 timeout.
- **Not yet:** the controller's own DM1, and RTS/CTS transport.
- **Limp-home smoothness** is graded by a unit test, not by the acceptance oracle, which has no rates.
- **One reference bench,** and board reference times from single runs. In repeated runs, reactions moved by at most one 10 ms step.
- **`accept_vcan.sh` retries an INVALID run once.** `bench.sh` does not.

### Added

- **The engine's DM1, and limp-home** (open-crank v0.3.1, step 3d).
  - `portable/j1939`: new `opencrank/j1939_diag.h`, receiving side: DM1 decode (lamps and DTCs, J1939-73) and a BAM receiver that checks the sequence and T1 (J1939-21). The encoders, which only the simulated engine uses, are in `sim/engine_ecu` (`opencrank/j1939_diag_tx.h`).
  - `portable/machine_ctrl`: the controller reads the engine's DM1, in one frame or as a BAM. Red stop lamp: FAULT (`MC_FAULT_ENGINE_RED_STOP`), and no new RUN while the lamp is on (**SR-12**). Amber lamp: limp-home, requested speed at most `limp_rpm` (1200 rpm) and pump at most `limp_pump_pct` (50 %), the pump limit ramped at 100 %/s, back on its own when the lamp goes off (**SR-13**).
  - The simulated engine sends DM1 every second and on change. New signals `fault.engine_dtc_red` and `fault.engine_dtc_amber`; both at once give a BAM.
  - Scenarios `engine_dtc_red`, `engine_dtc_amber` and `engine_dtc_red_and_amber` (fifteen in all). Three acceptance mutants (15 killed) and six unit-test mutations (32 in all).
- `tools/accept_vcan.sh` runs a scenario once more if its run is INVALID (late steps, no verdict). The first attempt is kept in `<scenario>.attempt1.log`, and only the second counts. A FAIL is never rerun. On 2026-11-25 a single late step on the GitHub runner turned `main`'s CI red (run 45607945454, `mc_bus_off`; every criterion passed).
- **Watchdog on the reference board** (open-crank v0.3.1, step 3c).
  - `platforms/stm32g4/board/watchdog.c`: IWDG, 100 ms, kicked every control period. At start-up the firmware reads the reset cause and clears the reset flags (`RMVF`).
  - `portable/machine_ctrl`: `mc_init_after_watchdog()` and `MC_FAULT_WATCHDOG_RESET`. After a watchdog reset the controller starts in FAULT until a new press of the fault reset. Requirement **SR-11**.
  - Test build `oc-stm32g4-demo-hangtest` (`OC_WDG_HANG_TEST`): it hangs on the bench's test frame (signal `test.dut_hang`). CI checks that the reference firmware has no hang.
  - `tools/board/watchdog_check.sh` with `scenarios/board/watchdog_reset.csv` (board only; not in ctest or on `vcan`). PASS on the reference board; the variant that starts in WAIT_ENGINE fails W1.
  - Two unit-test mutations (26 in all). `tools/stack_budget.py` adds `mc_init_after_watchdog` (24 bytes).
- **TSC1 message counter and checksum** (SPN 4206/4207, J1939-71; open-crank v0.3.1, step 3b).
  - `portable/j1939`: `j1939_tsc1_checksum()`. `J1939Tsc1` gains `message_counter` (encode and decode) and `checksum_valid` (decode). The encoder writes byte 7, which was `0xFF`.
  - `portable/machine_ctrl`: the controller counts its TSC1 (`McCtx.tsc1_counter`).
  - The simulated engine refuses a TSC1 with a wrong checksum or a repeated counter, as if it were lost (`OcBench.tsc1_rejected`).
- **Scenario `speed_command_corrupt`**: byte 3 of the controller's frames flipped for 6 s. The engine refuses them and the controller releases (K1-K3).
- **Observable `tsc1_intact` and criterion G3 in every scenario**: every TSC1 carries a valid checksum and a counter that moves by one. Requirement **SR-10** in `docs/safety.md`.
- Mutations: two acceptance mutants (checksum not written, counter frozen: 12 killed in all) and five unit-test mutations (codec, simulated engine, oracle: 24 in all).
- **Board reference times for the four link-fault scenarios** in `tools/board/bench_reference.csv` (open-crank v0.3.1, step 3a), from a run on the reference bench on `18060be`: `bench.sh` checks every reaction of the eleven scenarios.
- `tools/board/bench.sh` prints a progress line before each scenario: its name, its number and how long it plays.
- **Transport faults in the simulated machine** (open-crank v0.3, step 2). The bench has two of open-tick's links: `mc`, what the controller sends to the machine (TSC1, OC_PUMP_CMD), and `engine`, what the engine sends to the controller (EEC1, ET1, EFL/P1). Their signals are `fault.link.mc.*` and `fault.link.engine.*`: drop, drop one in N, delay, jitter, corrupt and bus-off. Fixed seeds, no filters. The same bench runs in memory, on `vcan` and against a board. See `docs/acceptance.md`, "Link faults".
- **Four fault scenarios** with their criteria: `engine_status_delay` (EEC1 300 ms late: release, latched until the fault reset), `engine_status_jitter` (up to 150 ms of jitter: no fault), `speed_command_intermittent` (one frame in three lost: no fault) and `mc_bus_off` (the controller's direction bus-off for 6 s: release, then recover after the reset). The suite has eleven scenarios.
- **Four broken controllers** in `tools/accept_mutants.sh`, one per new scenario: 10 killed, 1 accepted survivor.
- **`docs/safety.md`**: the safe state, and nine numbered safety requirements `SR-1` to `SR-9`, each with its reason and the tests that check it. Criteria cite them at the start of their text (`SR-4, SR-7: …`), unit tests with `/* SR-n */`. `tools/check_requirements.py`, in CI, fails if a requirement is checked by nothing or a citation does not exist.
- Unit tests of the bench's links (`test_bench`: engine delay, mc delay, mc bus-off).

- `--verdicts <file>` in `open-crank-accept` and `open-crank-accept-loop`: the oracle's verdicts, one row per criterion, in open-tick's verdict format (open-tick v0.2.1, `docs/verdict-format.md`), for open-rig to draw over the trace. The reports are unchanged, byte for byte.
- `tools/board/bench.sh` writes `<scenario>.verdicts.csv` next to each trace.
- The `accept_*` tests write their verdict files. `accept_verdicts_hoist_step` compares hoist_step's with `tests/data/hoist_step.verdicts.csv` (19 tests).

### Changed

- Worst-case stack of `mc_handle_frame`: 96 to 152 bytes (the engine's DM1 is decoded on its stack). MISRA: `j1939_id_dest` is now used inside `portable/` (by the BAM receiver), so DEV-001 covers 15 functions and the baseline goes down by one.
- **Bus contract:** a device under test must send TSC1 byte 7 with the counter and the checksum (`docs/bus-interface.md`). One that sends `0xFF`, as before v0.3.1, is refused by the engine and fails G3.
- Every criteria file gains G3, so every report and verdict file has one more row. `tests/data/hoist_step.verdicts.csv` is updated (one row). The traces are the same, byte for byte.
- Worst-case stack of `mc_step`: 68 to 76 bytes (Cortex-M4F MinSizeRel, Arm GNU Toolchain 14.2.rel1).

- `external/open-tick` at the tag `v0.2.1` (verdict files).
- `external/open-tick` at the tag `v0.3.0` (links and transport faults).
- The text of the criteria that check a safety requirement starts with `SR-n: `, so the seven older scenarios' reports and verdict files change in that text only. `tests/data/hoist_step.verdicts.csv` is updated. Their traces are the same, byte for byte.
- `open-crank-accept` and `open-crank-accept-loop` give no verdict and exit with code 2 if a link was full (a frame lost that no fault asked for).

- `tools/board/bench.sh` writes the serial numbers of the ST-LINK and of the USB-CAN adapter as `<serial>` in `meta.txt` and `report.md`, so a report can be shared as it is. `--include-serials` keeps them.

## v0.2.2: Board automation (2026-11-24)

The reference board is built, programmed and tested from the PC with one command, without STM32CubeIDE and without pressing a button: `tools/board/bench.sh`. The acceptance oracle now comes from open-tick v0.2.0.

### Known limitations

- Linux only. `tools/board/setup.sh` installs with `apt` (Debian, Ubuntu); on other distributions it only checks.
- Programming and reset need an ST-LINK and OpenOCD (the Nucleo's on-board ST-LINK is enough).
- The user brings the CAN interface up (`slcand`, with `sudo`). The bench checks that it is up, not its bit rate; a wrong bit rate shows as a failed round trip.
- "Not in FAULT" before each scenario rests on the software reset. From the bus alone, FAULT and WAIT_ENGINE look the same (both send TSC1 with override disabled).
- The bench runs by hand on a PC with the board; no CI job uses a board.
- One reference bench. Its reference reactions are v0.2.1's single board run per scenario.
- The firmware builds as Debug (`-O0`) by default, as CubeIDE's does.
- The CubeIDE path (`BRINGUP.md`) was not followed again for this release.
- From v0.2, unchanged: the board runs on its HSI oscillator; the demo does not recover from bus-off; `open-crank-sil` does not write its late steps into the trace.

### Added

- The reference board's firmware builds without STM32CubeIDE: `platforms/stm32g4/CMakeLists.txt` builds the reference controller (`oc-stm32g4-demo`) and the round-trip echo (`oc-stm32g4-echo`) with clock, FDCAN1, HAL configuration and linker script written here, and ST's CMSIS, start-up file and HAL downloaded at pinned versions (SHA-256) from STMicroelectronics' repositories, never copied in. Same behaviour as the `USER CODE` zones, which stay for CubeIDE users.
- `tools/board/`: `setup.sh` (gets a Linux PC ready: apt packages after asking, the pinned toolchain without sudo, permissions and hardware reported), `flash.sh` (build, program, verify and reset through the ST-LINK with OpenOCD), `reset.sh` (reset from the PC) and `arm_toolchain.sh` (Arm GNU Toolchain 14.2.rel1, SHA-256 checked).
- CI job `firmware`: builds both firmwares with `-Werror`, checks that no CubeMX-generated function is in them, and keeps the ELF, BIN and MAP as an artefact.
- `tools/board/bench.sh`: the standard bench check, one command. It builds from the current commit, measures the bus round trip with the echo firmware, programs and verifies the reference controller, and runs every acceptance scenario. Before each scenario it resets the board from the PC and waits for its first TSC1. It ends with `report.md`, which compares the bench with the reference bench (`tools/board/bench_reference.csv`, the v0.2.1 board run; `tools/board/bench_report.py`). A section "Run the demo on a real board" in the README.
- ROADMAP: v0.2.2 "Board automation". Its exit 2 asks for every reaction within one 10 ms step of v0.2.1's board run, not equal to it.
- `platforms/stm32g4/BRINGUP.md` says it is the entry point with CubeIDE, and that test automation does not use it.

### Changed

- CI's Cortex-M4F checks use the pinned Arm GNU Toolchain 14.2.rel1 (`tools/board/arm_toolchain.sh`) instead of whatever `apt` installs on `ubuntu-latest`.
- The acceptance oracle now lives in open-tick `v0.2.0` (`opentick/oracle.h`, `otk_oracle_*`, time in `OtkNs`); `sim/oracle/` is deleted and `sim/accept` builds on `opentick::core`. `test_oracle` is now `test_accept` and keeps only open-crank's observables; the oracle itself is tested in open-tick. The verdicts and reports of the seven scenarios (`open-crank-accept-loop`) are identical byte for byte, and so is the output of `tools/accept_mutants.sh`.

## v0.2.1: Acceptance suite over the bus (2026-11-23)

### Known limitations

- The board was run once per scenario, by hand, with a manual reset before each run.
- Times are measured on `vcan` and on a two-node bench, not on a vehicle network with other traffic.
- The suite grades the reaction, not the kind of fault: the controller's own DM1 is planned for v0.3.
- V1's 1 s window depends on how fast the plant passes 2300 rpm; it has to be revisited if the plant changes.
- The oracle still lives in open-crank (`sim/oracle/`); it moves to open-tick in its v0.2.
- From v0.2, unchanged: the board runs on its HSI oscillator; the demo does not recover from bus-off; no CI job builds the STM32 firmware; `open-crank-sil` does not write its late steps into the trace (`open-crank-accept` reports them and does not trust a late run).

### Added

- Acceptance suite over the bus (v0.2.1, first part), described in `docs/acceptance.md`: `open-crank-accept` plays a scenario with the simulated machine on SocketCAN and grades the device under test only by the frames it sends; a generic oracle (`sim/oracle/`, only the C standard library and open-tick's core) reads criteria written as data; criteria for the seven scenarios (`scenarios/*.accept.csv`); and `tools/accept_vcan.sh`, which runs the suite against the reference controller on `vcan`, in CI's `vcan-demo` job when the runner provides `vcan`.
- Deliberately broken controllers must fail the acceptance suite (v0.2.1, second part): `open-crank-accept-loop` grades the reference controller, or a mutant built from it, on the in-memory loop with the same oracle and criteria; `ctest` runs it on the seven scenarios (`accept_*`, 18 tests in all); and `tools/accept_mutants.sh`, in CI's `mutation` job, grades each of the seven controller mutations of `tools/mutation_check.sh` on all seven scenarios and checks that it fails its criteria. One accepted survivor: a speed request that is not slew-limited, because the bus contract does not ask for a ramp.
- G1 gets teeth (v0.2.1, third part): scenario `scenarios/target_above_high_idle.csv`, in which the operator asks for 2500 rpm, above the engine's high idle, with its criteria (`target_above_high_idle.accept.csv`); and the mutation "controller: operator target not clamped to the governed range" in `tools/accept_mutants.sh` (it must fail G1) and in `tools/mutation_check.sh` (19 mutations).

### Changed

- `README.md` and `ARCHITECTURE.md` no longer list as planned what v0.1.x and v0.2 delivered.

## v0.2: Reference board on the bus (2026-11-22)

The reference controller, unchanged, runs on an STM32G431 (NUCLEO-G431KB) and controls the simulated engine over a real CAN bus at 250 kbit/s. All three exit criteria of v0.2 are met: `hoist_step` with the board in the loop stays within tolerances written before the comparison (three runs, after measuring the USB-CAN round trip); the bring-up guide was followed from scratch on a clean clone; and the worst observed execution time of `mc_step` (DWT) and its worst-case stack (call graph, in CI) are documented. Nothing in `portable/`, `sim/` or `scenarios/` changed since v0.1.1.

### Known limitations

- The board runs on its internal HSI oscillator, not a crystal: enough for a two-node bench, not for a vehicle network.
- The demo does not recover from bus-off.
- The `late steps` line of `open-crank-sil` was not recorded for the comparison runs.
- The STM32 firmware is built in STM32CubeIDE; no CI job builds it.

### Added

- STM32G4 demo of the machine controller on a real board (v0.2 step 1, tested on the board, 2026-11-21): `platforms/stm32g4/`.
- `tools/check_misra.sh` also fails when a baseline pair has no row in the table of `docs/misra_deviations.md`, when the row's count differs from the baseline's, or when its deviation is not approved. Exit criterion 2 of v0.1.x is now checked by CI, not only by review.
- `docs/bus-interface.md` states the bus: classical CAN, 29-bit, 250 kbit/s (J1939-11), J1939-21 framing. The STM32G4 demo samples at 87.5 % and says to reset the board between runs.
- `tools/can_rtt.py`: round-trip time of a CAN echo (request `0x18FF2EFC`, echo `0x18FF2F27`), to measure the USB-CAN adapter's latency for v0.2; standard-library python3 only.
- `platforms/stm32g4/echo/`: echo firmware's `USER CODE` zones for `tools/can_rtt.py`, and the first round-trip figure on the board (2026-11-22: p50 1.660 ms, p99 1.949 ms, max 4.170 ms, 0 of 5000 lost).
- `docs/board-vs-sil.md` and `tools/compare_runs.py`: the tolerances for `hoist_step` with the board in the loop against the paced SIL, written before any comparison (v0.2 exit 1), and the script that checks them.
- Results of `hoist_step` with the board in the loop against the paced SIL (2026-11-22, three runs, all within the tolerances of `docs/board-vs-sil.md`).
- Worst observed execution time of `mc_step` on the STM32G431 with the DWT cycle counter, over the six scenarios: 2287 cycles (13.5 µs at 170 MHz, `-O0`); the demo keeps it in `mc_step_cycles_max`.
- Stack budget by call graph in CI (`tools/stack_budget.py`, limit 1024 bytes): worst-case stack of `mc_step` 68 bytes and of `mc_handle_frame` 96 bytes on the Cortex-M4F MinSizeRel build with the CI's GCC 14.2.
- Bill of materials and wiring of the STM32G4 reference bench in `platforms/stm32g4/README.md`.
- `docs/porting.md`: what a platform does to run the controller, the rules it follows, and how to check a port.
- `platforms/stm32g4/BRINGUP.md`: bring-up guide for the STM32G4 reference bench, from a clean clone to `hoist_step` on the board (v0.2 exit criterion 2), followed from scratch by the maintainer on 2026-11-22 with four fixes.

## v0.1.1: open-tick core, MISRA-oriented checks and stack usage (2026-11-20)

The machine-independent parts of open-crank moved to [open-tick](https://github.com/Open-Heavy-Machinery/open-tick), the family's new core, which open-crank now consumes as a git submodule (`external/open-tick`, pinned at its first release, `v0.1.0`). **No behaviour changed**: the trace of every scenario is byte-identical to v0.1's, and CI now checks that on every pull request.

### Changed

- Scenarios are parsed by open-tick against `OC_SIGNAL_TABLE`. Event times are nanoseconds (`t`, `end` instead of `t_ms`, `end_ms`). The error for decreasing times reads "time 1 s is earlier" instead of "time 1.000 s".
- The bench plays scenarios through open-tick's player; the in-memory loop uses open-tick's CAN queues (32 frames each, as before).
- The trace is written through open-tick's trace writer from a column table: `oc_trace_open(OtkTrace *, FILE *)` and `oc_trace_row(OtkTrace *, ...)` replace `oc_trace_header(FILE *)` and `oc_trace_row(FILE *, ...)`.
- `open-crank-sil` and `open-crank-mc` use open-tick's pacer and SocketCAN bridge. `open-crank-mc` no longer links the simulator.
- The mutation "scenario: unknown signal names accepted" moved to open-tick with the parser. It is replaced by "scenario: events never reach the bench's signals"; there are still 18.

### Added

- CI runs once per commit: on `push` to `main`, and on `pull_request` for branches. Before, every pull request ran twice.
- `sim/can_otk`: conversion between `J1939Frame` and open-tick's CAN frames, as a library of its own.
- `tools/compare_traces.sh` and the CI `traces` job: byte-for-byte trace comparison against each pull request's base branch.
- `tools/vcan_demo_check.sh` and the CI `vcan-demo` job: the README's `vcan` demo, run and checked automatically.
- `tools/check_misra.sh` and the CI `misra` job (on `ubuntu-26.04`): cppcheck's MISRA addon over `portable/`, with the target's type sizes (`--platform=arm32-wchar_t4`), compared with a baseline of today's findings (`tools/misra-baseline.txt`, counts per rule and file). It fails on a new finding or a higher count. A MISRA-oriented check: it does not imply compliance. `tools/check_misra_docker.sh` runs it locally in the CI's environment.
- `docs/misra_deviations.md`: the four deviations (DEV-001 to DEV-004) that cover every finding left in the MISRA baseline, each with its scope, reason and mitigation.
- `tools/check_portable.sh` builds MinSizeRel with `-fstack-usage`, prints the stack usage of every function in `portable/`, and fails if any is not `static`.

### Fixed

- 21 of the 49 MISRA-oriented findings in `portable/`, fixed in the code with no change in behaviour (six byte-identical traces, 18 mutations still caught):
  - rule 12.1: explicit precedence (5);
  - rule 15.5: a single exit in `mc_state_name`, `mc_fault_name`, `j1939_from_u8`, `j1939_from_u16` and both `clampf` (14);
  - rule 2.5: the unused private macros `J1939_U8_NA` and `J1939_U16_NA` removed (2).

  The baseline went from 49 to 28 findings. The mutation "codec: 'not available' decoded as a value" follows the new form of `j1939_from_u16`.

### Removed

- `sim/runtime/src/scenario.c`'s parser, `platforms/linux-socketcan/pacer.*` and `socketcan.*`: now in open-tick.

### Documentation

- The organisation's mission is now "Open tools to practise and develop embedded control for machines you cannot keep at home, starting with heavy machinery", the same in every repository, the site and the organisation profile.
- v0.4's signal generator is decided: the Tang Nano 20K, through open-tick's bridge (D11).

## Roadmap revision after v0.1

With v0.1 done, [ROADMAP.md](ROADMAP.md) was reordered. Documentation only; no code changed.

| Change | Why |
|---|---|
| The real board comes before the emulator: v0.2 is a reference board on the bus (it was v0.3) | Connecting your own board to a simulated engine is the premise of the project |
| Renode becomes Track R, a parallel track after v0.2 (it was v0.2) | Renode's support for the STM32G4 is unconfirmed, and the board does not need an emulator |
| New v0.2.1: an acceptance suite of the project's own, over the bus | To grade anyone's firmware by its CAN frames alone, whatever its board, RTOS or language |
| Critical-firmware practice is spread over v0.1.x, v0.2 and v0.3 | MISRA-oriented checks and stack usage in CI (v0.1.x); worst observed execution time (measured with the DWT cycle counter; not a proven bound) and stack measured on the board (v0.2); numbered safety requirements traced to tests, and a safe-state specification (v0.3). MISRA tooling leaves the backlog |
| Two engines on one machine in v0.5, before the marine engine (marine moves to v0.6, PMS to v0.7) | Two instances of the same plant generalise the bench, not the plant; the plant interface is still extracted with the marine engine. The PMS then builds on several generator sets on one bench |
| New mission statements (the organisation's was widened later; see above) | They state what the organisation and open-crank are for. Open Heavy Machinery: "Open tools to practise and develop embedded control for heavy machinery, without access to the machine." open-crank: "A heavy-duty diesel that answers back: connect your own firmware over J1939 and practise against an engine you could never keep at home." |

## v0.1: Level 1 vertical slice (2026-11-18)

### Added

- **Simulated engine ECU** (`sim/engine_ecu`): starter control, fuel enable above synchronisation speed, low-idle and PI speed governor with anti-windup and optional droop, speed requests clamped to the governed range, stale-request timeout, overspeed trip latched until standstill, stall detection, reporting of the controlling address.
- **Portable J1939 codec** for TSC1, EEC1, ET1 and EFL/P1 with saturating encoders, "not available" handling, and identifiers parsed by PGN and destination.
- **Bench messages** `OC_OPERATOR` and `OC_PUMP_CMD` (Proprietary B, documented as non-J1939) so a device under test needs nothing but the bus.
- **Portable machine-controller core** (`portable/machine_ctrl`): `WAIT_ENGINE / RUN / FAULT`, slew-limited speed request, engine-status timeout, overspeed and stall faults, confirmation that the engine honours the override (EEC1 SPN 1483), fault reset.
- **Bench** (`sim/runtime/bench`): the simulated machine as seen from the bus, owning simulated time; **scenarios** as CSV with strict parsing; **in-memory loop**; **CSV trace**.
- `open-crank-run`: headless, free-running closed loop; no CAN bus needed.
- Six scenarios in `scenarios/`, shared by the tests, the runner and the SIL.
- Tests for every module and closed-loop tests for the v0.1 exit scenarios, using a `CHECK` macro that survives `-DNDEBUG`.
- CI: gcc and clang in Debug and Release with warnings as errors, sanitizers, README commands verbatim, Cortex-M4F portability check, mutation checks.
- `docs/parameters.md` (provenance of every parameter), `docs/bus-interface.md` (Level 1 contract).

### Changed

- Repository reorganised into `portable/`, `sim/` and `platforms/` with a one-way dependency rule; `portable/` builds on its own and for Cortex-M4F.
- **Plant is physics only.** Full-load table is brake torque; indicated torque is brake plus friction. Air-path (turbo) state added. Starter modelled as a torque line and engaged from outside. No combustion on a stationary shaft; static friction at standstill. Hard-coded constants moved into parameters; speculative function-pointer hooks and crank angle removed.
- **TSC1 used with its standard meaning**: override mode in byte 0, requested speed in bytes 1-2 at 0.125 rpm/bit.
- Hydraulic load is a load-sensing pump: the controller commands displacement, the load sets pressure; it destrokes at standby.
- The machine controller runs at 10 ms and uses source address `0x27` (it used `0x03`, the preferred address of Transmission #1).
- SIL executables are thin glue over the bench and the controller core; the hoist profile moved from `main.c` to a scenario file.

### Fixed

- The plant started itself from 0 rpm with no fuel and no starter (idle governor hidden in the torque function).
- Friction was subtracted twice from the full-load table: about 207 kW delivered instead of the class's ~240 kW.
- The controller put a throttle percentage in the TSC1 requested-speed bytes while declaring speed control; a real engine would have read about 8000 rpm, in the reserved range.
- The EEC1 encoder converted speed without saturation (undefined behaviour out of range, and no reserved-range protection).
- Tests used `assert()`, which Release builds compile out.

## Roadmap restructuring (before v0.1)

The organisation site and the earlier README listed: v0.1 vertical slice (including Renode, six PGNs, a dashboard), v0.2 aftertreatment, v0.3 fault injection, v0.4 HIL, v0.5 second plant plus PMS. The current [ROADMAP.md](ROADMAP.md) differs as follows.

| Change | Why |
|---|---|
| v0.1 is Level 1, SIL only; Renode moves to v0.2 | A first milestone that includes a plant, a codec, a controller, an emulator and a dashboard is not finishable. The Renode CAN question is also an open risk that should not block the first usable release |
| "Six PGNs" becomes four named PGNs | A number chosen in advance is not a requirement; messages are added when a scenario needs them |
| Dashboard moves to the backlog; a CSV trace and plotting script come first | A viewer is only worth building once there is something worth looking at beyond a console log |
| Aftertreatment moves to the backlog | Large modelling effort that does not exercise the project's core skills (control loops, protocol, timing). Revisit if users ask for it |
| Fault injection moves up to v0.3 and is paired with real hardware | Fault handling is most instructive on real silicon, and the v0.1 slice already covers the basic timeouts |
| v0.5 split into marine engine (v0.5) and electrical plant with PMS (v0.6) | The marine engine tests the plant abstraction; a PMS needs a different physical model. Doing both at once is two milestones |
| Explicit Level 1 / Level 2 | Fixes who is under test and what each message means; makes the FPGA milestone coherent |
