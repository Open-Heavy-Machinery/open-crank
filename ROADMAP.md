# Roadmap

Scope is deliberately narrow. Each milestone is small enough to finish and useful on its own. **There are no dates**: a milestone is done when its exit criteria are met, not when a calendar says so. Architecture context is in [ARCHITECTURE.md](ARCHITECTURE.md); what changed and when is in [CHANGELOG.md](CHANGELOG.md).

## At a glance

| Version | Theme | DUT level |
|---|---|---|
| **v0.1** (done) | Level 1 vertical slice, in CI | 1 |
| **v0.1.x** (done) | MISRA-oriented checks and stack usage in CI | 1 |
| **v0.2** (done) | Reference board on the bus | 1 |
| **v0.2.1** (done) | Acceptance suite over the bus | 1 |
| **v0.2.2** (done) | Board automation | 1 |
| **v0.3** (done, released as `v0.3.1`) | Robustness on the board | 1 |
| **v0.3.2** (done) | Frame logs and the bus dictionary | 1 |
| **v0.3.3** (done) | The controller's DM1; the Level 2 harness | 1 |
| **v0.4** (done, `v0.4.0`) | Level 2: your firmware as the engine ECU | 2 |
| **v0.5** (done, `v0.5.0`) | Two engines on one machine | 1 |
| **v0.6** (done, `v0.6.0`) | Marine 2-stroke plant, and the plant interface extracted | 1 |
| **v0.7** (done, `v0.7.0`) | Electrical plant and power management; the load port | 1 |
| **v0.8** (done, `v0.8.0`) | Level 1 governs Level 2: your controller commands your engine ECU | 1 and 2 |
| **v0.9** (done, `v0.9.0`) | The crane's kinematics: a two-engine crane, four movements on one pump, flow sharing and a load moment limiter | 1 and 2 |
| **v1.0** (done, `v1.0.0`) | The embedded control API, everything together on the board | 1 and 2 |
| **v1.1** (done, `v1.1.0`) | The external load: MuJoCo's crane behind the load port, in lockstep (open-crane's phase b, cut 1) | 1 |
| **v1.2** (done, `v1.2.0`) | Free operation: a cab of your own on the bus drives the crane, with no script, and the oracle grades what it sees | 1 |
| **v1.3** (done, `v1.3.0`) | The LMB's cut held until the lever returns to neutral (SR-43), and its LEDs on the Level 1 board | 1 |
| **Track R** | Firmware in the loop in Renode (parallel) | 1 |
| Beyond 1.0 | Co-simulation with 3D engines (MuJoCo first, in open-crane: the view, then the physics in v1.1), reconfigurable bridge signals, 3D machines (separate repos) | — |

## Definition of done (every release)

- CI is green on a clean machine.
- The README's build and run instructions work verbatim.
- `docs/parameters.md` lists the provenance of every parameter that changed.
- No claim in the docs is stronger than what the code and tests support.

---

## v0.1: Level 1 vertical slice

**Status: done.** Every exit criterion below is met, verified by the maintainer on 2026-11-18.

**Goal.** One machine controller, talking J1939 on a virtual bus, regulates the speed of one simulated engine under load, and a test proves it.

**In scope**

- Plant `d936la6`: mean-value model with crankshaft speed and air-path (turbo) states, full-load brake-torque table, friction, starter torque line.
- Hydraulic hoist pump load (load sensing: the controller commands displacement, the load sets pressure).
- Simulated engine ECU: starter control, fuel enable, idle governor, TSC1 speed governor, governed ceiling, droop parameter, overspeed trip, TSC1 timeout, stall detection.
- J1939 codec: TSC1 (in); EEC1, ET1, EFL/P1 (out). Two bench messages (operator controls, pump command), documented as non-J1939.
- Portable machine-controller core with `WAIT_ENGINE / RUN / FAULT` states.
- Linux SocketCAN platform and a `vcan` demo; a headless runner that needs no CAN bus.
- Bench-owned simulated time with free-running and wall-clock-paced drivers; scenarios as CSV.
- Headless closed-loop tests; console and CSV trace output.
- CI: host builds, sanitizers, the portability job for Cortex-M4F, mutation checks.
- `docs/parameters.md`, `docs/bus-interface.md`.

**Out of scope.** Renode, FPGA, YAML profiles, dashboard, aftertreatment, thermal fidelity, TSC1 counter and checksum, DM1.

**Exit criteria**

- [x] 1. **Build and tests pass in CI on a clean machine.** The workflow is in [`.github/workflows/ci.yml`](.github/workflows/ci.yml): gcc 11 and clang 14, Debug and Release, warnings as errors, sanitizers. It is green on GitHub.
- [x] 2. **Closed-loop scenarios pass**: cold start to a target speed, load step and release, loss of the speed command, loss of engine status, overspeed protection, plus an engine that ignores the override. [`tests/test_closed_loop.c`](tests/test_closed_loop.c) runs the files in [`scenarios/`](scenarios/).
- [x] 3. **`portable/` compiles for Cortex-M4F with `-Wconversion -Wdouble-promotion` as errors and needs no symbol from outside except the four that GCC requires of any freestanding environment** (`memcpy`, `memmove`, `memset`, `memcmp`). [`tools/check_portable.sh`](tools/check_portable.sh). *Wording changed: "no undefined symbols at all" would fail on legitimate struct copies (ARCHITECTURE.md D16).*
- [x] 4. **At least one deliberate "break the code" check per safety-relevant behaviour confirms that the tests can actually fail.** [`tools/mutation_check.sh`](tools/mutation_check.sh): 18 mutations, all caught.
- [x] 5. **Every plant and ECU parameter has a provenance entry**, as do the controller's and the bench's: [`docs/parameters.md`](docs/parameters.md). Many are labelled *Inherited* (source not recorded) or *Estimate*; that is honest, not final.
- [x] 6. **The `vcan` demo in the README works as written.** Run end to end on a machine with the `vcan` kernel module.

**Migration order (one commit each, each verifiable)**

As planned, with the adjustments noted.

1. Move files to `portable/`, `sim/`, `platforms/` with no logic change; then remove the leftover copy of the Linux controller from `portable/`. *Why first:* a pure move is easy to review and keeps `git blame` meaningful.
2. Separate plant physics from the simulated engine ECU. *Why:* biggest conceptual fix; everything after assumes it. *Note:* in this commit the SIL ignored TSC1 (the engine just idled); it was wired again in step 3.
3. TSC1 with its standard meaning, the portable codec, the controller core and the bench. *Why:* follows from step 2; the controller now asks for speed instead of commanding fuel.
4. Closed-loop tests on an in-memory bus. *Why:* they pin the behaviour down before the next refactors can break it. *Note:* the scenario parser arrived here, with scenarios embedded in the test.
5. Scenario files, drivers (free-run, paced) and trace. *Why:* needed by v0.2 and by CI speed.
6. CI with the portability and mutation checks. *Why last:* it enforces what steps 1 to 5 established.

---

## v0.1.x: MISRA-oriented checks and stack usage in CI

**Status: done** (2026-11-20, released as v0.1.1). Both exit criteria are met: CI is green on `main`, and the 28 findings left in the baseline are covered by four approved deviations.

**Goal.** CI checks `portable/` against part of MISRA C and reports how much stack each of its functions needs.

**In scope**

- A **MISRA-oriented check** of `portable/` in CI, with the free MISRA addon of cppcheck. Findings are reported by rule number only, without rule texts: those are copyrighted.
- `-fstack-usage` in the Cortex-M4F build, with the maximum stack usage of each function in the CI log.

**Why "MISRA-oriented".** The addon covers only part of the rules. Passing it **does not imply MISRA compliance**.

**Approach: baseline first.** The CI job starts by accepting the findings that exist today, which are stored in a baseline ([`tools/misra-baseline.txt`](tools/misra-baseline.txt), counts per rule and file). From then on it fails if a new one appears. As the maintainer fixes findings or documents them as deviations, the baseline goes down. CI protects `portable/` from the first day, and the fixes come after. Exit criterion 2 is met when the baseline contains only findings documented as deviations.

**Outcome.** 21 of the 49 initial findings were fixed in the code. The remaining 28 are covered by four deviations in [`docs/misra_deviations.md`](docs/misra_deviations.md), each naming the baseline pairs it covers. The stack usage of every function in `portable/` is printed by [`tools/check_portable.sh`](tools/check_portable.sh), which also fails if any function is not `static`.

**Exit criteria**

- [x] 1. **The CI job is green.** The `misra` job and the Cortex-M4F stack report pass on `main`.
- [x] 2. **Every finding is either fixed or documented as a deviation, with its reason.** [`docs/misra_deviations.md`](docs/misra_deviations.md): DEV-001 to DEV-004, approved by the maintainer.

---

## v0.2: Reference board on the bus

**Goal.** The reference controller, unchanged, runs on a cheap reference board and regulates the simulated engine over a real CAN link.

**In scope**

- **Reference board**: an STM32G431 (Nucleo-32 class), a CAN transceiver and a USB-CAN adapter that works with SocketCAN, with a bill of materials.
- **A bring-up guide** that starts from scratch.
- `platforms/stm32g4`, running `portable/machine_ctrl` unchanged.
- **The platform/core boundary, documented** for porting to other boards: pass each received frame to `mc_handle_frame`, call `mc_step(now_ms)` on every tick, and send the frames it returns. The API already works this way; it only needs documenting.
- Ports to bxCAN and other families are welcome as community contributions. They are not a goal of the project.
- Plotting CSV traces to compare the board against the SIL: [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) draws them with [`viewer.json`](viewer.json), and [`tools/compare_runs.py`](tools/compare_runs.py) checks the tolerances.

**Exit criteria**

1. **Latency first, then tolerances, then the comparison.** Measure the latency of the USB-CAN adapter first. With that figure, write down the tolerances *before* comparing: maximum speed droop, recovery time, steady speed. Then `scenarios/hoist_step.csv` with the board in the loop must stay within those tolerances of the reference. The reference is the SIL paced by the wall clock (`open-crank-sil` with `open-crank-mc`), not the free-running tests.
2. **The guide has been followed from scratch**, on a clean clone. Validation by a third party is recorded when it happens and does not block the release.
3. **The worst observed execution time of `mc_step`** (measured with the DWT cycle counter; not a proven bound) and its stack usage are documented. The stack budget uses the call graph (`-fcallgraph-info=su`), with the CI's `arm-none-eabi-gcc` as the reference toolchain.

**Met on 2026-11-22.** 1: [docs/board-vs-sil.md](docs/board-vs-sil.md#results), three board runs within the tolerances. 2: [platforms/stm32g4/BRINGUP.md](platforms/stm32g4/BRINGUP.md#followed-from-scratch), followed from scratch by the maintainer. 3: [execution time](platforms/stm32g4/README.md#execution-time-of-mc_step) and [stack usage](platforms/stm32g4/README.md#stack-usage-of-the-controller) in the STM32G4 README.

**Safety note.** From this milestone on, real silicon is in the loop, never real machinery. The project does not support connecting any of it to operating equipment.

---

## v0.2.1: Acceptance suite over the bus

**Goal.** Grade **any** device under test by its CAN frames alone, without knowing how it is implemented.

**In scope.** A runner that plays scenarios with the bench over SocketCAN (`vcan` or a USB-CAN adapter) and grades the device under test only by its frames. Each scenario carries its own pass/fail criteria, written only in terms of what is observable on the bus, with reaction times measured from the injected event. For example:

- within T ms of losing EEC1, TSC1 is sent with override disabled and OC_PUMP_CMD displacement is 0;
- in every TSC1 frame of the scenario, the requested speed never exceeds the engine's high idle.

The runner produces a pass/fail report.

Once proven here, the oracle moves to open-tick (its v0.2), as the runtime did in v0.1.

**Exit criteria**

1. The reference controller passes, on `vcan` and on the reference board.
2. A deliberately broken controller fails.

**Met on 2026-11-23.** 1: [docs/acceptance.md](docs/acceptance.md#results), the reference controller passes all seven scenarios on `vcan` (in CI) and on the reference board. 2: [docs/acceptance.md](docs/acceptance.md#deliberately-broken-controllers), six mutated controllers fail by the expected criteria in CI; one accepted survivor, with its reason.

---

## v0.2.2: Board automation

**Goal.** The reference board is built, programmed and tested from the PC with one command, without STM32CubeIDE and without pressing a button, so that v0.3's fault scenarios can be run on the board as often as in SIL.

**In scope**

- The board firmware (the reference controller and the round-trip echo) built with CMake and a pinned `arm-none-eabi-gcc`, from the repository alone: clock, FDCAN, HAL configuration and linker script written here; ST's CMSIS, start-up file and HAL downloaded from STMicroelectronics' repositories at pinned versions, never copied into the repository.
- Programming and reset through the Nucleo's ST-LINK with OpenOCD, and a setup script that gets a Linux PC ready.
- A standard bench check, one command: it measures the bus round trip with the echo firmware, then plays every acceptance scenario on the board, resetting it before each one and checking that it is alive and not in FAULT before grading, and that the board runs the firmware built from the current commit; it writes one report that compares the bench with the reference bench.
- STM32CubeIDE stays as the entry point for beginners ([BRINGUP.md](platforms/stm32g4/BRINGUP.md)) and as a reference for applications that depend on it; test automation does not use it.

**Exit criteria**

1. The board firmware builds in CI from the repository alone (CMake, pinned toolchain, ST's CMSIS and HAL fetched at pinned versions, no CubeMX-generated code), and its size and stack figures come from CI.
2. One command on the PC programs the board, checks that it runs the firmware built from the current commit, measures the bus round trip, and runs the seven acceptance scenarios with a software reset before each and a check that the device under test is alive and not in FAULT: 0 echoes lost, seven PASS, 0 late steps, every reaction time within one 10 ms step of v0.2.1's board run. *(Within one step, not equal: a reaction lands in the same 10 ms step as on the reference or the next one, depending on where the board's tick falls against the bench's after a reset.)*
3. [BRINGUP.md](platforms/stm32g4/BRINGUP.md) stays the entry point for beginners and says that test automation does not use it.

**Met on 2026-11-24.**

1. CI's `firmware` job builds `oc-stm32g4-demo` and `oc-stm32g4-echo` with the pinned Arm GNU Toolchain 14.2.rel1 and checks that no CubeMX-generated function is in them. The `portable-cortex-m4f` job gives the stack figures with the same toolchain (`mc_handle_frame` 96 B, `mc_step` 68 B at v0.2.2; 76 B since the TSC1 checksum, v0.3.1). See [platforms/stm32g4/README.md](platforms/stm32g4/README.md#build-and-program-without-cubeide).
2. `tools/board/bench.sh` on the reference bench, on this release's commit, gave BENCH OK:
   - round trip 1000 of 1000, p99 1.895 ms;
   - seven PASS, 0 late steps;
   - every reaction within one step of v0.2.1's board run.

   See [platforms/stm32g4/README.md](platforms/stm32g4/README.md#the-bench-check). The report and the traces are to be attached to the GitHub release of v0.2.2.
3. [BRINGUP.md](platforms/stm32g4/BRINGUP.md) opens with "Two ways in".

---

## v0.3: Robustness on the board

**Goal.** Failures are testable on the reference board, and the controller's reactions to them are specified and traced to tests.

**In scope**

- **Fault injection**: lost frames, jitter, corrupted frames, bus-off.
- **Sensor plausibility faults reported by the engine (DM1) and the controller's limp-home reaction.**
- **DM1**: the simulated engine sends it, and the controller reads it and reacts (core). The controller sending DM1 for its own faults is an optional part of the reference firmware.
- **Watchdog with a defined state after reset**: override released and pump command at zero until the engine has been confirmed again.
- **Black box and configuration loaded from EEPROM**, as an optional part of the reference firmware.
- **Numbered safety requirements**, each traced to its tests.
- **A general specification of the safe state.**

Transport-level faults are built in open-tick (its v0.3); domain faults stay here.

Fault injection pulls in protocol work that v0.1 left out on purpose:

- TSC1 message counter and checksum (SPN 4206/4207), so that corrupted and replayed frames can be rejected.
- DM1 (active diagnostic trouble codes) for faults reported by the engine; with more than one active code, DM1 needs the J1939-21 transport protocol (BAM) on the sending side.

**Status: done** (2026-11-25, released as `v0.3.1`; there is no open-crank `v0.3.0`). It took three steps:

1. **Done (open-tick v0.3, step 1):** links and transport faults in open-tick's core.
2. **Done in SIL and on `vcan` (step 2, #33):**
   - the bench has two links, `mc` and `engine`;
   - four fault scenarios: `engine_status_delay`, `engine_status_jitter`, `speed_command_intermittent`, `mc_bus_off`;
   - the safe state and the requirements `SR-1`…`SR-9` in [`docs/safety.md`](docs/safety.md), checked in CI by `tools/check_requirements.py`.
3. **Done, v0.3.1, on the board** (steps 3a to 3d, #34 to #38):
   - *done (step 3a):* the fault scenarios in `tools/board/bench.sh`, with board reference times;
   - *done (step 3b):* the TSC1 counter and checksum (SPN 4206/4207), with the `speed_command_corrupt` scenario, criterion G3 in every scenario and `SR-10`;
   - *done (step 3c):* the watchdog (IWDG, 100 ms), after whose reset the controller starts in FAULT and waits for the operator's fault reset (`SR-11`, `tools/board/watchdog_check.sh`);
   - *done (step 3d):* DM1 from the engine (read with BAM when more than one code is active): the red stop lamp faults (`SR-12`); the amber lamp means limp-home, requested speed at most 1200 rpm and pump at most 50 %, reached and left smoothly (`SR-13`).
   - The controller's own DM1 was left for after v0.3.1. *(In review: `SR-14`, the controller's DM1 from `0x27` every 1000 ms.)*

**Exit criteria.** Met on 2026-11-25, on the release commit's code (`7a8dccb`):
- `tools/board/bench.sh` gave BENCH OK: fifteen PASS, 0 late steps, every reaction within one step of the reference, round trip p99 1.900 ms;
- `tools/board/watchdog_check.sh` gave PASS (W1 120 ms).

The reports and traces are attached to the GitHub release of v0.3.1.

1. Each injected fault has a test that verifies the reaction.
   - *Met in SIL and on `vcan`* for the faults injected so far: lost frames (`fault.mc_tx_lost`, `fault.engine_tx_lost`, the links' `drop_one_in`), delay, jitter and bus-off ([`docs/acceptance.md`](docs/acceptance.md), "Link faults").
   - `corrupt`: *met* since v0.3.1 step 3b (`speed_command_corrupt`, SR-10).
   - The watchdog: *met* since v0.3.1 step 3c, on the board (`watchdog_reset`, W1).
   - The DM1 faults: *met* since v0.3.1 step 3d (`engine_dtc_red`, `engine_dtc_amber`, `engine_dtc_red_and_amber`).
2. Each safety requirement is linked to at least one test.
   - *Met:* `SR-1`…`SR-9`, each cited by an acceptance criterion or a unit test ([`docs/safety.md`](docs/safety.md)); `tools/check_requirements.py` fails CI otherwise. Requirements added in v0.3.1 must keep it so.

---

## v0.3.2: Frame logs and the bus dictionary

**Status: done** (2026-11-26). It brings in open-tick v0.3.1's frame logs and gives the bus contract a machine-readable form:
- `--frames <file>` in every runner (`open-crank-run`, `open-crank-accept-loop`, `open-crank-accept`, `open-crank-sil`; #40, #41);
- [`open-crank.dbc`](open-crank.dbc), checked against the encoders and their periods by cantools in CI (#40).

Controller behaviour and firmware are unchanged since v0.3.1: the traces, verdicts and reports of the fifteen scenarios are byte-identical. The board bench does not write frame logs yet *(planned)*.

---

## v0.3.3: The controller's DM1, and the Level 2 harness

**Status: done** (2026-11-28).
- The controller's own DM1, requirement SR-14 (#43); `bench.sh` reads the worst `mc_step` from the board (#44). Both BENCH OK on the board.
- The Level 2 wiring, Tang Nano 20K ↔ NUCLEO-G431KB ([WIRING-L2.md](platforms/stm32g4/WIRING-L2.md), #45), and its harness check, wire by wire (`tools/board/wirecheck.py`, #46): all eight wired lines right on the reference bench. The analog channels are not wired yet *(planned)*.

---

## v0.4: Level 2, your firmware as the engine ECU

**Goal.** Your firmware *is* the engine ECU: it reads crank and cam signals and sensors, and commands fuel.

**Depends on** [open-tick](https://github.com/Open-Heavy-Machinery/open-tick) v0.4. Its Tang Nano 20K bridge provides the signal-level transports: tooth-wheel patterns for crank and cam, injector capture and analog outputs. This milestone provides the engine side: the crank-angle plant and the reference engine-ECU firmware.

**In scope**

- The simulated engine ECU is switched off; the plant's fuel comes from the captured injector pulses.
- A plant step of about 1 ms. The plant gains crank angle over a full 720° cycle here, not before.
- Signals: 60-2 crank wheel, cam, analog sensors (PWM with an RC filter, or an external DAC) and injector capture.
- The signal generator is an FPGA, the Tang Nano 20K, through open-tick's bridge. A second MCU was the cheap alternative: a G431's timers give sub-microsecond resolution, but their limit is the number of channels. Level 2 needs many independent timed channels at once (crank, cam, one capture per injector, analog outputs, room for a second engine), which is what an FPGA is for. The Raspberry Pi Pico bridge stays the cheap option for machines with fewer channels, such as open-robots.

The plant stays on a CPU; the signal generator provides timing and I/O.

**Status:** done, released as `v0.4.0` (2026-11-28), on open-tick v0.4.0.
- The Level 2 plant (`sim/l2/`): the `d936la6` plant at 1 ms with the bridge's own crank angle, fuel by cylinder from the captured pulses (#50).
- The reference engine ECU's logic (`portable/engine_ecu/`, #51), in memory against the plant (`open-crank-l2-run`, seven scenarios, #52) and on the board (`oc-stm32g4-ecu`, its injections in hardware timers, checked at constant speed by `tools/board/ecucheck.py`, #54).
- The closed loop on the board (`open-crank-hil`, `tools/board/hilrun.py`, #55): the plant on the host, the ECU on a NUCLEO-G431KB, open-tick's Tang Nano 20K in between, TSC1 and EEC1 on CAN.
- The harness (`WIRING-L2.md`, its diagrams, `tools/board/wirecheck.py`, #45, #46, #49, #53).
- Not in it: the analog sensors (two wired, unmeasured), and a tooth fault on the bridge.

**Exit criteria**

- [x] 1. A jitter budget is stated and measured. *Stated in the Level 2 design (start of injection p99 ≤ 0.1°, max ≤ 0.5°; widths within 0.3 % + 1 µs) and in [docs/acceptance.md](docs/acceptance.md#level-2-the-engine-ecu-v04); every Level 2 run writes it (`--jitter`). Measured on the board: at constant speed with a known width, start p99 ≤ 0.0066°, max 0.0084°, widths 0.26 % long, at most 0.18 µs beyond 0.3 % (budget 1 µs) ([docs/measurements/2026-11-28-ecu-board/](docs/measurements/2026-11-28-ecu-board/)); in the closed loop, start p99 ≤ 0.0264°, max 0.0301° ([docs/measurements/2026-11-28-hil/](docs/measurements/2026-11-28-hil/)). open-tick's budget of every hard run (round trip, clock mapping, CAN, the DUT-to-plant delay, 30.9 ms against 31.2) is written next to it.*
- [x] 2. A reference engine-ECU firmware achieves crank synchronisation and holds a requested speed. *`oc-stm32g4-ecu` on the board in the closed loop, every criterion of the six scenarios it can play (29 of 29): every injection in its own cylinder's window, the first within 2.64 revolutions from rest, no misfire once running; 750, 1500 and 2100 rpm held within ±0.5 % (the plant 0.27 % low, the HSI); back within 3 s of `hoist_step`'s load step and release, the dip within 1207 rpm; the overspeed trip held until stop ([docs/measurements/2026-11-28-hil/](docs/measurements/2026-11-28-hil/)).*

---

## v0.5: Two engines on one machine

**Goal.** One bench runs two engines on the same machine, each with its own J1939 source address and its own NAME, found by J1939-81 address claiming.

**Pulls** open-tick v0.5 (profiles): the machine is described by profiles (parameters, wiring, provenance, fidelity requirements) instead of a hand-built bench, and the provenance of every number is checked instead of written by hand.

**In scope**

- **Two demonstration machines, as profiles:**
  - `twin`: two `d936la6`;
  - `mixed`: a `d936la6` (engine A) and a `d9508a7` (engine B), a representative D9508 A7-class V8, named as a class and not calibrated against any real engine, with the same plant model and new numbers. **In SIL only**, that is, with no Level 2: the Level 2 harness supports one six-cylinder engine, so `d9508a7` has no Level 2 section and the Level 2 runner refuses it, saying what is missing. At Level 1 the engines are simulated on the host, so `mixed` runs in memory, on `vcan` and, against the board as the controller, on the bench.
- **The device under test commands engine A only.** Engine B runs on its own low-idle governor, as a crane's second engine has its own control.
- **J1939-81** in `portable/j1939`: NAME, Address Claimed, Cannot Claim and the Request for it, and the arbitration rule. The simulated engines claim their addresses, and the reference controller claims `0x27` and follows its engine by NAME.
- **Scenarios** for each machine in `scenarios/<machine>/`, the runners' `--machine` (default `single`), and the oracle's engine address (`--engine`).
- **Check whether, on a real crane, both engines share one J1939 segment.** Write it down with a source, or say it is unverified. The bench models one segment either way, because that is what exercises J1939-81.

**Status:** done, released as `v0.5.0` (2026-12-03), on open-tick v0.5.0. All four exit criteria are met.
- The single-engine machine is a set of profiles: the engine `d936la6`, the pump `hoist` and the machine `single` ([`profiles/`](profiles/)), compiled to C at build time by open-tick (`v0.5.0`). Every trace, acceptance report, verdict file, frame log and the Level 2 fidelity file are byte-identical to the hand-written version. The tables of [docs/parameters.md](docs/parameters.md) are generated from the profiles and checked.
- The J1939-81 codec is built (`portable/j1939`, `opencrank/j1939_81.h`): the NAME, Address Claimed, Cannot Claim, the Request and the arbitration rule, in the DBC and in [docs/bus-interface.md](docs/bus-interface.md) with a public source for each value.
- **Two engines on one runtime:** the bench runs N engines. The engines `d936la6` and `d9508a7` (from Liebherr's published D9508 figures and estimates) and the machines `twin`, `mixed` and `twin_conflict_a_wins` are profiles. The simulated engines claim their addresses (the 250 ms wait, the NAME arbitration, Cannot Claim, a Request answered). Scenarios are in `scenarios/twin/`, `scenarios/mixed/` and `scenarios/twin_conflict_a_wins/`, in memory and on `vcan`, and two runs of each are identical. `tests/test_two_engines.c` checks the claims and engine B's independence (criterion 2's second half).
- **The reference controller claims `0x27` and follows its engine by NAME** on the two-engine machines (`McParams.address_claiming`; off on `single`, whose traces stay byte-identical). New: the machine `twin_conflict_b_wins` and the scenarios `twin/mc_address_lost` and `twin_conflict_b_wins/engine_b_takes_address`, the bench's test claim of `0x27`, the trace column `mc_engine_sa`, `tests/test_mc_claim.c` and nine mutations of the controller's claiming rules. On the board it is the firmware `oc-stm32g4-demo-claim` (`tools/board/bench.sh --machine twin`): every scenario of `twin`, `twin_conflict_a_wins` and `twin_conflict_b_wins` passed every criterion with 0 late steps, and `single` with the reference firmware stayed BENCH OK ([docs/measurements/2026-12-03-claim-board/](docs/measurements/2026-12-03-claim-board/)). After the release, `mixed` passed every criterion of its three scenarios on the board too, with 0 late steps ([docs/measurements/2026-12-03-mixed-board/](docs/measurements/2026-12-03-mixed-board/)).

**Exit criteria**

- [x] 1. Both engines run on the same runtime: `twin` and `mixed`, in memory and on `vcan`, deterministic. *Every scenario of every two-engine machine passes in memory (`accept_<machine>_<name>`) and on `vcan` (`tools/accept_vcan.sh`, CI job `vcan-demo`), and two runs of each give the same trace and frame log byte for byte (`deterministic_<machine>_<name>`) ([#59](https://github.com/Open-Heavy-Machinery/open-crank/pull/59), [#60](https://github.com/Open-Heavy-Machinery/open-crank/pull/60)).*
- [x] 2. A fault on one engine does not affect the other: engine B's faults leave the controller in RUN on engine A, and engine A's faults leave engine B idling. *`engine_b_faults` on `twin` and `mixed` (the controller stays in speed control on engine A, no fault reported); `tests/test_two_engines.c` runs `engine_a_faults` and finds engine B within 10 rpm of its idle while the controller goes to FAULT.*
- [x] 3. There are tests for address claiming: the codec, the simulated engines, the controller, and the conflict scenarios. *`tests/test_j1939_81.c` (the codec, [#58](https://github.com/Open-Heavy-Machinery/open-crank/pull/58)), `tests/test_two_engines.c` (the engines), `tests/test_mc_claim.c` (the controller), and the scenarios `twin_conflict_a_wins/hoist_step`, `twin_conflict_b_wins/engine_b_takes_address` and `twin/mc_address_lost`. Every claiming rule has a mutation, and `tools/mutation_check.sh` kills them all.*
- [x] 4. The reference controller with claiming passes `twin`'s criteria on the board. *`oc-stm32g4-demo-claim` on the NUCLEO-G431KB (2026-12-03): every scenario of `twin` (four), `twin_conflict_a_wins` and `twin_conflict_b_wins` passes every criterion with 0 late steps ([docs/measurements/2026-12-03-claim-board/](docs/measurements/2026-12-03-claim-board/)).*

---

## v0.6: Marine 2-stroke plant, and extracting the plant interface

**Goal.** Prove the architecture generalises by adding a radically different engine, then extract the plant interface from what both plants actually share.

**The engine.** `s50me` is modelled on the main engine of the RO-RO ship SHUREI II (RKK Line, IMO 9801990): a Mitsui-MAN B&W 9S50ME-C, built by Mitsui under MAN's licence. Its entry in the ClassNK Register of Ships (class no. 173234) gives one two-stroke, single-acting engine of nine cylinders, bore × stroke 500 × 2,000 mm, 13,470 kW at 127 rpm, built by Mitsui Engineering & Shipbuilding's Tamano Works. Everything the register does not give comes from MAN's public project guide sections for ME engines, cited by document, or is an Estimate with its reasoning ([docs/parameters.md](docs/parameters.md)). No public source gives the engine's Mark or the ship's propeller. The model does not need the Mark, so none is given; the propeller is an Estimate: a fixed-pitch propeller on the reversing engine, matched to its rated point. If the ship's propeller differs, that part is the model's, not the ship's.

**In scope**

- **The plant** (Level 1 only), mean-value like `d936la6`: signed speed (the engine reverses), starting on compressed air from a receiver that each start draws down, and auxiliary blowers in the air path at low load.
- **A fixed-pitch propeller** as the load: torque ∝ n·|n|, with a heavy-running factor and propeller emergence driven by the scenario. **No ship speed:** a crash stop does not see the hull's momentum (a stated limit).
- **An ME-style engine control system** (`sim/engine_ecs`), the counterpart of `sim/engine_ecu`: start on air, governor and load programme, reversing, auxiliary blowers, shutdowns (overspeed, low lube-oil pressure) and a slowdown (high coolant temperature). When the remote control's orders stop, the engine **holds the last valid order and raises an alarm**, and local control can take over: on a ship, cutting propulsion on a communication fault can be the dangerous choice. This is the project's design, not a rule quoted from a class society.
- **Its own control interface,** not J1939, which is not how this engine is controlled: open-crank's own messages (`OC_ME_*`) on CAN, with 29-bit identifiers in J1939's format, documented as open-crank's and not MAN's or Mitsui's; the order carries a message counter and a checksum.
- **A reference propulsion controller** in `portable/` (the bridge's remote control): it follows the bridge lever, starts, reverses, and reacts to a shutdown or a lost engine; it runs on the reference board.
- **The machine `vessel`:** one `s50me` and the propeller, as profiles, with its scenarios in `scenarios/vessel/` and safety requirements numbered after SR-14.
- **The plant interface is extracted here, not before:** first the two-stroke is built beside `d936la6`; then the interface both share is taken from the real difference, and `d936la6` moves onto it with every trace byte-identical (D19).

**Not in scope:** Level 2 for the two-stroke (an ME engine has no camshaft: each of its nine cylinders has electronically timed injection and exhaust-valve actuation, more timed channels than the bridge's six captures); ship speed and hull dynamics; a controllable-pitch propeller; a shaft generator (v0.7).

**Status:** done, released as `v0.6.0` (2026-12-04), on open-tick v0.5.0 (unchanged). All four exit criteria are met.
- **The engine `s50me` and the propeller `fpp`** ([#64](https://github.com/Open-Heavy-Machinery/open-crank/pull/64)), **its engine control system and the `OC_ME_*` interface** ([#65](https://github.com/Open-Heavy-Machinery/open-crank/pull/65)), **the reference propulsion controller** in `portable/propulsion_ctrl` ([#66](https://github.com/Open-Heavy-Machinery/open-crank/pull/66)) and **the machine `vessel`** with nine scenarios ([#67](https://github.com/Open-Heavy-Machinery/open-crank/pull/67)). Requirements SR-15 to SR-25 ([docs/safety.md](docs/safety.md)).
- **The plant interface** ([#68](https://github.com/Open-Heavy-Machinery/open-crank/pull/68), ARCHITECTURE §4.6 and D20): `opencrank/runtime/engine.h`, two kinds of engine behind one bench, with every earlier trace byte-identical.
- **Stated limits:** no ship speed, so a crash stop sees no hull momentum; the propeller is an Estimate of the ship's; Level 1 only.

**Exit criteria**

- [x] 1. Both plants run on the same runtime and the same scenario runner: `vessel` in memory and on `vcan`, two runs of each scenario byte-identical, and every earlier machine's traces unchanged. *The nine scenarios of `vessel` pass in memory (`accept_vessel_<name>`) and on `vcan` (`tools/accept_vcan.sh`, CI's `vcan` job); `deterministic_vessel_<name>` runs each twice and compares; CI's `traces` job compares every machine's scenarios with the base branch ([#67](https://github.com/Open-Heavy-Machinery/open-crank/pull/67)).*
- [x] 2. A written list of what the second plant forced to change in the core, and why; the plant interface extracted, and `d936la6` on it. *[ARCHITECTURE.md](ARCHITECTURE.md) §4.6, "What the second plant forced to change in the core, and why"; `d936la6` and `d9508a7` run as the four-stroke kind of `OcEngine`, and every trace, frame log, report and verdict file of every machine and of Level 2 stayed byte-identical ([#68](https://github.com/Open-Heavy-Machinery/open-crank/pull/68)).*
- [x] 3. Tests for the new physics and the new safety requirements: reversing, air start and its receiver, the auxiliary blowers, the propeller law and each of `vessel`'s safety requirements, each with a mutation that the tests kill. *`tests/test_two_stroke.c`, `test_propeller.c`, `test_engine_ecs.c`, `test_oc_me_msgs.c`, `test_propulsion_ctrl.c` and `test_vessel.c`; `tools/mutation_check.sh` has a mutation for each item and for each of SR-15 to SR-25, all killed (124 mutations in all); `tools/check_requirements.py` traces every requirement.*
- [x] 4. The reference propulsion controller passes `vessel`'s criteria on the board. *`oc-stm32g4-propulsion` on the NUCLEO-G431KB (2026-12-04): nine of nine scenarios, 42 of 42 criteria, 0 late steps, BENCH OK ([measurements](docs/measurements/2026-12-04-vessel-board/README.md), [#69](https://github.com/Open-Heavy-Machinery/open-crank/pull/69)).*

---

## v0.7: Electrical plant and power management

**Goal.** Make power-management development possible: a power management system (PMS) controller as the device under test, against a ship's electrical plant.

**The plant.** The generator sets of the RO-RO ship SHUREI II, whose main engine is v0.6's `s50me`. Its entry in the ClassNK Register of Ships (class no. 173234, read by the maintainer, since the register refuses automated fetches) gives four AC generators, 4,620 kVA in total, so about 1,155 kVA each. The register does not name the sets' engines. Their engine, the bus frequency and voltage, the power factor and every figure of the generators are Estimates, with their reasoning in [docs/parameters.md](docs/parameters.md), or cited from a source read.

**Sources read** (cited, not copied):
- Cummins, "Basics of Paralleling" (a Power Seminar course, revised 2017-02-01): the governor and the voltage regulator are on every set; the synchroniser and load sharing only adjust their reference points; kW are shared through the fuel and kvar through the excitation; load sharing is isochronous or by droop; a set closes after "first start" permission or when the synchronism check's conditions are met; load demand starts and stops sets to match the load, and restarts them all on an overload. It gives no numeric synchronising window, so those limits are Estimates.
- Basler Electric DGC-2020 user manual (9400200990 Rev X, table 4-5, a third-party copy): a generator-set controller that sends J1939's generator PGNs (65018, 65028, 65029, 65030 "Generator Average Basic AC Quantities") with their SPNs and byte positions. Most resolutions are not printed there, and SAE J1939-75 is a paid standard, so v0.7 does not encode those PGNs. The PMS's own messages are open-crank's.

**In scope**

- **The machine `power`:** four generator sets on one main switchboard. Each set is the existing four-stroke kind of engine driving a generator: a new engine profile, not a new kind of engine.
- **The electrical plant** (`sim/elec`), mean-value: one bus with a frequency; each connected generator coupled to it by a synchronising torque, so that the engines' governors share the active power by droop; one breaker per generator, with a synchronism check (slip and phase angle) that refuses a close onto a live bus outside its window; essential and non-essential loads; reverse-power and overload protection; a blackout when no set is connected.
- **The engine ECU's fallback speed:** when TSC1 stops, a generator set's engine holds its rated speed instead of falling to low idle, so the bus does not collapse. Every existing engine keeps low idle.
- **The load port:** the contract every machine load meets (it reads the engines' state before the step and returns a torque per engine, deterministic, no I/O), written down, with the pump, the propeller and the electrical plant behind it. Post-1.0 co-simulation enters through the same port ([Beyond 1.0](#beyond-10)).
- **The PMS's interface:** TSC1 in speed mode to each engine (J1939), every 20 ms per set, staggered so that a step's frames fit the reference board's three transmit buffers; for the breakers, load shedding and the switchboard's state, open-crank's own messages `OC_EP_*`, 29-bit identifiers in J1939's format, the orders with a counter and a checksum, documented as open-crank's.
- **A reference PMS controller** in `portable/pms_ctrl`: blackout recovery (start, close the first set onto the dead bus, synchronise and close the others), load sharing trimmed to rated frequency, a standby set started and stopped on load, non-essential load shed on overload or on the loss of a set. When the switchboard's state is lost, it holds its last orders and raises an alarm. It runs on the reference board.
- **Scenarios** in `scenarios/power/`, and safety requirements numbered after SR-25.

**Not in scope:** voltage and reactive power (the voltage regulator is taken as ideal); a shaft generator (a milestone of its own later: it would put the two-stroke and four-stroke kinds on one machine); more than one bus (no bus-tie, no shore connection, no emergency generator); electrical transients (short circuits, motor starting, harmonics); generator protections other than reverse power and overload; Level 2; changes to open-tick.

**Status:** done, released as `v0.7.0` (2026-12-05), on open-tick v0.5.0 (unchanged). All six exit criteria are met.
- **Up to four engines and the fallback speed** ([#73](https://github.com/Open-Heavy-Machinery/open-crank/pull/73)).
- **The load port, the electrical plant and the machine `power`** ([#74](https://github.com/Open-Heavy-Machinery/open-crank/pull/74)).
- **The `OC_EP_*` interface, the switchboard on the bus and the overload trip** ([#75](https://github.com/Open-Heavy-Machinery/open-crank/pull/75)).
- **The reference PMS** in `portable/pms_ctrl`, start and stop orders, and seven scenarios ([#76](https://github.com/Open-Heavy-Machinery/open-crank/pull/76)). Requirements SR-26 to SR-35 ([docs/safety.md](docs/safety.md)).
- **The PMS on the board, with the bus load measured** ([#77](https://github.com/Open-Heavy-Machinery/open-crank/pull/77)).
- **Stated limits:**
  - active power only, the voltage regulators taken as ideal;
  - one bus;
  - no protection for a set that cannot hold the bus: a set stalled by an overload keeps its breaker closed (#75, Proposal 1);
  - a FAILED set stays out of service until the PMS restarts;
  - every figure of the sets and the PMS other than the register's 4 × 1,155 kVA is an Estimate or a Choice;
  - Level 1 only.

**Exit criteria**

- [x] 1. `power` runs on the same runtime and scenario runner: in memory and on `vcan`, two runs of each scenario byte-identical, and every earlier machine's traces unchanged. *The seven scenarios of `power` pass in memory (`accept_power_<name>`) and on `vcan` (`tools/accept_vcan.sh`, CI's `vcan` job); `deterministic_power_<name>` runs each twice and compares; every trace of every earlier machine and of Level 2, 40 scenarios, is byte-identical to `v0.6.0`'s ([#76](https://github.com/Open-Heavy-Machinery/open-crank/pull/76)).*
- [x] 2. A written list of what the electrical plant forced to change in the core, and why. *[ARCHITECTURE.md](ARCHITECTURE.md) §4.6, "What the electrical plant forced to change in the core, and why", ten items ([#76](https://github.com/Open-Heavy-Machinery/open-crank/pull/76)).*
- [x] 3. Tests for the new physics and each new safety requirement, each with a mutation the tests kill: the synchronising coupling and its stability at the 10 ms step, droop sharing (the steady-state split within a tolerance written before it is measured), the synchronism check, the breakers, the protections, the fallback speed. *`tests/test_elec.c`, with its tolerances written before the first run: two undamped sets keep their swing within ±5 % over 60 s, and with the profile's damping it falls below 5 % within 5 s; four equal sets each carry their share within 2 % of rated kW ([#74](https://github.com/Open-Heavy-Machinery/open-crank/pull/74)). Also `test_switchboard.c`, `test_oc_ep_msgs.c` and `test_pms_ctrl.c` ([#75](https://github.com/Open-Heavy-Machinery/open-crank/pull/75), [#76](https://github.com/Open-Heavy-Machinery/open-crank/pull/76)). `tools/mutation_check.sh` has a mutation for each item and for each of SR-26 to SR-35, all killed (185 mutations in all), and `tools/check_requirements.py` traces every requirement.*
- [x] 4. The blackout-and-recovery scenario passes its criteria, in memory and on `vcan`. *`blackout_recovery`, 11 of 11 criteria, in memory, on `vcan` ([#76](https://github.com/Open-Heavy-Machinery/open-crank/pull/76)) and on the board ([#77](https://github.com/Open-Heavy-Machinery/open-crank/pull/77)).*
- [x] 5. The reference PMS controller passes `power`'s criteria on the board, with the bus load measured and written down. *`oc-stm32g4-pms` on the NUCLEO-G431KB (2026-12-05): seven of seven scenarios, 62 of 62 criteria, 0 late steps, BENCH OK. 666.5 frames/s, 36.9 % of 250 kbit/s, counted bit by bit, inside the 34.1–40.5 % counted beforehand ([measurements](docs/measurements/2026-12-05-power-board/README.md), [#77](https://github.com/Open-Heavy-Machinery/open-crank/pull/77)).*
- [x] 6. The load port is written in [ARCHITECTURE.md](ARCHITECTURE.md): the pump, the propeller and the electrical plant behind it, every earlier trace byte-identical, and what an external physics engine would need from it, marked *(planned)*. *ARCHITECTURE §4.6, "The load port" and "What an external physics engine would need from the port" (planned); the pump and the propeller moved behind it with 40 scenarios byte-identical against `4235c73` ([#74](https://github.com/Open-Heavy-Machinery/open-crank/pull/74)).*

---

## v0.8: Level 1 governs Level 2

**Goal.** Both devices under test in one loop: a machine controller (Level 1) sends TSC1 and the pump command to your engine-ECU firmware (Level 2) on the reference board, which runs the `d936la6` from the crank and cam signals of open-tick's Tang Nano 20K bridge. Until now each level has been tested with the other side simulated. The reference controller gains anti-stall: on a hoist lever step at low speed, today's controller lets the engine fall below 400 rpm and stops in FAULT.

**Why anti-stall, and why on speed.** Run in memory on `v0.7.0` (machine `single`, the hoist lever stepped from 0 to 100 %), the engine falls to 386–399 rpm within 1.1 s at 750 and 1000 rpm with 250 or 300 bar on the hook, because the turbocharger has not yet built boost. The reference controller then enters FAULT stall. At 1500 rpm it dips to 1271–1296 rpm, and no fault follows. [docs/safety.md](docs/safety.md) records that no scenario drove the engine into a stall until now. The sources read limit a crane engine's load at the pump, not at the engine, and none uses the torque the engine ECU reports:

**Sources read** (cited, not copied):
- Liebherr-Werk Ehingen, LTM 1130-5.1 operating instructions (BAL No. 20502-04-02), sections 1.02 §2.2–2.4 and crane operation 1.2:
  - the superstructure's diesel drives "2 axial piston adjustment pumps with servo control and power control";
  - LICCON controls the crane's movements "by adjusting the hydraulic pumps, additional speed control when adjusting the diesel engine rpm";
  - the operator sets the engine speed with a pedal and can lock it.
- Liebherr, mobile crane technology, "Efficient, safe and precise" (liebherr.com): in ECOmode the LICCON 2 control system calculates the engine speed, which is sent to the crane's engine through the engine management system.
- US 2017/0253468 A1 (Liebherr-Werk Ehingen, crane slewing gear): pressure peaks cause "a reduction in the diesel engine speed", there prevented hydraulically.
- EP 0 497 293 A1 (O&K, 1992), limit-load control of a hydrostatic drive: the engine's actual speed serves as an indirect measure of its power, and the controller sets the pump's displacement so that hydraulic power stays within the engine's available power.
- WO 2013/007120 A1 (Sany, 2011): a pump displacement limit from the engine's rated power at its current speed, so that the operator's handle cannot stall the engine.

**In scope**

- **The loop:**
  - the reference ECU on the NUCLEO-G431KB and the Tang Nano 20K's bridge, as in v0.4;
  - on the host, the Level 2 runner in a new **external-controller mode**: it takes TSC1 and `OC_PUMP_CMD` from the bus;
  - the Level 1 controller as its own process on the same CAN interface (`open-crank-mc`, the reference).
  - The runner gets four modes: the controller internal or external, by the ECU internal or external. In memory both stay internal (deterministic); on `vcan` the controller is external; on the board both are.
- **The reference controller's anti-stall,** in `portable/machine_ctrl`:
  - when the engine speed reported in EEC1 falls short of the controller's own speed request by more than a threshold, the pump command's limit falls, and with hysteresis it recovers;
  - a power cap from the engine's full-load curve at the current speed and the pump's worst-case (relief) pressure;
  - a rate limit on the pump command;
  - the limit always wins over the lever;
  - FAULT stall stays as the last resort.
  - Every threshold and rate is an Estimate or a Choice with its reason, checked by a test against what the model can reach.
  - With the `d936la6` and the hoist pump, the power cap never binds: the pump absorbs at most about 743 Nm at 300 bar, and the engine's full-load torque is above 1070 Nm from 750 rpm. It is tested with parameters where it does bind.
- **Two sets of criteria in one run, each naming its device under test:**
  - Level 2's criteria of v0.4 grade the engine ECU;
  - new Level 1 criteria, read from the frames, grade the controller: no stall, the pump command never above the lever, the limit applied within a window after a speed deficit, the lever's flow reached after it.
- **Scenarios** of a lever step at 750, 1000 and 1500 rpm on the machine `single`, with no change to the plant. Safety requirements from SR-36.

**Not in scope:**
- the controller as firmware on a second board, and a port to another microcontroller: v1.0;
- a control law on the torque the engine ECU reports. The reference ECU reports its governor's fuel percentage in SPN 512 and 513, while the simulated ECU reports torque over the reference torque, as J1939 defines it. This is written down as a limit, and changing it is v1.0's decision;
- a second hydraulic consumer (slewing, telescoping) and sharing power between consumers;
- Level 2's open items (the bridge's USB resets, the occasional degraded hard run, the analog channels, a tooth fault in the bridge);
- a real-time host;
- changes to open-tick.

**Status:** done, released as `v0.8.0` (2026-12-05), on open-tick v0.5.0 (unchanged). All four exit criteria are met.
- **Step 0, the public pages #81 left stale:** open-wiki [#11](https://github.com/Open-Heavy-Machinery/open-wiki/pull/11) and the website [#22](https://github.com/Open-Heavy-Machinery/open-heavy-machinery.github.io/pull/22).
- **The external-controller mode, the anti-stall with its power cap, ramp and work speed, the lever-step scenarios with Level 1 criteria, SR-36 and SR-37, and the board run** ([#82](https://github.com/Open-Heavy-Machinery/open-crank/pull/82)).
- **Stated limits:**
  - the controller runs on the host, not as firmware on a second board (v1.0);
  - the work speed (1000 rpm while the lever asks for flow) keeps the lever steps away from a limit cycle between the reference ECU's governor and the bridge's 30-step delay at low speed under a heavy load (F-101). The reference ECU is unchanged;
  - `rpm_min` (600 rpm) was written after the first run with the law and before the tuning, not before the first run;
  - the power cap never binds on `single`; only a unit test makes it bind;
  - one hydraulic consumer; the engine ECUs' torque reporting differs (F-99).

**Exit criteria**

- [x] 1. In memory and on `vcan`, the lever-step scenarios pass both sets of criteria: no FAULT stall, the engine speed above the threshold written before the first run, the lever's flow reached. The scenarios where the limit does not engage keep their traces byte-identical to `v0.7.0`'s, and any trace that changes is listed with its reason. *The four lever steps (`scenarios/l2/lever_step_*`) pass both sets in memory (`l2_accept_lever_step_*`) and on `vcan` with `open-crank-mc` as its own process (`tools/accept_vcan.sh`, CI's `vcan` job). No FAULT anywhere; the engine's minimum is 747 rpm at 750, 887–899 at 1000 and 1414–1422 at 1500, against 278–370 rpm and FAULT with `v0.7.0`'s controller. `rpm_min` (600 rpm, `running_rpm`) was written after the first run with the law and before the tuning, not before the first run. Every machine's traces with no lever step are byte-identical to `v0.7.0`'s (`vessel`, `power`, and Level 2's holds, start, overspeed and tooth fault); the 18 with a lever step change, because the pump command now ramps at 50 %/s: `single`'s eight, `twin`'s four, `mixed`'s three, one in each conflict machine and Level 2's `hoist_step` ([#82](https://github.com/Open-Heavy-Machinery/open-crank/pull/82)).*
- [x] 2. Tests for the anti-stall, the power cap and the rate limit, and for each new safety requirement, each with a mutation the tests kill. *`tests/test_machine_ctrl.c` (the anti-stall's engagement and hysteresis, the power cap with a 1900 Nm pump where it binds, the ramp, the work speed, the lowest limit winning over the lever) and `tests/test_l2_loop.c`; SR-36 and SR-37 traced by `tools/check_requirements.py`. Nine new mutations in `tools/mutation_check.sh` (194 in all) and five new acceptance mutants in `tools/accept_mutants.sh` (24 killed), every one killed. The stack is unchanged: `mc_step` 132 bytes on its worst path (CI's Cortex-M4F job) ([#82](https://github.com/Open-Heavy-Machinery/open-crank/pull/82)).*
- [x] 3. On the board: the Level 2 runner in external-controller mode, with the reference controller on the host and the reference ECU on the NUCLEO-G431KB, in hard runs at 1 ms steps. The lever-step scenarios pass both sets of criteria, and the TSC1 period seen on the bus, the step budget and any degraded run are measured and written down. *[docs/measurements/2026-12-05-v08-board/](docs/measurements/2026-12-05-v08-board/) (`tools/board/hilrun.py --mc`): 74 of 74 criteria in ten scenarios, the four lever steps among them, with minima of 747.9, 888.2 and 1413.5 rpm. The TSC1 period on the bus is 10.00 ms at p50, 10.15–10.20 ms at p99 and 12.75 ms at most. Every hard run kept is `ok`, with 0 underruns and a round trip p99 of 1.89–1.93 ms. No run was degraded; one aborted on a BL616 USB reset and was retried ([#82](https://github.com/Open-Heavy-Machinery/open-crank/pull/82)).*
- [x] 4. [docs/bus-interface.md](docs/bus-interface.md) states the engine ECUs' torque reporting as a limit, and [docs/safety.md](docs/safety.md) no longer says that no scenario drives the engine into a stall. *[docs/bus-interface.md](docs/bus-interface.md), "Engine torque: a known limit" under EEC1 (F-99), and [docs/safety.md](docs/safety.md), SR-36 and SR-37, with the lever steps as the scenarios that drive the engine towards a stall ([#82](https://github.com/Open-Heavy-Machinery/open-crank/pull/82)).*

---

## v0.9: The crane's kinematics

**Goal.** The machine moves. A new machine, `crane`, has two engines, as a mobile crane does: the superstructure's engine turns one load-sensing pump that feeds four movements (hoist, slew, luffing and telescoping), and the chassis engine idles beside it on the same J1939 segment. The kinematic model of the boom and the hook sits behind the load port (v0.7) and loads the engine through the pump. The reference controller shares the pump's flow between the movements, raises the engine speed with the flow asked for, keeps v0.8's anti-stall over the whole pump, and limits the load moment. [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) draws the crane from the trace. No manufacturer meshes and no manufacturer load chart.

**Why a load, not only a picture.** Each movement at its published speed with a load on the hook asks for a large share of the engine. These figures are computed (Estimates, except the published inputs):
- hoisting at the published single-line pull and rope speed: about 158 kW;
- luffing up with a load at the published rate: 150–180 kW;
- accelerating the slew to its published speed in 5 s: 75–90 kW.

The `d936la6` gives about 134 kW at 1000 rpm and 240 kW from 1900 rpm. Two movements at once saturate the pump, which is the sharing between consumers that v0.8 left out.

**Sources read** (cited, not copied):
- Liebherr-Werk Ehingen, LTM 1130-5.1 operating instructions (BAL No. 20502-04-02):
  - 1.02 §1.3 and §2.2: a carrier engine and a separate superstructure engine;
  - §2.4: two 4-way self-centring levers; the crane's movements are controlled "by adjusting the hydraulic pumps, additional speed control when adjusting the diesel engine rpm";
  - §2.5–2.7 and §2.10: a fixed-displacement hoist motor, one differential luffing cylinder with a brake valve, a fixed-displacement slewing motor, and a boom of 12.7 m to 60 m;
  - 1.03 §8.3, the crane speeds: rope 0–110 m/min on a single line, slew 0–1.45 rpm, luffing about 65 s from 1.2° to 82°, telescoping about 390 s from 12.7 m to 60 m;
  - 4.01, the levers: the right one hoists (Y) and luffs (X), the left one telescopes (Y) and slews (X). The warning light turns yellow above 90 % utilisation and red, with "LMB-Stop", at 100 %;
  - 4.02 §1.1, the overload protection: the actual load comes from the luffing cylinder's pressure, with the radius from the boom's angle and length. At the limit, "any crane movements which increase the load momentum are turned off".
- Liebherr-Werk Ehingen, LTM 1130-5.1 technical data, TD 205.00.US10.2012: a maximum single-line pull of 19,400 lbs (86.3 kN). Its load charts are cited for their order of magnitude only.

**In scope**

- **The machine `crane`,** built from `mixed`, with address claiming:
  - engine A (`0x00`), a `d936la6` on the superstructure, turns the crane's pump. The controller commands it, and it is the engine at Level 2 on the board;
  - engine B (`0x01`), a `d9508a7` on the chassis, idles on its own governor with no load and no TSC1.
  - Every other machine keeps its traces and frame logs byte-identical.
- **The crane's plant** (`sim/crane`), a fourth kind of load behind the load port:
  - slew with inertia; luffing from 1.2° to 82°; the boom from 12.7 m to 60 m as one prismatic joint; the rope with its reeving; the hook as a point mass;
  - one load-sensing pump of 180 cm³/rev (an Estimate: it gives the published rope speed at full pull at 1900 rpm, where today's 140 cm³ pump reaches 86 m/min). The flows add up, the most loaded movement sets the pressure, and the pump's torque goes to engine A;
  - its own scenario signals (the four levers, the hook's mass, the reeving, the starting pose) and trace columns (slew, luffing angle, boom length, rope, radius, hook height, pump pressure and flow, the load moment's utilisation).
- **Three messages of open-crank's own,** sent only on `crane`, in the DBC and in [docs/bus-interface.md](docs/bus-interface.md):
  - the operator's four lever axes, from the bench;
  - the controller's four spool commands, with the load moment limiter's utilisation and state;
  - the crane's sensors (angles, length, rope, the luffing cylinder's pressure), from the bench.
- **The reference controller** (`portable/machine_ctrl`):
  - shares the pump's flow in proportion when the levers ask for more than it gives;
  - raises the speed request with the flow asked for, from v0.8's work speed up to at most 1900 rpm;
  - keeps v0.8's anti-stall, power cap and ramp over the whole pump. The power cap binds on `crane`: at relief the pump absorbs about 955 Nm, more than the engine gives before boost builds;
  - a load moment limiter with a load chart of our own (an Estimate, coarse): a warning at 90 %, and at 100 % it cuts hoisting up, luffing down and telescoping out.
- **The reference engine ECU claims its address** (J1939-81, in `portable/engine_ecu`, behind a parameter that is off by default). `crane` claims on the board as in memory, and `single` and Level 2's runs are unchanged.
- **The Level 2 runners accept a machine with a second, simulated engine** beside the one at Level 2. Today `open-crank-l2-run` refuses it.
- **The oracle:** a table of its own for `crane`. Safety requirements from SR-38:
  - SR-38, the load moment stop;
  - SR-39, the warning;
  - SR-40, anti-stall with several movements at once;
  - SR-41, flow sharing.
- **open-rig's kinematic view** (open-rig's own milestone) draws the crane from `crane`'s trace columns and a generic joint chain in the application's layout. open-crank ships the layout.

**Not in scope:**
- hook sway, boom deflection, outrigger forces and a tipping model: the 3D engine, after v1.0;
- travel and outriggers on the chassis engine; a second pump; the luffing jib; hoist 2;
- travel limits as a controller law (the plant clamps them, nothing judges them);
- the controller as firmware on a second board, the engine ECUs' torque reporting (F-99) and the limit cycle at low speed (F-101): v1.0;
- changes to open-tick.

**Status:** done, released as `v0.9.0` (2026-12-06), on open-tick v0.5.0 (unchanged): [#86](https://github.com/Open-Heavy-Machinery/open-crank/pull/86) and open-rig [#9](https://github.com/Open-Heavy-Machinery/open-rig/pull/9). All four exit criteria are met.
- **Stated limits and deviations from the specification:**
  - the load chart is one largest load moment and one largest load per boom length, linear between lengths, not a separate structural and tipping moment (an Estimate, compared with TD's chart for its order of magnitude only);
  - the luffing cylinder takes 4.4 L/°, not 4.0: with 4.0 the 60 m boom could not raise its chart load below 40°;
  - **the power cap does not bind on `crane`:** the `d936la6`'s steady full-load torque from 1000 rpm (1280 Nm) is above the crane pump's 955 Nm at relief. The turbocharger's lag at a lever step is held by v0.8's ramp and anti-stall instead (`scenarios/crane/hoist_step_heavy`, SR-40). The specification expected the cap to bind;
  - "spools ramped" is one ramp on the total flow, every spool keeping its share;
  - speed with flow asks for 5 % more than the flow needs, for the governor's droop under load;
  - SR-38, SR-39 and SR-41 are graded at Level 1 only: Level 2's observables table has three free slots of open-tick's 16;
  - at a release with a heavy hook from 1900 rpm, engine A overshoots: to 2140–2190 rpm at Level 1, to 2277–2280 rpm in the Level 2 loop and to 2241–2247 rpm on the board, under the controller's 2300 and the ECU's 2400 but within 20–53 rpm of the controller's overspeed fault;
  - v0.8's lever steps cannot grade the crane at Level 2 (they move the hoist lever, which the controller in crane mode does not read): the board runs `scenarios/crane_l2/`, two of the crane's scenarios graded by Level 2's table.

**Exit criteria**

- [x] 1. In memory and on `vcan`, every `crane` scenario passes SR-38 to SR-41, and SR-36 and SR-37 where they apply: one movement at a time reaching its published speed with a light hook; two and four movements at once with a heavy hook; a hoist lever step where the power cap binds; and the load moment limiter's overloads. Every other machine's traces and frame logs are byte-identical to `v0.8.0`'s, and any that changes is listed with its reason. *The seven scenarios of `scenarios/crane/` pass in memory (`accept_crane_*`) and on `vcan` with `open-crank-mc --claim --crane` as its own process (`tools/accept_vcan.sh`): one movement at a time reaching its published speed with a light hook (hoist 109.75 of 110 m/min, slew 1.4495 of 1.45 rpm), two and four movements at once with 60 t, a hoist lever step at 1000 rpm, and three overloads of the load moment limiter. Every other machine's traces and frame logs are byte-identical to `main`'s before v0.9 (52 runs: Level 1 traces and frame logs, Level 2 traces) ([#86](https://github.com/Open-Heavy-Machinery/open-crank/pull/86)).*
- [x] 2. Tests for the crane's plant (poses against hand-computed ones, and each size checked against what the model can reach), the flow sharing, the speed with flow, the load moment limiter and the ECU's address claim. Each has a mutation the tests kill, and the stack is measured on CI's Cortex-M4F job. *`tests/test_crane.c`, `tests/test_crane_msgs.c`, `tests/test_crane_ctrl.c` (flow sharing, speed with flow, the limiter, the closed loop) and `tests/test_ecu.c` (the claim); SR-38 to SR-41 traced by `tools/check_requirements.py` (41 requirements). 26 new mutations in `tools/mutation_check.sh` (220 in all) and five acceptance mutants in `tools/accept_mutants.sh` (29 killed), every one killed. The stack on its worst path: `mc_step` 172 bytes (132 in `v0.8.0`), `mc_handle_frame` 168 (160), `ecu_step` 100 (80), `ecu_handle_frame` 88 (72) ([#86](https://github.com/Open-Heavy-Machinery/open-crank/pull/86)).*
- [x] 3. On the board: `crane` in hard runs at 1 ms, with the reference controller on the host and the superstructure engine's reference ECU on the NUCLEO-G431KB claiming its address, while the chassis engine is simulated. Both sets of criteria pass; the step budget, any degraded run and the TSC1 period are written down. Evidence goes in `docs/measurements/`. *[docs/measurements/2026-12-06-v09-crane-board/](docs/measurements/2026-12-06-v09-crane-board/) (`tools/board/hilrun.py --machine crane --mc`): 40 of 40 criteria in seven scenarios, the two crane scenarios of `scenarios/crane_l2/` (hoisting, and hoisting with slewing, 60 t from 1000 rpm) and five of v0.4's. Every hard run is `ok` at the first attempt, with 0 underruns and a round trip p99 of 1.90–1.93 ms; none was degraded or retried. The TSC1 period on the bus is 10.00 ms at p50, 10.16–10.17 ms at p99 and 12.96 ms at most. The claiming ECU alone on the board claims at power-on and sends EEC1 250.7 ms later, answers a Request in 8 ms and gives its address up to a lower NAME in 3 ms ([docs/measurements/2026-12-06-v09-ecu-claim/](docs/measurements/2026-12-06-v09-ecu-claim/)) ([#86](https://github.com/Open-Heavy-Machinery/open-crank/pull/86)).*
- [x] 4. open-rig draws the crane from a `crane` trace, with no machine name in its code, and [ARCHITECTURE.md](ARCHITECTURE.md) says what the crane forced to change in the core and why, as v0.6 and v0.7 did. *open-rig [#9](https://github.com/Open-Heavy-Machinery/open-rig/pull/9) draws the crane from `viewer-crane.json`'s `kinematics` block and a `crane` trace, within a pixel of the trace's radius and hook height at every row, with no machine name in `src/`; [ARCHITECTURE.md](ARCHITECTURE.md), "What the crane forced to change in the core, and why" ([#86](https://github.com/Open-Heavy-Machinery/open-crank/pull/86)).*

---

## v1.0: The embedded control API

**Goal.** Your firmware at Level 1 and at Level 2 in the loop at once, one governing the other over J1939 on CAN, through an embedded control API that open-crank exposes, documents and keeps stable from 1.0.0. open-tick is the runtime, the kinematic views of v0.9 come with it, and the marine plant and its PMS are the proof that the architecture carries to other machines. The machine controller runs as firmware on a second board on the bus (v0.8 and v0.9 ran it on the host). On the reference bench that board is a **second NUCLEO-G431KB**, governing the first one's engine ECU, which the Tang Nano 20K's bridge turns. Both boards are on the bus, each with its own MCP2562FD.

**Why a second G431KB, not the NUCLEO-H755ZIT6.** [#84](https://github.com/Open-Heavy-Machinery/open-crank/pull/84) gave the H755 the priority. The maintainer chose the second G431KB when the bench was wired (2026-12-06): it reuses this repository's board platform and tools, so v1.0's work goes into the API and the two-board loop rather than a port. The H755 is a later v1.x (see "Not in scope").

**Sources read** (cited, not copied):
- Semantic Versioning 2.0.0 (semver.org): software that uses it "MUST declare a public API"; "Version 1.0.0 defines the public API"; the major version "MUST be incremented if any backward incompatible changes are introduced to the public API".
- Zephyr Project, "API Lifecycle" (docs.zephyrproject.org): a stable API has a major version of one or more; a breaking change is "one that forces users to modify their existing code in order to maintain the current behavior of their application", and the need to recompile is not one. Every API comes with its documentation and at least one sample that uses it.
- For the H755 (out of v1.0, kept for its v1.x): UM2408 Rev 6 (the NUCLEO-H755ZI-Q board), RM0399 Rev 5 and DS12919 Rev 3 (STMicroelectronics).

**In scope**

- **The API, the contract from 1.0.0:**
  - the codec headers: `j1939.h`, `j1939_81.h`, `j1939_diag.h`, `oc_msgs.h`, `oc_crane_msgs.h`, `oc_ep_msgs.h` and `oc_me_msgs.h`;
  - the call pattern of the four reference units (`machine_ctrl`, `engine_ecu` with its wheel, `pms_ctrl` and `propulsion_ctrl`): their `init`, `handle_frame` and `step` functions, the frames a step can return, their default parameters, and the context rules of [docs/porting.md](docs/porting.md);
  - its promises: no heap, no `double`, no blocking, no I/O, a wrap-safe millisecond counter, and only `memcpy`, `memmove`, `memset` and `memcmp` from the C library;
  - `opencrank/version.h`, with the version as numbers and as a string;
  - a minor version may add parameters, functions and messages. Removing or renaming anything, or changing a meaning, is a major version. The contexts' fields are storage, not part of the contract;
  - `docs/api.md` describes it.
- **The API checked in CI:**
  - an example built only against the installed `portable/` headers, for the Cortex-M4F, that uses each unit through the contract;
  - a check that compares the public prototypes, constants and parameters with a snapshot of 1.0.0 and fails on anything removed or changed;
  - `tools/check_portable.sh`, unchanged.
- **The engine ECUs report torque the same way (F-99):** the reference ECU (`portable/engine_ecu`) reports SPN 512 and 513 as torque over a reference torque, as J1939 defines them and as the simulated ECU already does. It gets a reference torque and a full-load curve in its parameters. The controller's laws still use speed. This is fixed before the contract freezes the bus's meaning. Level 2's EEC1 frames change.
- **Easing the pump down at a release (F-102):** on `crane`, the pump's ramp also limits its fall when the levers ask for less, every spool keeping its share. The load moment limiter's cut, FAULT, stale levers or sensors, limp-home and the anti-stall's limit stay immediate. A released lever's spool still reaches 0 within the ramp's time. Every other machine is unchanged.
- **The Level 1 board:**
  - the second NUCLEO-G431KB runs the reference controller, for `single` and, with address claiming and crane mode, for `crane`;
  - a transmit queue in the firmware: in crane mode a step returns up to five frames, and the G431's FDCAN has three transmit buffers. A full queue is counted and reported;
  - every board tool (`flash.sh`, `hilrun.py`, `wirecheck.py`, `ecucheck.py`, `watchdog_check.sh`, `bench.sh`) chooses its board by the ST-LINK's serial number, and refuses to run if two are connected and none is named. Today `flash.sh` programs whichever board OpenOCD finds first.
- **Both boards in the loop:** `hilrun.py` gets a mode where the controller is a board on the bus. In hard runs at 1 ms:
  - `single`'s four lever steps (v0.8), `crane_l2`'s two scenarios (v0.9) and v0.4's Level 2 scenarios;
  - both sets of criteria grade their own board.
- **The vessel and the PMS** are under the contract and in the CI example. Each runs once on the Level 1 board against `open-crank-sil` on the bus (`vessel` and `power`, as in v0.6 and v0.7).

**Not in scope:**
- the NUCLEO-H755ZIT6: a later v1.x, with the controller on the Cortex-M7 and the M4 asleep. Its port needs:
  - the board's direct SMPS supply configured by the firmware, or the board locks up (UM2408 §7.4.8);
  - FDCAN1 on PD0 and PD1 (CN9 pins 25 and 27, UM2408);
  - the no-`double` check kept on a Cortex-M4F build, because the M7's FPU does double precision in hardware (DS12919);
- a governor that knows the Level 2 loop's delay (F-101): it stays a limit of the reference ECU, written in `docs/api.md`, and v0.8's work speed keeps the runs away from it;
- the engine-angle view in open-rig; MuJoCo; the bridge's reconfigurable signals; Track R; telematics;
- changes to open-tick. If the oracle's 16 observables per table bind (F-92), that is a decision before building.

**Exit criteria**

1. **F-102:** in `crane/hoist_step_heavy`, `crane/hoist_and_slew_heavy` and their `crane_l2` copies, engine A's highest speed after the release is at most 2200 rpm (100 rpm under the controller's overspeed fault; target written before the first run), in memory, in the Level 2 loop and on the board. A released lever's spool reaches 0 within the ramp's time plus 100 ms, and the load moment limiter's cut is unchanged. The tests kill "falls at once" and "never falls". Every trace of every other machine is byte-identical to `v0.9.0`'s.
2. **F-99:** the reference ECU's SPN 512 and 513 have the simulated ECU's meaning, checked by unit tests against values computed by hand. Every Level 2 trace that changes is listed with the reason.
3. **The API:** `opencrank/version.h`, `docs/api.md`, the example and the snapshot check run in CI and pass. The snapshot of 1.0.0 is committed.
4. **On the board, with two NUCLEO-G431KBs and the Tang Nano 20K:**
   - the runs above pass both sets of criteria, F-102's peak included;
   - written down against v0.8's and v0.9's controller on the host: the TSC1 period on the bus, the step budget and any degraded run, the controller's worst step time, the queue's drops, and the Level 1 board's watchdog;
   - `vessel` and `power` pass on the Level 1 board.

   Evidence goes in `docs/measurements/`.
5. **The tools** choose each board by its serial number and refuse an ambiguous bench.
6. **Docs:** [ARCHITECTURE.md](ARCHITECTURE.md) says what v1.0 changed and why, with the API as a decision in §7; `bus-interface.md`, `porting.md` and `api.md`, `safety.md`, `acceptance.md`, the board's README and the CHANGELOG are updated.

**Status:** done, released as `v1.0.0` (2026-12-06), on open-tick v0.5.0 (unchanged): [#89](https://github.com/Open-Heavy-Machinery/open-crank/pull/89), evidence in [docs/measurements/2026-12-06-v10-two-boards](docs/measurements/2026-12-06-v10-two-boards/README.md). All six exit criteria are met.
- **Stated limits and deviations from the specification:**
  - the release's ease-down is 100 %/s, from a sweep (docs/parameters.md); Z3 allows a spool above its lever for 1.1 s after a release (SR-41 bounded in time);
  - `propulsion_ctrl.h` gained `PC_STEP_MAX_FRAMES`, so that every unit names its bound; `vessel`'s traces are unchanged;
  - the STM32CubeIDE variant of the controller (`demo/main_user_code.c`) has neither the transmit queue nor the serial lines, as it has no watchdog (both added after v1.3.0; the watchdog is still CMake only);
  - F-101 stays a limit of the reference ECU (docs/api.md);
  - the Tang's USB failed often during the board runs; the spoiled runs were repeated and are kept with the evidence.

---

## v1.1: The external load, MuJoCo's crane behind the load port

**Status:** done, released as `v1.1.0` (2026-12-08), on open-tick v0.6.0, with open-crane v0.2's peer: [#93](https://github.com/Open-Heavy-Machinery/open-crank/pull/93), with open-crane [#6](https://github.com/Open-Heavy-Machinery/open-crane/pull/6); designed on 2026-12-07. All six exit criteria are met.
- **Stated limits and deviations from the specification:**
  - `hoist_over_chart` O1 and `luff_down_overload` L1 were rewritten in `scenarios/crane_mj/` after the first run with MuJoCo, by the maintainer's decision (docs/acceptance.md);
  - with a swinging load the luffing cylinder reads about 2 % under the load: the LMB stops luffing down at 53.3° and the sensors peak at 117–118 % (SR-38, a finding; the controller is unchanged);
  - `OC_EXTERNAL_HOLD_FACTOR` (1.5 × relief) is an estimate;
  - `version.h` changed to 1.1.0, its only line in `portable/`, as the API check requires of a release (the maintainer's decision);
  - determinism across machines is measured on x86_64 only (Ubuntu 22.04 and 24.04).

Phase (b), cut 1, of the coupling with [open-crane](https://github.com/Open-Heavy-Machinery/open-crane) (its [ROADMAP](https://github.com/Open-Heavy-Machinery/open-crane/blob/main/ROADMAP.md), v0.2). It pulls open-tick v0.6, a lockstep co-simulation link.

**Goal.** A crane whose mechanics a physics engine not written by this project computes, in lockstep with the bench, while the controller and its calibration stay exactly as in `v1.0.0`.

**In scope**

- **A new load kind, `OC_LOAD_EXTERNAL`,** and a new machine (`crane_mj`, the name settled when building) on which MuJoCo is the only owner of the crane's joints. The machine `crane` and its kinematic plant stay as they are: the SIL reference without MuJoCo.
- **The hydraulics stay here, in C.** `sim/crane/crane.c` is split into a hydraulic part (the pump, the flow sharing, relief, the brake valves, the pressures, the torque on engine A) and a kinematic part. `OC_LOAD_CRANE` uses both; the external crane uses the hydraulic part with MuJoCo's mechanics.
- **What crosses each step,** at the bench's 10 ms (the bench owns time, D6): to the peer, per movement, a velocity target (spool × share × full speed) and a force limit (relief minus margin, times the movement's displacement, so a stall against relief is physical), the hook's mass, the reeving and the start pose; back, per movement, position, velocity and actuator force, and the hook's offset from the boom's head (the sway). The pressure of a step comes from the forces of the step before (the pump's time constant is 25 steps).
- **The crane in MuJoCo has boom60's shape** (open-crane v0.2), so the controller's calibration (`MC_CRANE`, boom60) matches it by construction. Its carrier is fixed to the ground.
- **Determinism:** two runs byte-identical on one machine; against a reference trace in the repository, the same verdicts and the columns within a tolerance written before building. Across machines: measured and recorded, not a criterion.
- Trace columns of `crane_mj` (the sway, the forces).

**Out of scope.** Any change to `portable/` or to the controller's calibration; the LTM 1400-6.1 (open-crane v0.4); the Tang and Level 2 in the loop with MuJoCo; tipping fed back into the limiter.

**Exit criteria**

- [x] 1. Every earlier machine's traces and frame logs are byte-identical to `v1.0.0`'s, `crane` after the hydraulic split included. *61 runs of every machine compared byte for byte with `v1.0.0`'s build after each commit, 0 differences; CI's "traces unchanged versus the base branch" ([run 47844115857](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47844115857)).*
- [x] 2. `crane_mj` with open-crane's peer: the scenarios in `scenarios/crane_mj/` pass their accept files, written before building. Any criterion of `scenarios/crane/` changed or dropped there is listed with its reason. *Eight scenarios, 101 of 101 criteria with open-crane's `ohm_cosim.py` ([run 47844115857](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47844115857), job `crane_mj`). `hoist_over_chart` O1 and `luff_down_overload` L1 were rewritten after the first run with MuJoCo, by the maintainer's decision; the reasons and the measured figures are in [docs/acceptance.md](docs/acceptance.md#the-crane-with-mujoco-v11).*
- [x] 3. Two runs byte-identical on one runner; against the reference trace, the same verdicts and the columns within tolerance on CI's runners. *`deterministic_crane_mj_*` (traces and frame logs) and `reference_crane_mj_*`: on CI's Ubuntu 24.04 every trace is identical byte for byte to the reference recorded on the maintainer's Ubuntu 22.04, the same verdicts ([run 47844115857](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47844115857)).*
- [x] 4. `portable/` unchanged; `tools/check_api.py` passes against `api/v1.0.0.txt`. *507 entries, 0 removed, 0 changed, 0 added. The release changes `version.h` to 1.1.0, its only line in `portable/`, as the API check requires of a release (the maintainer's decision of 2026-12-07).*
- [x] 5. A missing or slow peer fails the run cleanly (a test). *`tests/crane_mj_link.sh` (ctest `crane_mj_link`), with a kinematic peer of the standard library: no peer, a missing peer, one that stops answering (named timeout after 500 ms), one that exits; exit 6 and no verdict from the acceptance runner.*
- [x] 6. Docs: ARCHITECTURE §4.6's five points on what the port does not give an external engine, answered one by one; `docs/parameters.md`; `docs/bus-interface.md` unchanged. *ARCHITECTURE §4.6, "What an external physics engine needed from the port, and what v1.1 gave it"; `docs/parameters.md`, "Machine `crane_mj`" (the hold factor an Estimate); `docs/acceptance.md`, "The crane with MuJoCo".*

**Order.** open-tick v0.6, then this milestone (the hydraulic split first, byte-identical, then the external kind), then open-crane v0.2. Cut 2, the Level 1 board on `can0` against MuJoCo in real time, is open-crane v0.3.

---

## v1.2: Free operation, a cab on the bus

**Status:** done, released as `v1.2.0` (2026-12-08): [#97](https://github.com/Open-Heavy-Machinery/open-crank/pull/97); designed on 2026-12-08, with [open-crane](https://github.com/Open-Heavy-Machinery/open-crane) v0.4's virtual cab (its [ROADMAP](https://github.com/Open-Heavy-Machinery/open-crane/blob/main/ROADMAP.md)), which is still *(planned)*. All five exit criteria are met, on `vcan`; the board has not run free operation yet.
- **Stated limits and deviations from the specification:**
  - C1 to C8 were first written with 1100 ms, as if a lost lever were eased down; set to 100 ms before any run, because the controller acts on a lost lever at once (SR-42);
  - C7 and C8 grade the slew's spool against the hoist lever's freshness: the slew lever is not an observable (open-tick's 16 per table);
  - `oc_accept_stop()` ends the windows by writing into open-tick's oracle state (`until_ns`), a public field;
  - the cab's hand throttle and fault reset are not graded: the crane's table has no observable of OC_OPERATOR;
  - `version.h` changed to 1.2.0, its only line in `portable/`, as the API check requires of a release (the maintainer's decision of 2026-12-07).

**Goal.** A person operates the crane from a node of their own on the bus, a cab, with no script, while the oracle watches; when they stop, the run gives its verdict. Anyone can drive the crane with any CAN node that sends the documented messages: the controller already reads OC_CRANE_LEVERS and OC_OPERATOR from any source address, so nothing in `portable/` changes.

**In scope**

- **`--cab <address>`** on `open-crank-sil` and `open-crank-accept`, on `crane` and `crane_mj` only: the bench sends neither OC_CRANE_LEVERS nor OC_OPERATOR, and everything else it sends stays (OC_CRANE_SENSORS, the engines' frames). The cab, at that address, sends them. The address must not be the bench's (`0xFC`), the device under test's or an engine's.
- **The oracle reads the levers from the cab's address**, not from the bench's; the sensors still come from the bench. The crane's table reads no OC_OPERATOR field.
- **`scenarios/crane_mj/free_operation.csv`**: both engines started, a start pose and a hook (20 t on four falls, as `luff_down_overload` starts), no lever row, and an `end` at 10 minutes (an estimate of a demo's length). It runs on `crane_mj` with its peer and on `crane`.
- **Its criteria are only those that hold whatever the operator does**, written before building: Z1, Z2 and Z6 to Z10 of every crane scenario, unchanged, and C1 to C8, a spool away from 0 only while the cab's levers are fresh (SR-42: a lost lever acts at once). Z3 to Z5 grade a spool against a lever held still between steps, and are left out.
- **Ctrl+C ends a run with `--cab` cleanly:** every window is graded up to the last step that ran, and the verdicts are written. Without `--cab`, Ctrl+C still gives no verdict.

**Out of scope.** Any change to `portable/` or to a message on the bus; a key or engine start from the cab (the engines start from the scenario); the cab itself (open-crane v0.4); the in-memory runners, where no other node can be on the bus.

**Exit criteria**

- [x] 1. On `vcan`, a scripted cab (a test sender) drives the free scenario with the reference controller on `crane` and on `crane_mj` (the kinematic peer in the `vcan` jobs, MuJoCo's in the `crane_mj` job): the controller's spools follow its levers, the bench sends no OC_CRANE_LEVERS and no OC_OPERATOR, and the run, stopped with Ctrl+C, passes every criterion and writes its verdicts. *`tools/free_vcan_check.sh` with `tools/scripted_cab.py`, on all three: the luff and slew spools at their levers' 50 % and 40 %, in one share; every spool at 0 300 ms after the cab falls silent with the hoist held; 0 levers and 0 OC_OPERATOR from the bench; 15 of 15 criteria after Ctrl+C at about 17 s, the verdict file written ([run 47980250682](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47980250682), jobs `vcan demo (3/6)` and `crane_mj`).*
- [x] 2. Without a cab, the controller reads 0: every spool it sends is 0, and the run passes. *The same script, with nobody at the cab's address: every spool 0, 15 of 15 ([run 47980250682](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47980250682)).*
- [x] 3. C1 to C8 bite: a controller that keeps a lost lever, or eases it down, fails them (a mutant, checked by hand and recorded in the pull request). *Both mutants fail C2 at 13.21 s, `spool_hoist = -30, lever_hoist = gap` ([#97](https://github.com/Open-Heavy-Machinery/open-crank/pull/97)). They are not in `tools/accept_mutants.sh`, which runs in memory, where no cab can fall silent.*
- [x] 4. Every earlier trace is unchanged (CI's `traces` job); `portable/` is unchanged and `tools/check_api.py` passes against `api/v1.0.0.txt`. *CI's `traces unchanged versus the base branch` ([run 47980250682](https://github.com/Open-Heavy-Machinery/open-crank/actions/runs/47980250682)), and 58 runs of every machine but `crane_mj` byte-identical to `v1.1.1`'s build; `crane_mj`'s eight scenarios within their reference. 507 entries, 0 removed, 0 changed, 0 added; the release changes `version.h` only.*
- [x] 5. Docs: `docs/acceptance.md` ("Free operation"), `docs/bus-interface.md` (who sends the levers with a cab), the README. *[docs/acceptance.md](docs/acceptance.md#free-operation-v12), [docs/bus-interface.md](docs/bus-interface.md) (the cab as a node, in both node tables), README "Running on a virtual CAN bus".*

---

## v1.3: The LMB's cut held, and its LEDs on the board

**Status: done** (2026-12-08), released as `v1.3.0`. Not planned ahead: both came out of the demo's cut 1 on the board, with open-crane's virtual cab ([open-crane #14](https://github.com/Open-Heavy-Machinery/open-crane/pull/14)).
- **The cut held** (SR-43, [#101](https://github.com/Open-Heavy-Machinery/open-crank/pull/101)), in the form the maintainer chose on 2026-12-08: per movement, until its lever returns to the dead band; no hysteresis; the LMB's state left as the sensors say. H1 in `luff_down_held` fails the controller without it, in memory and on the board.
- **The LEDs** on the Level 1 board ([#100](https://github.com/Open-Heavy-Machinery/open-crank/pull/100)), so that a video shows the board is the controller.
- **Stated limits:** the oracle takes the reference controller's dead band (1 %) as the release threshold; at v1.3.0, `tools/accept_mutants.sh` had no hold mutant on MuJoCo, only `tools/mutation_check.sh`'s unit-test mutants (added after the release by [#104](https://github.com/Open-Heavy-Machinery/open-crank/pull/104): it fails H1 of `crane_mj/luff_down_held`); `version.h` changed to 1.3.0, as the API check requires of a release.

---

## Track R: Firmware in the loop in Renode (parallel)

**Goal.** Firmware in the loop inside CI: the board's firmware, run in an emulator, regulates the simulated engine.

**When.** A parallel track. It can be done at any time after v0.2.

**Where.** The virtual-time driver that steps the simulation in lockstep with the emulator is open-tick's (its Track R). This track keeps what is specific to the board: the G4 platform description and the comparison with the board's trace.

**In scope**

- For the G4: a platform description (`.repl`) of our own, using Renode's `CAN.STM32_FDCAN` model, the same one that `platforms/cpus/stm32l552.repl` uses. It is **assumed** to be the same IP as the G4's FDCAN; that still has to be verified.
- Fallback: an STM32H7 with `CAN.MCAN`, which Renode supports officially.
- A virtual-time driver that steps the bench in lockstep with the emulator.

**Exit criteria**

1. The trace in Renode matches the board's within the stated tolerance.
2. It runs headless in CI.

For anyone without a board, the free path is the SIL.

---

## Beyond 1.0

No commitment to dates.

- **Coupling with external 3D engines, in two phases**, in [open-crane](https://github.com/Open-Heavy-Machinery/open-crane), the family's MuJoCo crane (its [ROADMAP](https://github.com/Open-Heavy-Machinery/open-crane/blob/main/ROADMAP.md); planned on 2026-12-07):
  - **(a) visual only, one way:** open-crane v0.1 poses its model from this crane's joints, live from the bus (OC_CRANE_SENSORS, OC_CRANE_VALVES, EEC1) or from a trace. It listens and sends nothing, so it works the same in SIL and on the board, and it needs nothing new from open-crank or open-tick: the bus messages are part of the stable API since `v1.0.0`. Its model is LTM 1400-6.1 class, so a boom shorter than 14.8 m is clipped and flagged.
  - **(b) co-simulation, designed on 2026-12-07:** MuJoCo computes the crane's mechanics and the plant's hydraulics turn them into the torque on engine A, through the load port ([v1.1](#v11-the-external-load-mujocos-crane-behind-the-load-port-planned)), in lockstep over open-tick v0.6's link. Cut 1 is SIL at a fixed step, in CI (this v1.1, open-crane v0.2); cut 2 is the Level 1 board on `can0` against MuJoCo in real time at the 10 ms step, without the Tang's hard loop (open-crane v0.3).
  - **Deferred, not dropped (the maintainer, 2026-12-07):** a browser view with primitive shapes in open-rig, and a live bridge from open-tick (Track V), after (a).
- **Simulated engines whose signals the bridge reproduces and reconfigures:** the FPGA turns any plant's state into the signals its ECU expects, from the machine's profile.
- 3D machines, such as a crane in Gazebo or O3DE with ROS 2, in separate repositories: a bridge and a generic crane description, with no brand and no manufacturer meshes.
- Rule: every signal has exactly one owner, simulated or real.

---

## Backlog (not scheduled)

- Telematics: a device under test that listens to the bus and reports what it hears (after v1.0).
- Speed-dependent turbocharger model; full engine-torque-mode reporting (SPN 899).
- Aftertreatment (DOC, DPF, SCR) with soot and DEF dosing.
- Detailed thermal and air-path models.
- FMI/FMU export for co-simulation.
- Web dashboard (a trace viewer comes first).
- Python bindings for scripting scenarios.
- YAML plant profiles, loaded in `sim/` only.

## Public text to update

- open-crank's page on the organisation site ([open-heavy-machinery.github.io/open-crank](https://open-heavy-machinery.github.io/open-crank/)) follows the table at the top of this file, and the site's home page summarises it. Change them together.
- The organisation's mission, used in this README, the site and the organisation profile: "Open tools to practise and develop embedded control for machines you cannot keep at home, starting with heavy machinery."
- An earlier README said the plant "exposes crank and cam position, sensor and actuator interfaces". That describes v0.4; the current README marks Level 2 interfaces as planned. Any copy of the old text elsewhere should be corrected.
