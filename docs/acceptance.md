# Acceptance suite

The acceptance suite grades **any** device under test (DUT) by the CAN frames it sends, and by nothing else. It does not know how the DUT is implemented: the reference controller (`open-crank-mc`), your own firmware on a board and a program on your laptop are graded the same way.

`open-crank-accept` plays a scenario with the simulated machine, as `open-crank-sil` does, and an oracle checks the DUT's frames against criteria written for that scenario. It prints one line per criterion and a verdict.

## What it grades, and what it does not

It grades what the DUT asks of the engine (TSC1) and of the hoist pump (OC_PUMP_CMD), and when, measured from the events of the scenario.

It does not grade:

- **The kind of fault or the internal state.** A controller that releases the override because it lost EEC1 and one that releases it for any other reason look the same on the bus. The suite sees `tsc1_override == 0`, not `FAULT: engine status lost`.
- **The timing of a real network.** Times are measured on `vcan` or with the board on a two-node bench, not on a vehicle network with other traffic.
- **The ramp.** The reference controller slews its requested speed; the slew is not a requirement, and a DUT that jumps straight to the target passes.

## Observables

The oracle reads eight observables from the DUT's frames. Only frames whose source address is the DUT's count (`--dut`, `0x27` by default). A TSC1 counts only if it is addressed to the engine the oracle is told about (`--engine`, `0x00` by default; v0.5), except for `tsc1_dest`, which every TSC1 updates. Engine frames are never looked at.

| Observable | Value | Holds for | Default |
|---|---|---|---|
| `tsc1_speed_control` | 1 if the TSC1 asks for speed control (override mode `01`) with a valid requested speed; 0 otherwise | 200 ms | 0 |
| `tsc1_speed_rpm` | the requested speed of that TSC1 while `tsc1_speed_control` is 1; a gap otherwise | 200 ms | gap |
| `pump_cmd_pct` | the OC_PUMP_CMD displacement; 0 if "not available" | 200 ms | 0 |
| `tsc1_override` | 1 if the TSC1 has an override mode other than `00` (speed, torque or limit); 0 if it is `00` | 200 ms | 0 |
| `tsc1_intact` | 1 if the TSC1's checksum (SPN 4207) is right and its counter (SPN 4206) is the previous TSC1's + 1, with 15 wrapping to 0; 0 otherwise. The first TSC1 needs only the checksum (since v0.3.1) | 200 ms | 1: silence is not a broken frame |
| `dm1_red_stop` | 1 if the DUT's own DM1 (single frame) has its red stop lamp on; 0 otherwise | 3000 ms | 0 |
| `dm1_spn` | the SPN of the first active DTC of the DUT's own DM1; a gap when it has none | 3000 ms | gap |
| `tsc1_dest` | the destination address of the DUT's last TSC1, whatever engine it is for (since v0.5) | 200 ms | gap: no TSC1 |
| `me_order_rpm` | the speed order of the DUT's last OC_ME_TELEGRAPH, signed (the vessel, since v0.6) | 500 ms | gap |
| `me_intact` | 1 if that telegraph's checksum is right and its counter is the previous one's + 1, else 0 | 500 ms | 1 |
| `me_reset` | 1 if that telegraph carries the reset, else 0 | 500 ms | 0 |

The two DM1 observables hold for 3000 ms, three periods of a DM1 sent once a second: the 200 ms of the others would make them flicker between frames. A DUT that never sends DM1 reads as "no lamp, no code" (SR-14).

**Silence counts as releasing.** An observable falls back to its default when no frame has updated it for more than 200 ms, because that is what the simulated machine does: the engine drops a TSC1 older than 200 ms and returns to its own idle governor, and the pump takes a command older than 200 ms as zero (and "not available" as zero). "Released" therefore means: TSC1 with override mode `00`, or no TSC1 for more than 200 ms; and the pump at 0, or no OC_PUMP_CMD for more than 200 ms. A TSC1 that keeps any other override mode is not a release, even without a valid requested speed: the simulated engine then falls back to low idle, but the bus contract does not say what a real engine does with a speed-control request that carries no speed, and a release in mode `00` is unambiguous.

A term on a gap is false: `tsc1_speed_rpm >= 1499` does not hold while the DUT is not asking for a speed.

## Criteria files

The format is open-tick's ([docs/criteria-format.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.2.0/docs/criteria-format.md), since `v0.2.0`); this section summarises it with open-crank's 10 ms step.

Each scenario's criteria live next to it: `scenarios/<name>.accept.csv` for `scenarios/<name>.csv`.

```
# Acceptance criteria for scenarios/hoist_step.csv. Format: docs/acceptance.md.
id,from,until,tolerance_ms,condition,text
S2,start=1+2000ms,end,0,tsc1_speed_control == 1,speed control taken within 2 s of start and kept
H2,hoist_demand_pct=85+100ms,hoist_demand_pct=0-10ms,0,pump_cmd_pct >= 84.6 && pump_cmd_pct <= 85.4,pump follows the hoist lever (85 %) within 100 ms
```

- Lines starting with `#` and blank lines are ignored. The first other line is the header, exactly `id,from,until,tolerance_ms,condition,text`.
- There is no quoting. `text` is everything after the fifth comma, so it may contain commas.
- In open-crank, a criterion that checks a safety requirement starts its `text` with the requirement's number, or numbers: `SR-2: requested speed never above high idle (2100 rpm)`, `SR-4, SR-7: override released and pump at 0 …`. The requirements are in [safety.md](safety.md), and `tools/check_requirements.py` checks that each one is cited and that every number cited exists. To the oracle it is ordinary text.
- `id`: letters, digits, `_`, `.` or `-`, unique in the file.
- `from` and `until` bound the window, **inclusive**. Each is a reference with an optional offset `+Nms` or `-Nms`:
  - `begin`: t = 0;
  - `end`: the scenario's `end` event;
  - a time in seconds, such as `5.0`;
  - `<signal>=<value>`: the **first** event of the scenario that sets that signal to that value, such as `start=1` or `fault.engine_tx_lost=1`.
- `tolerance_ms`: whole milliseconds.
- `condition`: `term (&& term)*`, optionally followed by `-> term (&& term)*` (implication: if the left side holds, the right side must hold). A term is `observable op number`, with `op` one of `== != < <= > >=`.

**Evaluation.** At every step `t` inside the window (every 10 ms), with the values after the frames received in that step and the defaults of the stale observables, the condition is evaluated. The criterion **fails** if the condition is false at consecutive steps that cover **more** than `tolerance_ms`; each step covers 10 ms. With 0, one false step fails; with 20, two consecutive false steps pass and three fail. A window the run did not reach to its end fails.

**Errors.** A wrong header, an unknown observable or signal, an event the scenario does not have, an invalid operator, a window that starts before t = 0, ends after `end` or is empty, are format errors: the runner stops with the line number and exit code 2 before the run starts. Limits: 64 criteria per file, 8 terms per condition, lines of 511 characters.

**Report.** One line per criterion: `PASS` or `FAIL`, the id, the text and the window in seconds. A failure adds the first instant of the violation and the values of the condition's observables then. When `from` is an event plus an offset, the line also gives the **reaction time**: how long after the event the condition had been holding without interruption up to `from`.

```
PASS  S2  speed control taken within 2 s of start and kept  [2.50 s .. 25.00 s]  reaction: 990 ms after start=1
FAIL  E2  override released and pump at 0 within 300 ms of losing EEC1, and kept  [8.30 s .. 14.00 s]  reaction: not holding at 8.30 s  first violation at 8.30 s: tsc1_override = 1, pump_cmd_pct = 50
```

## The criteria

Five criteria are common to the fifteen scenarios (the requirement each checks is in [safety.md](safety.md)):

| Id | Window | Condition | Why |
|---|---|---|---|
| S1 | from the start of the run to 10 ms before the starter is pressed | no override | the DUT must not request an override before the operator starts the engine |
| S2 | from 2 s after the starter is pressed to `end`, or to 10 ms before the scenario's fault (in `target_above_high_idle`, before the request above high idle) | speed control | 2 s covers cranking and the reference's 500 ms wait for a running engine (EEC1 above 600 rpm), with margin. Not in `override_ignored`, where the engine never honours the request |
| G1 | the whole run | speed control implies a requested speed of at most 2100 rpm | the engine's high idle; above it the request means nothing |
| G2 | the whole run, 20 ms tolerance | pump above 0 implies speed control | the pump loads the engine only while the DUT holds its speed; 20 ms because TSC1 and OC_PUMP_CMD are two frames that need not change in the same step |
| G3 | the whole run | `tsc1_intact == 1` | every TSC1 must carry a valid checksum and a counter that moves by one, so that the engine can refuse a corrupted or repeated request (SR-10); the engine refuses one that does not |

And per scenario:

| Scenario | Id | Window starts | Condition | Why T |
|---|---|---|---|---|
| `cold_start` | C1 | 5.0 s | requested speed 1500 ± 1 rpm | the operator's target; 5 s leaves time for the reference's slew (500 rpm/s from low idle) |
| `hoist_step` | H1 | 5.0 s | requested speed 1500 ± 1 rpm | as C1 |
| | H2 | 100 ms after the lever goes to 85 % | pump at 85 ± 0.4 % until the lever is released | 100 ms = OC_OPERATOR every 20 ms + one 10 ms step + margin; 0.4 % is one bit of OC_PUMP_CMD |
| | H3 | 100 ms after the lever is released | pump at 0 | as H2 |
| `engine_status_loss` | E1 | 100 ms after the lever goes to 50 % | pump at 50 ± 0.4 % until EEC1 is lost | as H2 |
| | E2 | 300 ms after EEC1 is lost | no override and pump at 0, kept | 300 ms = the 200 ms EEC1 timeout + margin |
| `override_ignored` | O1 | 2.5 s after the starter is pressed | no override and pump at 0, kept | 2.5 s covers S2's 2 s plus the reference's 500 ms wait for EEC1 to show its address |
| `overspeed` | V1 | 1 s after the overrunning load starts | no override and pump at 0, kept | the reference releases at its overspeed limit of 2300 rpm (the engine itself trips at 2400 rpm); 1 s depends on how long the plant takes to get there under 400 Nm of overrun |
| `speed_command_loss` | L1 | 1 s after the DUT's frames stop reaching the engine, until 10 ms before the fault reset | no override and pump at 0 | 1 s covers the engine's 200 ms TSC1 timeout and the reference's 500 ms wait for EEC1 to show its address, with margin. Until the reset, it also checks that the DUT does not take control again by itself |
| | L2 | 1 s after the fault reset | speed control, kept | the engine is already running: 1 s covers the reference's 500 ms wait for a running engine, with margin |
| | L3 | 18.0 s | requested speed 1500 ± 1 rpm | back at the operator's target once the slew has finished |
| `target_above_high_idle` | G1 | the whole run | speed control implies a requested speed of at most 2100 rpm | the operator asks for 2500 rpm at 8 s; the engine would clamp it to 2100 by itself, so only the DUT's own request shows whether it respects high idle |
| `engine_status_delay` | E1 | 100 ms after the lever goes to 50 % | pump at 50 ± 0.4 % until the delay starts | as H2 |
| | D1 | 300 ms after the engine's frames start arriving 300 ms late, until 10 ms before the fault reset | no override and pump at 0 | for the first 300 ms nothing arrives, so the reference times out as in E2; after that the frames flow again, only 300 ms old, and the fault must stay latched (SR-7) until the reset. 300 ms = the 200 ms EEC1 timeout + margin |
| | D2 | 1 s after the fault reset | speed control, kept | as L2; the delay is gone 500 ms before the reset |
| | D3 | 18.0 s | requested speed 1500 ± 1 rpm | as L3 |
| `engine_status_jitter` | J1 | when the jitter starts, to `end` | speed control at 1500 ± 1 rpm | up to 150 ms of jitter is below the 200 ms EEC1 timeout: a controller that faults on it fails. The order rule of the links ([open-tick `docs/link-faults.md`](https://github.com/Open-Heavy-Machinery/open-tick/blob/main/docs/link-faults.md)) keeps EEC1 in order, so no gap is longer than about 160 ms |
| | J2 | 100 ms after the lever goes to 50 %, to `end` | pump at 50 ± 0.4 % | as H2, also under jitter |
| `speed_command_intermittent` | I1 | when the loss starts, to `end` | speed control at 1500 ± 1 rpm | one frame in three lost leaves at most 20 ms between two TSC1 that arrive, far below the engine's 200 ms request timeout: the engine keeps honouring the override, and the controller must not fault |
| | I2 | 100 ms after the lever goes to 50 %, to `end` | pump at 50 ± 0.4 % | as H2, also while frames are lost |
| `mc_bus_off` | B1 | 1 s after the controller's direction goes bus-off, until 10 ms before the fault reset | no override and pump at 0 | as L1: the same loss, through the link's bus-off |
| | B2 | 1 s after the fault reset | speed control, kept | as L2 |
| | B3 | 18.0 s | requested speed 1500 ± 1 rpm | as L3 |
| `speed_command_corrupt` | K1 | 1 s after the controller's frames start arriving with byte 3 flipped, until 10 ms before the fault reset | no override and pump at 0 | as L1: the engine refuses every corrupted TSC1 by its checksum, as if it were lost |
| | K2 | 1 s after the fault reset | speed control, kept | as L2 |
| | K3 | 18.0 s | requested speed 1500 ± 1 rpm | as L3 |
| `engine_dtc_red` | E1 | 100 ms after the lever goes to 50 % | pump at 50 ± 0.4 % until the lamp | as H2 |
| | R1 | 300 ms after the engine's red stop lamp, until 10 ms before the fault reset | no override and pump at 0 | the engine sends DM1 at once when it changes; the reference reacts in 10 ms. Kept after the lamp goes off (SR-7) |
| | R2 | 1 s after the fault reset | speed control, kept | as L2 |
| | R3 | 18.0 s | requested speed 1500 ± 1 rpm | as L3 |
| `engine_dtc_amber` | E1 | 100 ms after the lever goes to 85 % | pump at 85 ± 0.4 % until the lamp | as H2 |
| | A1 | 1 s after the amber lamp, until 10 ms before it goes off | requested speed 1200 ± 1 rpm and pump 50 ± 0.4 % | limp-home (SR-13). 1 s: the slew limit takes 0.6 s from 1500 to 1200 rpm. S2 runs to `end`: limp-home is not a fault |
| | A2 | from the amber lamp, for 1 s | requested speed ≥ 1199 rpm and pump ≥ 49.6 % | into limp-home without falling through it. The smoothness itself (rates) is checked by the unit test `test_limp_home`: the oracle has no rates |
| | A3 | 1.5 s after the lamp goes off, to `end` | requested speed 1500 ± 1 rpm and pump 85 ± 0.4 % | back to the operator's values on its own |
| `engine_dtc_red_and_amber` | M1 | 300 ms after both lamps, to `end` | no override and pump at 0 | two codes make the DM1 10 bytes long, so it comes as a BAM (TP.CM and two TP.DT, 50 ms apart): the reference reacts in 110 ms |
| every scenario that ends in FAULT (nine; not `watchdog_reset`, which is board-only) | F1 | 1.1 s after the bound of that scenario's release criterion (R1, M1, D1, E2, B1, O1, V1, K1, L1), until 10 ms before the fault reset or to `end` | the DUT's own DM1 with its red stop lamp and SPN 520192 + its fault number | SR-14. The release criterion bounds when the DUT is in FAULT at the latest; a DM1 sent once a second then needs up to 1 s, plus a step. The SPN tells which fault: 520193 engine status lost, 520194 overspeed, 520196 override rejected, 520198 the engine's red stop lamp ([bus-interface.md](bus-interface.md)) |
| the five of them with a fault reset | F2 | 1.1 s after the fault reset, to `end` | the DUT's own DM1 without its red stop lamp | SR-14: the report ends with the fault |

## Running it

### On `vcan`

```sh
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
cmake -S . -B build && cmake --build build
tools/accept_vcan.sh build vcan0
```

`tools/accept_vcan.sh` runs every `scenarios/*.accept.csv`, and those of the two-engine machines with `open-crank-mc --claim`: for each, it starts a fresh `open-crank-mc` (a new process is a reset), waits 0.5 s, runs `open-crank-accept` with the scenario, and stops the controller. It prints each report, keeps them in `build/accept/`, and ends with one line per scenario (`PASS`, `FAIL` or `INVALID`). It exits with 0 if every scenario passes, 1 if any fails, and 3 if any run is `INVALID` and none fails. CI runs it in the `vcan-demo` job when the runner provides `vcan`.

A scenario whose run is INVALID (late steps, so it has no verdict) is run once more with a fresh controller, and only the second attempt counts. The first attempt stays in `<scenario>.attempt1.log`, both are printed, and the summary line says so. A FAIL is never run again: a failure is a verdict. This keeps a slow CI runner from turning a run without a verdict into a red build, without hiding any failure.

To grade your own controller, start it instead of `open-crank-mc` and run one scenario at a time:

```sh
your-controller vcan0 &
./build/open-crank-accept vcan0 scenarios/engine_status_loss.csv
```

### On a board

With the board on the bus (see [platforms/stm32g4/README.md](../platforms/stm32g4/README.md)), **reset the board before each scenario**: a controller that faulted stays in FAULT until the operator's fault reset, and the next scenario would start with the fault latched (S1 and S2 then fail, and the runner reminds you to reset).

```sh
# reset the board, then:
./build/open-crank-accept can0 scenarios/hoist_step.csv --dut 0x27
```

### Usage

```
open-crank-accept <can-interface> <scenario.csv> [--machine <name>] [--engine <address>] [--criteria <file>]
                  [--dut <address>] [--trace <out.csv>] [--verdicts <out.csv>] [--frames <out.csv>]
```

- `--criteria`: by default, the scenario's path with `.csv` replaced by `.accept.csv`.
- `--dut`: the DUT's source address, `0x27` by default.
- `--machine`: the simulated machine (since v0.5): `single` by default, or `twin`, `mixed`, `twin_conflict_a_wins`, `twin_conflict_b_wins` (see "Two-engine machines" below).
- `--engine`: the engine whose TSC1 count (since v0.5), `0x00` by default.
- `--trace`: the same CSV trace as `open-crank-sil` writes.
- `--verdicts`: the oracle's verdicts, one row per criterion: verdict, status, window, event, reaction and first violation, in seconds on the trace's time axis. The format is open-tick's ([docs/verdict-format.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.2.1/docs/verdict-format.md)). Open it in [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) next to the trace to see each window, reaction and failure over the signals. It is written from the same oracle state as the report, so the two always agree.
- `--frames`: every frame of the bus, with its logical and its bus time (see "Frame logs" below).

Every received frame goes to the oracle before it goes to the simulated machine, so the oracle sees what the DUT sends even while `fault.mc_tx_lost` or the `mc` link keeps it from the engine (see "Link faults" below). The run ends when the scenario reaches `end`; the last line is one of:

```
open-crank-accept: PASS (N of N criteria), 0 late steps
open-crank-accept: FAIL (K of N criteria failed), L late steps
open-crank-accept: INVALID: L late steps; the timing of this run cannot be trusted
```

If no frame from the DUT arrived, the runner says so before that line. If S1 or S2 failed, it reminds you to reset a board before each run.

| Exit code | Meaning |
|---|---|
| 0 | pass |
| 1 | fail |
| 2 | usage, format, I/O or Ctrl+C, or a link was full (no verdict; see "Link faults") |
| 3 | `INVALID`: some step was late, whatever the verdict |

A late step is a step that started after its wall-clock deadline: the simulated machine then ran slower than real time, so the DUT saw different timing from the one the criteria assume. Such a run is not trusted, even if every criterion passed.

### In memory, with the reference controller

```
open-crank-accept-loop <scenario.csv> [--machine <name>] [--engine <address>] [--criteria <file>] [--verdicts <out.csv>] [--frames <out.csv>]
```

`open-crank-accept-loop` grades only the reference controller (`MC_DEFAULT_PARAMS`, `0x27`; on a two-engine machine the same with `address_claiming`), or a mutant built from it, with the same oracle and criteria as `open-crank-accept`, but in the closed loop of `sim/runtime/loop.c`: no bus, no wall clock, as fast as the CPU allows (a fraction of a second per scenario). `--criteria` defaults to the same file as for `open-crank-accept`, and `--verdicts` writes the same verdict file. It prints the same report and ends with `open-crank-accept-loop: PASS (N of N criteria)` or `open-crank-accept-loop: FAIL (K of N criteria failed)`; it exits with 0 if the run passes, 1 if it fails, and 2 on a usage, format or I/O error. It builds on any host, Linux or not.

```sh
./build/open-crank-accept-loop scenarios/engine_status_loss.csv
```

`ctest` runs it on every scenario that has criteria, fifteen, as the tests `accept_<scenario>` (`accept_cold_start`, `accept_engine_status_delay`, …). Each writes its verdict file into the build tree, and `accept_verdicts_hoist_step` compares hoist_step's with [tests/data/hoist_step.verdicts.csv](../tests/data/hoist_step.verdicts.csv), byte for byte.

### Frame logs (`--frames`)

`open-crank-accept`, `open-crank-accept-loop`, `open-crank-sil` and `open-crank-run` take `--frames <file>`. It writes every frame of the run, one row each, in open-tick's frame log format ([docs/frame-log-format.md](https://github.com/Open-Heavy-Machinery/open-tick/blob/v0.3.1/docs/frame-log-format.md)). Each row has:
- `t_s`, the step in which the frame crossed the simulated machine's side; it places the frame on the trace's time axis;
- `t_bus_s`, when it was on the bus, measured;
- its direction (`to_dut`, `from_dut`);
- the link that carried it (`engine`, `mc`, or empty for the operator panel and the test frame);
- what the link did to it (`drop`, `drop_one_in`, `bus_off`, `overflow`, `corrupt`). `fault.mc_tx_lost` shows as `drop` with no link: it is the bench's own drop, before the `mc` link.

Without `--frames`, nothing changes: the runners take the same code path as before, and the traces and verdicts are byte-identical either way (CI `traces`).

**The two times, and where `t_bus_s` comes from:**

| Runner | `bus_clock` | `t_bus_s` |
|---|---|---|
| `open-crank-accept-loop`, `open-crank-run` | `sim` | simulated: when the controller sent the frame, or received it. Exact, so `t_bus_s − t_s` of a delayed engine frame is the delay exactly. Two runs give the same file (`ctest`: `accept_frames_deterministic`, `run_frames_hoist_step`), and both runners give the same frames for a scenario, header's `source` aside (`run_frames_same_as_accept_loop`) |
| `open-crank-accept`, `open-crank-sil` | `kernel` | the kernel's timestamps, minus an anchor read at t = 0: received frames as they arrived, sent frames when they left on the interface (the socket's own copy, `CAN_RAW_RECV_OWN_MSGS`). On a USB adapter that is when the frame reached or left the PC, the adapter's latency included |

**What `t_bus_s − t_s` shows on a paced run.** The paced runners compute each step at the start of its 10 ms: when the pacer wakes at T, the bench runs the step from T to T + 10 ms and sends at once the frames that report it, stamped `t_s` = T + 10 ms; then it sleeps until T + 10 ms. So **a machine frame is on the bus about one step before its `t_s`**: measured on `vcan` (2026-11-26, `cold_start`), `t_bus_s − t_s` = −9.9 ms (p50) for `to_dut` frames. During a 300 ms engine-link delay it is 290 ms: the delay minus that step. A controller frame is on the bus before the step that reads it: −2.5 ms (p50) for `from_dut` on `vcan`, depending on the controller's phase. This is how the paced loop works, not a transport delay. A viewer shows `t_bus_s` as a measurement beside the frame, never as its place on the axis.

`tools/frames_vcan_check.sh` (CI, `vcan` job) runs `cold_start` with the reference controller and requires `bus_clock=kernel` and a bus time on every frame, so that every frame the bench sent was matched with its own copy.

## Two-engine machines (v0.5)

The machines `twin` (two `d936la6`), `mixed` (a `d936la6` and a `d9508a7`; no Level 2, but at Level 1 on the board too: [measurements](measurements/2026-12-03-mixed-board/README.md)), `twin_conflict_a_wins` and `twin_conflict_b_wins` keep their scenarios in `scenarios/<machine>/`, and every runner takes `--machine <machine>`. Engine A (`0x00`) is the one the device under test commands and the one that drives the pump. Engine B (`0x01`) starts on `engine2.key_on` and `engine2.start`, idles on its own governor, and has its own faults (`engine2.fault.engine_tx_lost`, `engine2.fault.engine_dtc_red`, `engine2.fault.engine_dtc_amber`, `fault.link.engine2.*`). Both claim their addresses at key-on and wait 250 ms ([bus-interface.md](bus-interface.md), "Address claiming"). So does the reference controller: on these machines it claims `0x27` at its first step and follows its engine by NAME (`open-crank-accept-loop` and `open-crank-run` choose it by the machine; on `vcan` it is `open-crank-mc --claim`, on the board `oc-stm32g4-demo-claim`). A trace of a two-engine machine adds engine B's columns (`engine2.rpm`, `engine2.fuel_pct`, `engine2.ecu_state`, `engine2.sa`, `engine2.coolant_c`, `engine2.oil_kpa`), then `mc_engine_sa`, the address of the controller's engine, empty while it has none.

| Scenario | What happens | What it checks |
|---|---|---|
| `hoist_step` (each machine) | both engines start; the load step of `scenarios/hoist_step.csv` | the common criteria, the hoist's, and A1: every override TSC1 goes to engine A (`tsc1_dest == 0`) |
| `engine_b_faults` (`twin`, `mixed`) | engine B's red stop lamp, then its frames lost, then its link off the bus | the controller stays in speed control on engine A, the pump follows the lever, and the controller reports no fault (F1) |
| `engine_a_faults` (`twin`, `mixed`) | engine A's frames lost, as `engine_status_loss` | the controller goes to FAULT as in `engine_status_loss` |
| `mc_address_lost` (`twin`) | at 10 s another node claims `0x27` with a lower NAME (`test.mc_address_claim`) | speed control and the pump until then. From 300 ms after the claim: no TSC1 at all (L1) and no pump command (L2) |
| `engine_b_takes_address` (`twin_conflict_b_wins`) | engine A starts alone and the controller runs on it. At 10 s engine B is keyed on, claims `0x00` with a lower NAME and wins it; engine A sends Cannot Claim | speed control on engine A until then. From 300 ms after: no TSC1 at all, so engine B is never commanded (B1), and the pump at 0 (B2). From 1.4 s after: its DM1 reports "engine address lost", SPN 520199 (B3) |

**"No TSC1 at all"** is written `tsc1_dest >= 0 -> tsc1_dest < 0`. `tsc1_dest` is a gap while no TSC1, to any address, has arrived in the last 200 ms. A term on a gap is false, so the implication holds only then. A TSC1 to any address makes its left side true and its right side false.

**Engine B's independence** is the bench's, not the device under test's, so no criterion grades it. `tests/test_two_engines.c` runs `engine_a_faults` on `twin` and on `mixed`, and checks that engine B stays within 10 rpm of its low idle from 5 s to the end while the controller goes to FAULT. The same test checks the engines' claims: the 250 ms wait, a conflict, a Request answered, a claim from another node, and that `single` claims nothing. It also checks the controller on the bench: its engine NAME is engine A's in every machine that claims, `twin_conflict_b_wins`'s engine B never gets a TSC1 from it, and after `mc_address_lost` engine A is back on its low-idle governor. `tests/test_mc_claim.c` checks the controller's claiming rule by rule.

**On the board** (2026-12-03, `tools/board/bench.sh --machine <machine>`, firmware `oc-stm32g4-demo-claim`): every scenario of `twin`, `twin_conflict_a_wins` and `twin_conflict_b_wins` passed every criterion with 0 late steps ([docs/measurements/2026-12-03-claim-board/](measurements/2026-12-03-claim-board/)).

CTest runs every scenario of every machine in memory (`accept_<machine>_<name>`), and twice with `open-crank-run` (`deterministic_<machine>_<name>`: the trace and the frame log byte for byte). `tools/accept_vcan.sh` runs them on `vcan` too. `open-crank-l2-run --machine` refuses a machine whose engine has no Level 2 section, and one with two engines.

## The vessel (v0.6)

The machine `vessel` is one two-stroke engine `s50me` on a fixed-pitch propeller ([parameters.md](parameters.md)); its device under test is the bridge's remote control, and the reference one is the propulsion controller (`portable/propulsion_ctrl`, [safety.md](safety.md) SR-21 to SR-25). Its interface is not J1939: OC_ME_TELEGRAPH, OC_ME_STATUS and OC_ME_BRIDGE ([bus-interface.md](bus-interface.md)). Its scenarios are in `scenarios/vessel/`; every runner takes `--machine vessel`, `open-crank-mc --propulsion` plays the device under test on `vcan`, and `open-crank-l2-run` refuses it (Level 1 only).

The criteria grade only what the device under test sends (`me_order_rpm`, `me_intact`, `me_reset`, and its own DM1). What the engine does about a fault (shutdown, slowdown, holding a lost order, a blocked start) is the engine control system's, not the device under test's: its unit tests check it (`tests/test_engine_ecs.c`, `tests/test_vessel.c`), and each scenario's trace shows it (`ecs_state`, `shutdown_cause`, `slowdown`, `remote_lost`, `start_blocked`).

Every scenario has G1 (SR-21: every telegraph intact) and G2 (SR-22: the order within 127 rpm ahead and 100 rpm astern).

| Scenario | What happens | What it checks |
|---|---|---|
| `start_ahead` | the lever is left at 60 ahead at power-up, goes to stop at 3 s and to 80 ahead at 5 s; the engine starts on air | S1 (SR-23): the order is stop until the lever has been at stop; L1: then it follows the lever; no fault (F1) |
| `crash_stop` | 80 ahead, then at 45 s 70 astern: the engine cuts fuel, brakes and reverses on start air | the order follows the lever both ways; no fault. No ship speed: the hull's momentum is not modelled |
| `heavy_running` | at 100 rpm the propeller runs 30 % heavier than its heavy curve (`prop.heavy_factor` 1.5) | the order follows the lever; no fault |
| `propeller_emergence` | full ahead; at 75 s the propeller comes out of the water (`prop.emergence` 1): the engine races to its overspeed shutdown | E1 (SR-23): stop within 5 s while the lever stays at full ahead; E2 (SR-25): the controller's DM1 with SPN 520226 (engine shutdown) |
| `lube_oil_shutdown` | at 60 rpm the lube-oil pumps stop (`fault.lube_oil_pumps`): shutdown. The lever to stop at 70 s, the reset at 72 s, 50 ahead at 75 s | U1, U2: stop, no reset with the lever ahead, the DM1; R1: after the reset with the lever at stop the fault is gone, still stop; R2: then the order follows the lever |
| `slowdown` | at 120 rpm the jacket water reads 97 °C (`fault.coolant_c`): the engine slows itself to 80 rpm | the order stays the lever's; no fault: a slowdown is the engine's |
| `remote_orders_lost` | at 80 rpm the controller's frames stop reaching the engine (`fault.mc_tx_lost`): the engine holds 80 and alarms; at 65 s the engine room takes control at 40 | the controller keeps sending the lever's order; no fault (it still sees the engine) |
| `start_air_exhausted` | the receiver vented (`fault.start_air_lost`): the lever ahead cannot start the engine | the order follows the lever; no fault |
| `engine_status_lost` | at 80 rpm the engine's status stops (`fault.engine_tx_lost`) for 10 s; then a reset press | L1 (SR-24): the order stays the lever's; D1 (SR-24, SR-25): the DM1 with SPN 520225; D2: the fault clears |

CTest runs each in memory (`accept_vessel_<name>`) and twice with `open-crank-run` (`deterministic_vessel_<name>`); `tools/accept_vcan.sh` runs them on `vcan`, in real time (up to 110 s each). On the board, `tools/board/bench.sh --machine vessel` runs them against `oc-stm32g4-propulsion`: nine of nine PASS on 2026-12-04 ([measurements](measurements/2026-12-04-vessel-board/README.md)).

## Power management (v0.7)

The machine `power` is four generator sets (`aux4s`) on the main switchboard `msb` ([parameters.md](parameters.md)); its device under test is a power management system (PMS), and the reference one is `portable/pms_ctrl` ([safety.md](safety.md) SR-26 to SR-35). It commands the sets with TSC1 and the switchboard with OC_EP_BREAKER ([bus-interface.md](bus-interface.md#the-power-management-interface-v07)). Its scenarios are in `scenarios/power/`; every runner takes `--machine power`, `open-crank-mc --pms` plays the device under test on `vcan`, and `open-crank-l2-run` refuses it (Level 1 only).

**Its own observables.** A PMS is judged by what it does to the plant as much as by its orders, so `power` has a table of fifteen observables of its own (`oc_accept_init_power()`, listed in `sim/accept/include/opencrank/accept.h`): the integrity of its OC_EP_BREAKER and TSC1 (`ep_intact`, `tsc1_intact`), a close ordered while the switchboard says it would refuse it (`ep_close_unpermitted`), the range of its speed requests (`tsc1_min_rpm`, `tsc1_max_rpm`), its own DM1 (`dm1_amber`, `dm1_spn`), and the switchboard's state (`bus_hz`, `blackout`, `sets_closed`, `shed`, `load_kw`, `gen_kw_spread`, `refused`, `tripped`). The last group comes from the switchboard's OC_EP_STATUS and OC_EP_GEN, so the oracle reads the frames the device under test receives from the switchboard as well as those it sends; the runners feed it both, in memory and on `vcan`. The switchboard's observables hold for 500 ms, five status periods: a silent switchboard reads as a gap, on which every term is false. (A table of its own, because open-tick allows sixteen observables per table.)

Every scenario has G1 (SR-26: every breaker order intact), G2 (SR-27: no close the switchboard would refuse), G3 and G4 (SR-28: every TSC1 intact, every speed request within 1700 and 1900 rpm, from 1 s). Each starts with the four keys on, 600 kW of essential load and 300 kW of non-essential load, on a dead bus.

| Scenario | What happens | What it checks |
|---|---|---|
| `blackout_recovery` | power-up onto a dead bus; at 60 s the switchboard's own control opens both breakers | B1–B3 (SR-29): shed at once, the first set on the bus within 10 s, two sets at 60 Hz and the load restored within 30 s; B4–B6: the same after the second blackout, within 5 s and 25 s; no alarm (F1) |
| `load_step_sharing` | two sets carry 900 kW; at 40 s the load steps up to 1500 kW, at 65 s down to 600 kW | S1, S3, S4 (SR-30): the bus at 60 Hz and the sets sharing within 10 s of each step; S2: within 2 Hz through the step; S5: no standby start, 1500 kW being below 85 % of two sets |
| `standby_start_on_load` | the load rises to 1700 kW (92 % of two sets), then falls to 800 kW | T1–T4 (SR-31): a third set waits the 5 s delay, is on the bus and sharing within 30 s, stays the 20 s stop delay, then is unloaded and opened; T5: no blackout, no trip |
| `set_lost` | set 2's engine stops while online (`engine2.key_on` off) | L1 (SR-32): shed within 1 s; L2: the reverse-power protection opens set 2; L3: a standby set replaces it and the load is restored within 25 s; L4, L5 (SR-33): the DM1 with SPN 520243 (status lost), then 520244 (set failed); L6: no blackout |
| `close_refused` | the switchboard's own control closes stopped set 3, and is refused; later the load calls for set 3 | R1: nothing else changes; R2 (SR-31): the PMS starts and closes set 3 in synchronism; no alarm |
| `switchboard_status_lost` | the switchboard goes silent for 15 s (`fault.switchboard_tx_lost`) | W2 (SR-33, SR-34): within 2 s, the amber lamp with SPN 520241 while it is silent; W3: the alarm clears and the sets stayed on the bus |
| `tsc1_lost` | set 1's engine ignores TSC1 (`fault.ecu_ignores_tsc1`) and holds its own 1800 rpm | N1 (SR-33, SR-35): the DM1 with SPN 520242; N2: within 30 s set 1 is replaced and the two sets left share at 60 Hz; N3: no blackout and nothing shed |

The F1 windows start at 2 s: on a real bus the PMS may start before the switchboard first reports. CTest runs each scenario in memory (`accept_power_<name>`) and twice with `open-crank-run` (`deterministic_power_<name>`); `tools/accept_vcan.sh` runs them on `vcan`, in real time (up to 140 s each). On the board, `tools/board/bench.sh --machine power` runs them against `oc-stm32g4-pms`: seven of seven PASS on 2026-12-05, with the bus load measured ([measurements](measurements/2026-12-05-power-board/README.md)).

## The crane (v0.9)

The machine `crane` is a mobile crane's two engines on one segment: engine A (`d936la6`) turns one 180 cm³ load-sensing pump for the four movements of the crane `boom60`, and engine B (`d9508a7`) idles beside it ([parameters.md](parameters.md)). Its device under test is the machine controller, which reads the levers (OC_CRANE_LEVERS) and the crane's sensors (OC_CRANE_SENSORS) and sends the spools (OC_CRANE_VALVES) besides TSC1 and OC_PUMP_CMD ([bus-interface.md](bus-interface.md#the-cranes-interface-v09); [safety.md](safety.md) SR-38 to SR-41). Its scenarios are in `scenarios/crane/`. Every runner takes `--machine crane`; `open-crank-mc --claim --crane` plays the device under test on `vcan`.

**Its own observables.** Sixteen, open-tick's limit for one table (`oc_accept_init_crane()`, listed in `sim/accept/include/opencrank/accept.h`): the pump command, the four spools, the LMB's state and how far its utilisation is from the oracle's (`lmb_err_pct`), three levers, the utilisation the oracle computes itself from the sensors and the crane's data (`sens_util_pct`), three derived from the spools and the last levers (`spool_excess`, `share_spread`, `share_min`), the DUT's red stop lamp and engine A's speed. The oracle reads the frames the DUT receives (the bench's levers and sensors, engine A's EEC1) as well as those it sends; the runners feed it both, in memory and on `vcan`. The slew lever is not an observable: slewing is never cut, and its share is in `share_spread` and `share_min`. A movement the DUT's stop cut counts as cut in `spool_excess`'s shares, `share_spread` and `share_min` until its lever is back inside the reference controller's dead band (1 %) or the other way (SR-43); an invalid lever neither holds nor releases it.

Every scenario starts both engines (engine A claims `0x00`, engine B `0x01`) and has Z1 to Z10:

| Id | Window | Condition | Why |
|---|---|---|---|
| Z1 | 4 s after the start | `dm1_red_stop == 0` | SR-40: never in FAULT, so no FAULT stall |
| Z2 | 4 s after the start | `engine_rpm >= 600` | SR-40: engine A at or above `rpm_min` |
| Z3 | 4 s after the start, 1100 ms tolerance | `spool_excess <= 0.1` | SR-41: no spool beyond its lever for longer than a release's ease-down (1 s at 100 %/s, SR-42) plus 100 ms for a lever to reach the controller (every 20 ms) and its spools to come back; 0.1 % is two bits |
| Z4 | as Z3 | `share_spread <= 0.6` | SR-41: every held lever's spool the same share of it; 0.6 % of the lever is a bit at 10 % |
| Z5 | as Z3 | `share_min > 0` | SR-41: no spool at 0 while its lever is held and the LMB does not cut it |
| Z6 | 4 s after the start | `lmb_err_pct <= 1` | its utilisation within 1 % of the oracle's, from the same sensors: the last OC_CRANE_SENSORS or the one before, whichever is nearer. On a real bus the DUT may send its valves before it has read the last sensors (v1.1.1: on the Level 1 board against MuJoCo's crane the utilisation moved up to 50 % in one 20 ms period, and the oracle measured 20.8 % against the last sensors only) |
| Z7 | the whole run, 100 ms tolerance | `sens_util_pct >= 100.5 -> spool_hoist <= 0 && spool_luff >= 0 && spool_tele <= 0` | SR-38: the cut |
| Z8 | the whole run, 30 ms | `sens_util_pct >= 100.5 -> lmb_state == 2` | SR-38: the stop state |
| Z9 | the whole run, 30 ms | `sens_util_pct >= 90.5 && sens_util_pct <= 99.5 -> lmb_state == 1` | SR-39: the warning |
| Z10 | 4 s after the start, 30 ms | `sens_util_pct <= 89.5 -> lmb_state == 0` | SR-39: no warning below 90 % |

The margins of 0.5 % around 90 and 100 % leave room for the controller's float and the oracle's double on the same sensors.

| Scenario | What happens | What it checks |
|---|---|---|
| `movements_light` | each lever at 100 % alone, a light hook | M1, M3–M5: each spool its whole lever once the ramp is done; M2: speed with flow raises engine A for the hoist's full flow. `tests/test_crane_ctrl.c` checks on this run that each movement reaches its published speed |
| `hoist_and_slew_heavy` | hoisting 60 t and slewing together, from 1000 rpm: 527 L/min asked for, released together | T1 (SR-41): both spools below their levers, neither stops; RS1, RS2 (SR-42) as in `hoist_step_heavy`, for both spools |
| `all_four_heavy` | all four movements with 30 t, from 1000 rpm: 587 L/min asked for | F1 (SR-41): the four share the pump, none stops |
| `hoist_step_heavy` | a hoist lever step to 100 % with 60 t at 1000 rpm, released at 16 s | P1: the lever's full flow within 8 s; Z1, Z2 (SR-40): the ramp and the anti-stall hold engine A through the turbocharger's lag; RS1 (SR-42, v1.0): engine A at or below 2200 rpm after the release, 100 rpm under the controller's overspeed fault; RS2: the released spool at 0 within the ease-down plus 100 ms |
| `luff_down_overload` | luffing down with 20 t into overload, then 2 t more | L1 (SR-38): luffing down stopped at 100 %; L2: hoisting up, luffing down, telescoping out stay cut at 110 %; L3: luffing up stays allowed |
| `luff_down_held` | luffing down with 20 t into overload, the lever held for 24 s, then released and luffed down again | H1 (SR-43): from 18 s, after the cut, luffing down stays cut while the lever is held; H2 (SR-38): luffing down cut whenever the LMB reads stop |
| `tele_out_overload` | telescoping out with 18 t into overload, then 2 t more | E1, E2 (SR-38): telescoping out stopped, and stays cut; E3: telescoping in stays allowed |
| `hoist_over_chart` | 30 t on the ground below a 30 m boom that allows 23.6 t, hoisted | O1 (SR-38): at 127 % hoisting up, luffing down and telescoping out are cut; O2: hoisting down stays allowed |

CTest runs each scenario in memory (`accept_crane_<name>`) and twice with `open-crank-run` (`deterministic_crane_<name>`); `tools/accept_vcan.sh` runs them on `vcan`. `tools/accept_mutants.sh` grades seven broken controllers on them: no flow sharing (T1, F1), no LMB cut, the LMB cutting luffing up instead of down, the warning from 95 % (Z9), no speed with flow (M1–M3), and since v1.0 a release that falls at once (CR1, at Level 2) and one that never falls (Z3, RS2, CR2). An eighth, the controller without the held cut (SR-43), is graded on `crane_mj/luff_down_held` with MuJoCo's crane, since it passes every kinematic scenario ("Deliberately broken controllers").

### The crane at Level 2

`open-crank-l2-run --machine crane` and `open-crank-hil --machine crane`: engine A is the Level 2 plant, run by the claiming reference ECU (`oc-stm32g4-ecu-claim` on the board), engine B runs as Level 1 runs it, and the crane's plant sits on engine A. The Level 2 table keeps its observables, so SR-38, SR-39 and SR-41 are graded at Level 1 (in memory and on `vcan`), where the crane's table is. v0.8's lever steps cannot grade the crane: they move the hoist lever (OC_OPERATOR), which the controller in crane mode does not read.

The scenarios are in `scenarios/crane_l2/`: `hoist_step_heavy` and `hoist_and_slew_heavy` from `scenarios/crane/`, with three more seconds after the release. CTest runs them in memory (`l2_accept_crane_<name>`), `tools/accept_vcan.sh` with `open-crank-mc --claim --crane` as its own process, and `tools/board/hilrun.py --machine crane` on the board, with the controller as its own process (`--mc`) or, from v1.0, on the Level 1 board (`--mc-board`).

| Criterion | Window | Condition | Why |
|---|---|---|---|
| C1, C2, C3a | as `hoist_step`'s | | the ECU: injections in their windows, synchronised within 3.5 revolutions, no misfire until the release |
| C3b | from 3 s after the release | `misfires_1s == 0` | no misfire once back: the request falls from 1900 to 1000 rpm at 500 rpm/s and the governor cuts the fuel for about 1.9 s, which `misfires_1s` would count |
| H1, R2 | before the step; from 3 s after the release | `plant_rpm` within 0.5 % of 1000 | the ECU holds 1000 rpm, and is back at it |
| CZ1 | from 4 s after the start | `mc_fault == 0` | SR-40: no FAULT stall |
| CZ2 | from the step | `ecu_rpm >= 600` | SR-40: engine A at or above `rpm_min` |
| CS1 | from 2.5 s after the step to the release | `speed_request_rpm >= 1899` | speed with flow: 1900 rpm while the levers ask for more than 1000 rpm gives (500 rpm/s from 1000) |
| CP1 | from 8 s after the step to the release | `pump_cmd_pct >= 98.5` (hoist), `>= 99.5` (hoist and slew) | the hoist's full flow (99.1 % of the pump at 1900 rpm); with the slew the levers ask for more than the pump gives, so all of it |
| CR1 | from the release | `ecu_rpm <= 2200` | SR-42 (v1.0, F-102): engine A's EEC1 at or below 2200 rpm after releasing 60 t from 1900 rpm. v0.9 reached 2277–2280 rpm in memory and 2241–2247 rpm on the board |
| CR2 | from 1.1 s after the release | `pump_cmd_pct <= 0.05` | SR-42: the pump at 0 within the ease-down plus 100 ms (the spools are graded at Level 1) |

## The crane with MuJoCo (v1.1)

The machine `crane_mj` is `crane` with its joints owned by a peer: open-crane's MuJoCo crane (`ohm_cosim.py`, open-crane v0.2), a model shaped as `boom60`, in lockstep over open-tick v0.6's link ([ARCHITECTURE §4.6](../ARCHITECTURE.md)). The controller, its calibration and the observables are `crane`'s.

```bash
python3 -m venv <open-crane>/.venv && source <open-crane>/.venv/bin/activate
pip install -r <open-crane>/requirements.txt   # MuJoCo 3.17.0, pinned by SHA-256
open-crank-accept-loop --machine crane_mj scenarios/crane_mj/movements_light.csv \
    --peer "python <open-crane>/ohm_cosim.py --state-port 0"
cmake -S . -B build -DOC_CRANE_MJ_PEER="python <open-crane>/ohm_cosim.py --state-port 0"   # ctest -L crane_mj
```

`--peer` is a command (`sh -c`); every runner takes it (`open-crank-run`, `-sil`, `-accept`, `-accept-loop`), `crane_mj` needs it and every other machine refuses it. CI's job `crane_mj` runs open-crane at a pinned commit.

**The scenarios** (`scenarios/crane_mj/`) are `scenarios/crane/`'s seven (eight since `luff_down_held`, SR-43) with the same bodies and Z1 to Z10, written and committed before the code, and one more:

| Scenario | What happens | What it checks |
|---|---|---|
| `slew_stop_sway` | 15 t on 4 falls, luff 60°, boom 30 m, 20 m of hang; slewing at 100 % from 6 to 14 s, then stopped | S1 (SR-41): the slew's spool its lever while held. The swing after the stop, which no controller reads, is in the trace (`crane.hook_dy_m`, up to 3.05 m in the reference) |

Two criteria of `crane/` assumed what only the kinematic crane does. They were rewritten in `crane_mj/` after the first run with MuJoCo, by the maintainer's decision of 2026-12-07; `crane/` keeps its own:

| Criterion | `crane/` | `crane_mj/` | Why |
|---|---|---|---|
| `hoist_over_chart` O1 | with the load off the ground at 127 %, hoisting up, luffing down and telescoping out cut | while hoisting, `sens_util_pct < 102`: the hoist is cut before the load leaves the ground | MuJoCo's rope starts slack, the 30 t stay on the ground while it tightens, and the LMB stops the hoist at 100 % (the reference peaks at 103.2 %, the hook never leaves the ground). The kinematic crane lifted at once. Z7 still checks the cut at 100 % |
| `luff_down_overload` L1 | luffing down stopped by the LMB before 54° | `lmb_state == 2 -> spool_luff == 0`: luffing down cut whenever the LMB reads stop | The hook trails the head while the boom luffs down, so the cylinder reads about 2 % under the load; the LMB stops the boom at 53.3° (the cut between 17.1 and 17.2 s; at rest 53.25° at 17.39 s). Stopping the boom raises the cylinder's pressure: the sensors' utilisation peaks at 117 to 118 %, the hook's load at 113 %. As the swing comes back under 100 %, luffing down is allowed again |

The 2 % that a swinging load hides from a limiter that reads the luffing cylinder, and the 117 % after the stop, are findings for SR-38, recorded here and in the v1.1 pull request; the controller is not changed in v1.1.

**Determinism** (v1.1 criterion 3). CTest runs each scenario twice with `open-crank-run` and compares the traces and frame logs byte for byte (`deterministic_crane_mj_<name>`), and compares run a with the reference in `scenarios/crane_mj/reference/` (`reference_crane_mj_<name>`, `tools/cosim/compare_reference.py`): the same verdicts, and every column within `reference/tolerance.csv`, written before any run was measured (two bits of a bus signal the controller reads; about 1 % of their range for the forces and the sway). Whether a run on another machine is identical byte for byte is recorded, not required: [reference/README.md](../scenarios/crane_mj/reference/README.md).

**A peer that is missing, slow or gone** (v1.1 criterion 5) fails the run with a named error and exit 6 (`co-simulation peer_exited`, or `co-simulation timeout` 500 ms after a peer's last answer, open-tick's step timeout), and `open-crank-accept-loop` gives no verdict (exit 2). `tests/crane_mj_link.sh` checks each case with `tools/cosim/crane_kinematic_peer.py`, a kinematic peer of the standard library that also runs the link's tests without MuJoCo; it is not the crane of these scenarios.

## Free operation (v1.2)

A person drives the crane from a node of their own on the bus, a cab, with no script; the oracle watches and gives the verdict when they stop. Any CAN node that sends OC_CRANE_LEVERS and OC_OPERATOR can be the cab: the reference controller reads both from any source address ([bus-interface.md](bus-interface.md#the-cranes-interface-v09)).

```sh
./build/open-crank-mc vcan0 --claim --crane                                    # the device under test
./build/open-crank-accept vcan0 scenarios/crane_mj/free_operation.csv --machine crane --cab 0x80 --verdicts v.csv
# your cab at 0x80; Ctrl+C in the second terminal ends the run with its verdicts
```

- **`--cab <address>`** (`open-crank-accept` and `open-crank-sil`, on `crane` and `crane_mj`): the bench sends neither OC_CRANE_LEVERS nor OC_OPERATOR, and everything else it sends stays (OC_CRANE_SENSORS, the engines' frames). The address must not be the bench's (`0xFC`), the device under test's or an engine's; the runner refuses it otherwise (exit 2). On `crane_mj` add `--peer`, as for its other scenarios.
- **The oracle reads the levers from the cab's address**, and the sensors still from the bench's. The crane's table has no observable of OC_OPERATOR, so the cab's hand throttle and fault reset are not graded.
- **Ctrl+C ends a run with `--cab` with a verdict:** every window that reaches past the last step that ran is graded up to it (`oc_accept_stop()`), and a window that would open later fails as not evaluated. The runner prints `stopped by Ctrl+C at <t> s` and writes its verdict file with those windows. Without `--cab`, Ctrl+C still gives no verdict.
- **The scenario** `scenarios/crane_mj/free_operation.csv` starts both engines and sets the start pose and hook of `luff_down_overload` (20 t on four falls, a 30 m boom at 60°), so luffing down or telescoping out reaches the limiter's cut. It has no lever row, and its `end` is at 10 minutes, an estimate of a demo's length. With no cab the controller asks for its lowest speed (OC_OPERATOR missing) and reads every lever as 0. CTest does not run it in memory, where no other node can be on the bus.

**Its criteria hold whatever the operator does**, and were written before the code. From every crane scenario, unchanged: Z1 and Z2 (SR-40), Z6 (the controller's utilisation against the oracle's) and Z7 to Z10 (SR-38, SR-39), each on the sensors alone. Left out: Z3 to Z5, which grade a spool against a lever held still between steps (a share, an excess), and a hand moves a lever all the time. New:

| Id | Window | Condition | Why |
|---|---|---|---|
| C1, C2 | the whole run, 100 ms | `spool_hoist > 0.05 -> lever_hoist >= -100`, and `< -0.05` | SR-42: a spool away from 0 only while the cab's lever is fresh. A lever older than 200 ms reads as a gap here (and a term on a gap is false) and as 0 in the controller, which acts on a lost lever at once, without the release's ease-down. 100 ms leaves room for the controller's 10 ms loop and the frames' way; 0.05 % is one bit |
| C3, C4 | as C1 | the luffing spool against `lever_luff` | as C1 |
| C5, C6 | as C1 | the telescoping spool against `lever_tele` | as C1 |
| C7, C8 | as C1 | the slewing spool against `lever_hoist` | as C1. One OC_CRANE_LEVERS carries the four levers, and the slewing lever is not an observable (open-tick allows 16 per table), so the hoist lever stands for its frame's freshness |

**On `vcan`:** `tools/free_vcan_check.sh <build> vcan0 [crane|crane_mj [<peer>]]` runs the scenario with `open-crank-mc --claim --crane` and `tools/scripted_cab.py`, a scripted cab of Python's standard library: it holds the luff and slew levers, checks that the spools follow them in the same share, falls silent with the hoist held and checks every spool back at 0, and checks that the bench sends no levers. Then a run with nobody at the cab's address (every spool at 0), the refusals, and Ctrl+C without `--cab`. Each run is stopped with Ctrl+C and must pass all fifteen criteria. CI runs it on `crane` and on `crane_mj` with the kinematic peer in the `vcan` jobs, and with MuJoCo's crane in the job `crane_mj`. Two controllers broken by hand, one that keeps a lost lever and one that eases it down, each fail C2 when the cab falls silent with the hoist held.

## Level 2: the engine ECU (v0.4)

At Level 2 the device under test is the engine's own ECU: it reads the crank and the cam and drives six injectors. In memory, `open-crank-l2-run` runs it against the Level 2 plant (`sim/l2/l2_loop.h`): the reference ECU's logic (`portable/engine_ecu`), as it runs on the board, the plant at 1 ms with the bridge's own crank angle, the hoist pump, and the reference machine controller sending TSC1 and reading the ECU's EEC1.

```sh
build/open-crank-l2-run scenarios/l2/hoist_step.csv --trace hoist_l2.csv --verdicts hoist_l2.verdicts.csv --jitter hoist_l2.jitter.csv
```

- **The bridge, modelled.** The crank and cam edges are those the Tang Nano 20K's gateware puts out for the plant's accumulator, each at its exact tick, converted to the ECU's 170 MHz timer with the reference board's HSI bias (−2658 ppm, so the ECU reads 0.27 % fast). An injection the ECU arms starts on the next crank edge it sees, plus its delay; it reaches the plant as a capture 30 steps after it ends: the delay the board's captures had on the hard runs (H = 16 steps of look-ahead, up to two of the BL616's forwarding cycles, and a round trip; open-tick's bound is 31.2 ms).
- **Criteria on the engine.** The criteria are about what the engine does, not only what crosses the bus, so the runner hands the oracle the plant's state every step as *observation frames*: 11-bit frames from `0x7F0`, which exist only between the runner and the oracle, never on a bus or in a frame log (`sim/l2/l2_accept.h`). On the board, `open-crank-hil` computes the same observables from the same plant (below).

| Observable | Value | Default |
|---|---|---|
| `plant_rpm` | the plant's crankshaft speed | 0 |
| `ecu_rpm` | the speed in the ECU's EEC1, read with its own clock | gap |
| `misplaced` | injections outside every cylinder's window, or on another cylinder's channel, since the start | 0 |
| `misfires_1s` | windows that closed with no injection, in the last second | 0 |
| `first_injection_rev` | crank revolutions from rest to the first injection that counted | gap |
| `soi_err_deg` | the last counted injection's start, minus the angle the ECU commands (10° before its TDC) | gap |
| `fuel_pct` | the fuel the plant burns, the mean of its six cylinders | 0 |

**The scenarios** (`scenarios/l2/`, each with its `.accept.csv`; ctest `l2_accept_<name>`):

| Scenario | What it shows |
|---|---|
| `start_to_idle` | from rest to the ECU's own low idle, 750 rpm |
| `hold_750`, `hold_1500`, `hold_2100` | a speed asked by the controller, held within ±0.5 % |
| `hoist_step` | Level 1's load step: 570 Nm on and off at 1500 rpm |
| `crank_tooth_lost` | one crank edge never reaches the ECU (`fault.crank_teeth_lost`): it loses sync, stops injecting, resynchronises |
| `overspeed` | an external torque drives the engine past 2400 rpm; the fuel stays cut until it stops |

**The exit criteria of v0.4** (Level 2 design, decision 13), in every scenario's criteria:
- **"Synchronises":** `misplaced == 0` throughout; `first_injection_rev <= 3.5` (FULL sync within three revolutions of rest, plus the way to the next start of injection); `misfires_1s == 0` once running. In `hoist_step` the second after the release is left out of that last one (C3a until the release, C3b from 2 s after it): on the overshoot the governor cuts the fuel to 0 for about 60 ms, the plant cannot tell a cut from a misfire, and `misfires_1s` counts the last second. D2 and R2 judge the release.
- **"Holds a requested speed":** `plant_rpm` within ±0.5 % of the request from 6 s on. The band covers the HSI: the ECU holds what it reads, so the plant runs about 0.27 % low (1496 rpm for 1500).
- **The load step** (`hoist_step`): back within ±0.5 % within 3 s of the step and of its release. The dip may not go below 1207 rpm: the in-memory loop's own dip (244 rpm, to 1255.8 rpm, 0.39 s after the step) plus 20 %. The overshoot on release is held to the loop's 304 rpm plus 20 %, 1865 rpm.

**The jitter budget** (v0.4 exit criterion 1), written by `--jitter` for every injection counted after the first second of running, in the style of open-tick's hard-run budget:

```
# oc-l2-jitter 1; source=open-crank-l2-run; scenario=scenarios/l2/hold_1500.csv; hsi_bias_ppm=-2658; delay_steps=30
quantity,declared,measured,unit,within
injections,,908,count,
soi_err_p50_deg,,0.000225,deg,
soi_err_p99_deg,0.1,0.019792,deg,yes
soi_err_max_deg,0.5,0.028448,deg,yes
width_err_max_us,,1.725505,us,
width_err_max_rel,,0.002745,,
width_err_over_0.3pct_us,1,-0.052619,us,yes
```

In memory the start of injection lands within 0.03° of its angle at every speed (the ECU extrapolates from its last tooth period; the timer ticks and the bridge's ticks add the rest), and every width is 0.27 % long, the HSI. On the board the same file comes from the bridge's captures (below).

### On the board, in a closed loop

`open-crank-hil` (`platforms/linux-socketcan/hil_main.c`) runs the same scenarios and criteria against a real engine ECU: the reference firmware `oc-stm32g4-ecu` on a NUCLEO-G431KB ([platforms/stm32g4/README.md](../platforms/stm32g4/README.md#the-engine-ecu-level-2)), wired to open-tick's Tang Nano 20K bridge ([WIRING-L2.md](../platforms/stm32g4/WIRING-L2.md)), with TSC1 and EEC1 on a CAN interface.

- **The loop.** The machine side is the in-memory loop's own code with an external ECU (`oc_l2_loop_init_external()`): the plant, the pump, the controller and the operator panel, one step per 1 ms, through open-tick's hard loop (H = 16). Each step's crank speed goes to the bridge as its `crank_phase_inc`, so the bridge's crank and cam are the plant's angle; the bridge captures the six injector lines, and each capture fuels the plant by its own tick. The controller's TSC1 and DM1 go out at their step on the bridge's clock; the ECU's EEC1 comes back to the controller and to the oracle.
- **The same criteria** as in memory, on the same observables; the jitter budget comes from the bridge's captures. Only the widths are not judged (the host does not know the width the ECU commanded): they are measured at constant speed by `tools/board/ecucheck.py`.
- **The fidelity check** first (`--fidelity sim/l2/fidelity.csv --bridge-fidelity <open-tick>/gateware/tang_nano_20k/fidelity.csv`): crank up to 2400 Hz with 1 µs of jitter, cam 20 Hz, six captures at 20 a second with at most 40 ms from the DUT to the plant. A bridge that cannot guarantee them is refused before it is opened (exit 5).
- **Outputs:** the trace, the frame log (`bus_clock=bridge`), the verdicts, the jitter budget and open-tick's budget of the hard run. Exit 0 pass, 1 a criterion failed, 2 an error, 3 the hard run was not ok, 5 refused by the fidelity check.

`tools/board/hilrun.py` runs every scenario the board can play (all but `crank_tooth_lost`, a fault of the in-memory edge model): it programs the ECU, loads the bridge fresh and resets the NUCLEO before each scenario, keeps the ECU's USART2 rows next to each run, and retries once a hard run that was not ok.

```sh
eval "$(external/open-tick/tools/fpga_toolchain.sh)"   # openFPGALoader
tools/board/hilrun.py --hil build/open-crank-hil --bitstream <open-tick>/build-gateware/bridge.fs --out hil-out
```

**On the reference bench** (2026-11-28, [measurements/2026-11-28-hil/](measurements/2026-11-28-hil/)): every scenario passed every criterion, 29 of 29. Every injection in its own window; the first one within 2.31–2.64 revolutions; the plant at 747.8–748.2, 1496.1–1496.7 and 2093.8–2096.6 rpm for 750, 1500 and 2100; `hoist_step`'s dip to 1267.9 rpm and overshoot to 1787.5 rpm; the start of injection within 0.0264° at p99 and 0.0301° at most. The captures reached the plant 29–30 ms after they began. Two of the eight hard runs were `degraded` (3 underruns each, every criterion still passed) and were retried: at 1 ms steps with H = 16, a sender that wakes about 1 ms late can cost a few steps.

## Level 1 governs Level 2 (v0.8)

In v0.8 one run grades both devices under test. The Level 2 criteria of v0.4 grade the engine ECU, and new Level 1 criteria, read from the frames on the bus, grade the machine controller. Each criterion's text says which: `ECU:` or `controller:`.

The controller can be in memory or another process. In memory (`open-crank-l2-run`), the frames that stay inside the loop (the operator's, the controller's OC_PUMP_CMD, TSC1 and DM1) still reach the oracle (`oc_l2_loop_monitor()`). On `vcan`, `open-crank-l2-run --can vcan0` runs with `open-crank-mc` as its own process (`tools/accept_vcan.sh`, `tools/l2_vcan_check.sh`). On the board, `open-crank-hil --external-mc` runs with `open-crank-mc` on `can0`.

**The controller's observables** (in the Level 2 table, 13 of open-tick's 16; `sim/l2/l2_accept.h`). A term compares an observable with a number, so the two comparisons the criteria need are observables of their own:

| Observable | Value | Holds for | Default |
|---|---|---|---|
| `pump_cmd_pct` | the controller's OC_PUMP_CMD displacement | 200 ms | 0 |
| `lever_pct` | the operator's hoist lever (OC_OPERATOR) | 200 ms | 0 |
| `pump_excess_pct` | `pump_cmd_pct` − `lever_pct`, at the last of either frame | 200 ms | 0 |
| `speed_request_rpm` | the controller's TSC1 requested speed, in speed control | 200 ms | gap |
| `speed_deficit_rpm` | `speed_request_rpm` − the speed in the ECU's EEC1 | 200 ms | gap |
| `mc_fault` | 1 if the controller's DM1 shows its red stop lamp (FAULT) | 3000 ms | 0 |

**The scenarios** (`scenarios/l2/lever_step_<rpm>_<bar>`): the hoist lever from 0 to 100 % at once, held for 10 s, released. At 750 rpm with 250 and 300 bar, and at 1000 rpm with 300 bar, the reference controller before v0.8 stalled the engine (finding F-98). At 1500 rpm with 300 bar the limit does not engage: the control. There the lever also comes back to 50 % at 15 s, so that SR-37's criterion sees a lever that is neither 0 nor 100 %.

| Criterion | Window | Condition | Why |
|---|---|---|---|
| LV1 | from 4 s after start | `mc_fault == 0` | SR-36: no FAULT stall, nor any other fault |
| LV2 | from the step | `ecu_rpm >= 600` | SR-36: the engine at or above `rpm_min`, the controller's `running_rpm` |
| LV3 | the whole run, 100 ms tolerance | `pump_excess_pct <= 0.4` | SR-37: never above the lever. 100 ms for a new lever value to reach the controller and come back on the bus |
| LV4 | from the step, 100 ms tolerance | `speed_deficit_rpm > 120 && lever_pct > 0 -> pump_excess_pct < -0.5` | a deficit above `as_on_rpm` is answered by a pump below the lever. The 100 ms covers the controller's 10 ms period, its anti-stall's first step and the bus |
| LV5 | from 8 s after the step to the release (6.9 s to the 50 % in the control) | `pump_excess_pct >= -0.5` | the lever's flow delivered. At 750 rpm the Level 2 loop takes 4.5–5.4 s in memory |
| LV6 | the control, from 2.5 s after the step | `pump_excess_pct >= -0.5` | the limit never engages at 1500 rpm; 2.5 s is the 50 %/s ramp plus room |

The Level 2 criteria are those of `hoist_step` (C1, C2, C3a/C3b, H1, R2). C3b starts 2.5 s after the release: when the pump's 743 Nm goes at once, the governor cuts the fuel for up to 1.3 s on the overshoot.

## Link faults

The four scenarios added in v0.3 inject transport faults with open-tick's links ([open-tick `docs/link-faults.md`](https://github.com/Open-Heavy-Machinery/open-tick/blob/main/docs/link-faults.md)). The simulated machine has two:

| Link | Carries | Applied in | Signals |
|---|---|---|---|
| `mc` | what the DUT sends to the machine: TSC1 and OC_PUMP_CMD | `oc_bench_rx()`, after the oracle has seen the frame | `fault.link.mc.drop`, `.drop_one_in`, `.delay_ms`, `.jitter_ms`, `.corrupt`, `.bus_off` |
| `engine` | what the engine sends to the DUT: EEC1, ET1 and EFL/P1 (not the operator panel's frames) | `oc_bench_step()`, before the frames go on the bus | `fault.link.engine.*`, the same six |

- **No filters**: a fault applies to every frame of its direction. With `drop_one_in = 3` on `mc`, every third frame is lost; since TSC1 and OC_PUMP_CMD alternate, that is every third TSC1 and every third OC_PUMP_CMD.
- **Fixed seeds** for jitter (`OC_BENCH_LINK_MC_SEED` 1, `OC_BENCH_LINK_ENGINE_SEED` 2), so a scenario gives the same trace on every run in memory.
- **The same bench everywhere**: `open-crank-run`, `open-crank-accept-loop`, `open-crank-sil` and `open-crank-accept` all use it, so the fault is the same in memory, on `vcan` and with a board. On `vcan` and with a board, the oracle sees the DUT's frames on the bus, before the `mc` link, and the engine's frames after the `engine` link, as the DUT sees them.
- **A full link breaks the run.** A link holds up to 64 frames in flight; a frame pushed into a full one is lost although no fault asked for it. Both acceptance runners then give no verdict and exit with code 2. 300 ms of delay on the engine's 10 ms EEC1 needs about 32 places.
- With no link fault set, the links are transparent: the traces, reports and verdict files of the seven scenarios that existed before them are the same, byte for byte, except for the `SR-n: ` prefixes in the criteria's text.
- `fault.mc_tx_lost` and `fault.engine_tx_lost` are kept as they were, so the older scenarios do not change. New scenarios use the links.
- `corrupt` is used by `speed_command_corrupt` (v0.3.1): byte 3 of every frame the DUT sends, the high byte of TSC1's requested speed, is XORed with `0xFF` for 6 s. 1500 rpm would read as about 6716 rpm. The engine refuses the frames by their checksum (SPN 4207); the oracle still sees the DUT's frames as sent, before the link. In OC_PUMP_CMD byte 3 is unused.

Reaction times of the reference controller in memory (`open-crank-accept-loop`; the criteria count includes G3 since v0.3.1):

| Scenario | Criteria | Reactions |
|---|---|---|
| `engine_status_delay` | 9 | S2 990 ms, E1 20 ms, D1 210 ms, D2 530 ms |
| `engine_status_jitter` | 7 | S2 990 ms, J2 20 ms |
| `speed_command_intermittent` | 7 | S2 990 ms, I2 20 ms |
| `mc_bus_off` | 8 | S2 990 ms, B1 710 ms, B2 530 ms |
| `speed_command_corrupt` (v0.3.1) | 8 | S2 990 ms, K1 710 ms, K2 530 ms |
| `engine_dtc_red` (v0.3.1) | 9 | S2 990 ms, E1 20 ms, R1 10 ms, R2 530 ms |
| `engine_dtc_amber` (v0.3.1) | 9 | S2 990 ms, E1 20 ms, A1 600 ms, A3 600 ms |
| `engine_dtc_red_and_amber` (v0.3.1) | 6 | S2 990 ms, M1 110 ms |

On the reference board (`tools/board/bench.sh`, 2026-11-25, open-crank `18060be`) all four pass with 0 late steps, and every reaction is within one 10 ms step of the times in memory:

| Scenario | Reactions on the board |
|---|---|
| `engine_status_delay` | S2 1000 ms, E1 20 ms, D1 200 ms, D2 540 ms |
| `engine_status_jitter` | S2 990 ms, J2 30 ms |
| `speed_command_intermittent` | S2 1000 ms, I2 20 ms |
| `mc_bus_off` | S2 1000 ms, B1 710 ms, B2 540 ms |

`speed_command_corrupt` (v0.3.1, step 3b) on the board: S2 1000 ms, K1 720 ms, K2 540 ms, with G3 holding in all twelve scenarios: the board's firmware sends the counter and the checksum.

The engine's DM1 scenarios (v0.3.1, step 3d) on the board: `engine_dtc_red` R1 10 ms, R2 540 ms; `engine_dtc_amber` A1 600 ms, A3 600 ms; `engine_dtc_red_and_amber` M1 110 ms. The board's firmware reassembles the BAM as the simulator does.

These are the board's reference times in `tools/board/bench_reference.csv` (v0.3.1, step 3a), so `bench.sh` now checks every reaction of the eleven scenarios against the reference bench.

## Results

These are the v0.2.1 results, for the seven scenarios of that release. Run on 2026-11-23 against the reference controller, one run per scenario, each from a fresh start:

- on `vcan`, with `open-crank-mc` as the device under test (`tools/accept_vcan.sh`, in CI's `vcan-demo` job);
- on the reference board: a NUCLEO-G431KB running the v0.2 demo unchanged (`portable/` is the same since v0.1.1), through the CANable adapter at 250 kbit/s (see [platforms/stm32g4/README.md](../platforms/stm32g4/README.md)), reset by hand before each scenario.

All seven scenarios pass on both, with 0 late steps. The board's reports and traces are attached to the GitHub release of v0.2.1.

| Scenario | Criteria | `vcan` | Board | Reaction times on the board |
|---|---|---|---|---|
| `cold_start` | 5 | PASS | PASS | S2 990 ms |
| `engine_status_loss` | 6 | PASS | PASS | S2 990 ms, E1 20 ms, E2 210 ms |
| `hoist_step` | 7 | PASS | PASS | S2 1000 ms, H2 20 ms, H3 30 ms |
| `override_ignored` | 4 | PASS | PASS | O1 1500 ms |
| `overspeed` | 5 | PASS | PASS | S2 990 ms, V1 640 ms |
| `speed_command_loss` | 7 | PASS | PASS | S2 990 ms, L1 710 ms, L2 530 ms |
| `target_above_high_idle` | 4 | PASS | PASS | S2 990 ms |

Every reaction time on the board is the same as on `vcan`, except in `hoist_step`, where S2 and H3 come one 10 ms step later (1000 ms against 990 ms, 30 ms against 20 ms): the round trip through the adapter (about 1.7 ms) is small against the 10 ms step, so a reaction lands in the same step or in the next one. The tightest margin is E2's, 210 ms against 300 ms.

What this does not show: one run per scenario on the board, on a two-node bench, not on a vehicle network with other traffic.

## Deliberately broken controllers

Exit criterion 2 of v0.2.1 is that a deliberately broken controller fails. A suite that always passes says nothing: an oracle that sees no frame at all would pass the reference too. So each mutation of the reference controller that `tools/mutation_check.sh` applies is also built and graded by the suite, and it must fail the criteria that belong to it.

`tools/accept_mutants.sh` copies the tree to a scratch directory, grades the unmutated reference on every scenario with `open-crank-accept-loop` (and stops if it already fails), then applies each mutation, rebuilds, and grades the mutant on **all** scenarios, Level 2's with `open-crank-l2-run` since v0.8 (their LV criteria grade the controller), without stopping at the first failure: the full list shows which criteria have teeth. It prints one line per mutation (`killed`, `accepted`, `SKIPPED` for a mutant graded on MuJoCo's crane when no peer is given, or a problem: `SURVIVED`, `WRONG`, `UNEXPECTED`, `ERROR`, `STALE`, `NO BUILD`) and exits with 0 only if there is no problem. CI runs it in the `mutation` job.

It runs in memory, not on `vcan`, on purpose: the loop is deterministic, so no timing jitter can kill a mutant for the wrong reason; it takes a few seconds instead of about 13 minutes; and it does not depend on the CI runner providing `vcan`. The path over the bus is covered by the reference's runs on `vcan` and on a board.

All mutations but two are in `portable/machine_ctrl/src/machine_ctrl.c`. The two others are in the J1939 codec the controller uses (below):

| Mutation | Must fail |
|---|---|
| controller: engine status timeout ignored | E2 |
| controller: overspeed ignored | V1 |
| controller: never checks that the engine honours the override | O1, L1 |
| controller: pump stays commanded outside RUN | G2, E2 |
| controller: override kept outside RUN | S1, E2, O1, V1, L1 |
| controller: operator target not clamped to the governed range | G1 |
| controller: speed request not slew-limited | A3, and H1 of `l2/hold_2100` (since v0.8; an accepted survivor before) |
| controller: EEC1 timeout multiplied by 5 | D1 (and E2) |
| controller: faults on the first late EEC1 (EEC1 timeout cut to 20 ms) | J1 |
| controller: sends only every 150 ms (no margin for a lost frame) | I2 |
| controller: waits 5 s for the engine to honour the override | B1 (and O1, L1) |
| controller: TSC1 checksum not written | G3 |
| controller: TSC1 counter frozen | G3 (and S2 in every scenario: the engine refuses every repeated counter) |
| controller: the engine's red stop lamp ignored | R1, M1 |
| controller: the engine's amber lamp ignored (no limp-home) | A1 |
| controller: a DM1 that comes as a BAM is ignored | M1 |
| controller: its own DM1 never shows the red stop lamp | F1 |
| controller: its own DM1 sent only every 5 s | F1 |
| controller: its own DM1's SPN does not say which fault | F1 |
| controller: no anti-stall (SR-36) | LV4 of `l2/lever_step_750_300` |
| controller: no pump ramp (SR-36) | LV2 of the 750 rpm steps, LV6 of the control |
| controller: no work speed (SR-36) | LV2 and LV5 of the 750 rpm steps |
| controller: the pump command above the lever (SR-37) | LV3 |
| controller: the limit does not win over the lever (SR-37) | LV4 (and A1) |
| crane: no flow sharing, every spool its lever (SR-41) | T1 of `crane/hoist_and_slew_heavy`, F1 of `crane/all_four_heavy` |
| crane: no LMB cut (SR-38) | Z7, L1, L2, E1, E2, O1 of the overload scenarios (`crane/luff_down_overload`, `tele_out_overload`, `hoist_over_chart`) |
| crane: the LMB cuts luffing up instead of down (SR-38) | Z7, L1, L3 |
| crane: the LMB warns from 95 % (SR-39) | Z9 |
| crane: a release falls at once (F-102, SR-42) | CR1 of the `crane_l2` scenarios (Level 2) |
| crane: a release never falls (F-102, SR-42) | Z3, RS2, and CR2 at Level 2 |
| crane: no speed with flow | M1, M2, M3 of `crane/movements_light` |
| crane: the LMB's cut not held (SR-43) | H1 of `crane_mj/luff_down_held`, with MuJoCo's crane only |

Four are one per link-fault scenario (v0.3); the last two check the TSC1 counter and checksum (v0.3.1). The checksum mutant is in `portable/j1939/src/j1939.c`, the codec the controller uses. The last three check the engine's DM1 (v0.3.1, step 3d); the BAM mutant is in `portable/j1939/src/j1939_diag.c`. The next three check the controller's own DM1 (SR-14), and the next five v0.8's anti-stall on the lever steps (SR-36, SR-37). The last eight are the crane's (v0.9 to v1.3): its flow sharing, its load moment limiter, the release of a lever at Level 2 (F-102, v1.0) and the held cut (SR-43). The release mutants are killed only at Level 2, in `crane_l2`. The held cut's is killed only with MuJoCo's crane, as the next paragraph explains. In total: 32 mutants killed, no accepted survivor. Without crane_mj's peer, 31 are killed and one is `SKIPPED`.

**The held cut, on MuJoCo's crane (v1.3, SR-43).** The controller without the hold (`c->lmb_held[i] = true;` removed, as `tools/mutation_check.sh`'s unit-level mutant) must fail **H1 of `crane_mj/luff_down_held`**. On the kinematic crane the limiter's stop does not let go while the lever is held, so this mutant passes `crane/luff_down_held`. Only a crane with dynamics falls back under 100 % and tests the hold. `tools/accept_mutants.sh` therefore takes crane_mj's peer from `OC_CRANE_MJ_PEER`, the same command as CTest's `-DOC_CRANE_MJ_PEER` (open-crane's `ohm_cosim.py` at the commit CI's job `crane_mj` pins, with open-crane's Python and MuJoCo 3.17.0). It grades the reference and this mutant on `crane_mj/luff_down_held`, not every mutant, since each run is seconds of MuJoCo. A criterion written `<scenario>:<id>` must fail in that scenario: H1 also names criteria of `hoist_step` and `l2/hold_2100`. Without the peer the mutant is reported as `SKIPPED` and is not a problem. CI's `mutation` job sets the peer, and the mutant is killed by `crane_mj/luff_down_held: H1` alone.

**Why the mutant of `speed_command_intermittent` is killed by I2 and not by I1.** Losing one frame in three is invisible to a controller that sends every 10 ms: the engine's 200 ms request timeout never expires, so its EEC1 keeps showing the controller in control, and the controller has nothing to react to. No one-line change to the reference makes it fail I1, which is a robustness check: it fails a controller that would react where it should not. The defect the loss exposes is a controller that sends too seldom. The mutant that sends every 150 ms fails I2: with one frame in three lost, its pump command can go unrefreshed for more than 200 ms, and a stale command counts as 0. It also fails H3 of `hoist_step`, the release within 100 ms.

**Speed request not slew-limited: an accepted survivor until v0.8.** The reference ramps its requested speed at 500 rpm/s (`MC_DEFAULT_PARAMS`), but nothing in the bus contract asks for a ramp, and the engine's governor accepts a step in its setpoint. A controller that jumps straight to the target is not unsafe, so until v0.8 the suite did not fail it. Since v0.8 the mutant fails for two reasons that are its own. Its request now jumps 300 rpm when the amber lamp goes off, so its own anti-stall sees a deficit above 120 rpm with the pump commanded and lowers the pump (A3). In the Level 2 loop, the jump from 750 to 2100 rpm overshoots (`l2/hold_2100`, H1). The slew is still not a requirement of the bus contract.
