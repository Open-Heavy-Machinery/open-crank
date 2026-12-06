# Two G431KBs on one bench (2026-12-06)

open-crank v1.0, exit criteria of spec E and F (ROADMAP, "v1.0"): both levels on boards at once. The **Level 2 board**, a NUCLEO-G431KB, runs the reference engine ECU (`oc-stm32g4-ecu`, or `oc-stm32g4-ecu-claim` on `crane`), turned by open-tick's Tang Nano 20K bridge. The **Level 1 board**, a second NUCLEO-G431KB on the same CAN bus, runs the reference machine controller (`oc-stm32g4-demo`, or `oc-stm32g4-demo-crane` on `crane`). No controller runs on the host: `open-crank-hil --external-mc` plays the plant, the pump, the crane and engine B, and the controller's TSC1 comes from the Level 1 board. How the bench is put together: [docs/porting.md, "The two-board bench"](../../porting.md#the-two-board-bench-v10).

**Runs:**
- `tools/board/hilrun.py --mc-board --l2-serial <L2 serial> --l1-serial <L1 serial> --hil build/open-crank-hil --bitstream <open-tick>/build-gateware/bridge.fs`, every scenario of `scenarios/l2` the board can play (`single/`, then `single-rerun/`);
- the same with `--machine crane --scenarios crane_l2/hoist_step_heavy,crane_l2/hoist_and_slew_heavy,start_to_idle,hold_750,hold_1500,hold_2100,overspeed` (`crane/`, then `crane-overspeed/`);
- on the Level 1 board alone, with the Level 2 board halted over SWD so that it stays off the bus: `tools/board/bench.sh --machine vessel --serial <L1 serial>` (`vessel/`), `--machine power` (`power/`) and `tools/board/watchdog_check.sh --serial <L1 serial>` (`watchdog/`).

**Set-up:**
- open-crank commit `73b6086` (`single/`, `vessel/`, `power/`, `watchdog/`; the last three with documentation changes not yet committed) and `a20c852` (`single-rerun/`, `crane/`, `crane-overspeed/`; documentation only since `73b6086`). open-tick v0.5.0; bitstream md5 `6659c249a3a8c779c0f7bb9cac6e6fa5`, the same as every board run since beta.1. Arm GNU Toolchain 14.2.rel1, the CMake build (Debug).
- Before each Level 2 scenario the bitstream was loaded fresh and both boards were reset. The Tang was on a root USB port (`3-2`, 480 Mbit/s, no hub: `meta.txt`; F-23). CAN on the CANable 2 at 250 kbit/s (`can0`, `txqueuelen` 64).
- The ST-LINK, adapter and Tang serial numbers are masked (`<L1 serial>`, `<L2 serial>`, `<serial>`), and paths are relative to the repository.
- The Level 2 harness's analog channels 1 and 2 (Tang pins 76 and 86, into the MCP6022 filter) were disconnected for every Level 2 run that passed. The reference ECU does not read them.

**Result: every scenario passes every criterion with both boards in the loop.** Each Level 2 scenario has one hard run `ok`, with 0 underruns, 0 late setpoints and 0 timeouts; `vessel` and `power` are BENCH OK; the watchdog check passes. On the way the Tang's USB failed again and again (below), and the runs it spoiled were repeated.

## Level 2, the controller on the Level 1 board

| Scenario | Criteria | Hard run | Injections | Misplaced | First injection | Capture lag max | Start of injection p99 / max | Round trip p99 | TSC1 period p50 / p99 / max (n) |
|---|---|---|---|---|---|---|---|---|---|
| `hoist_step` | 9 of 9 | ok | 1677 | 0 | 2.31 rev | 30 steps | 0.0148° / 0.0276° | 1.95 ms | 10.00 / 10.36 / 10.70 ms (2821) |
| `hold_750` | 4 of 4 | ok | 491 | 0 | 2.64 rev | 29 steps | 0.0100° / 0.0117° | 1.91 ms | 10.00 / 10.38 / 10.61 ms (1819) |
| `hold_1500` | 4 of 4 | ok | 937 | 0 | 2.31 rev | 29 steps | 0.0231° / 0.0287° | 1.99 ms | 10.00 / 10.38 / 10.86 ms (1819) |
| `hold_2100` | 4 of 4 | ok | 1250 | 0 | 2.31 rev | 29 steps | 0.0197° / 0.0278° | 1.96 ms | 10.00 / 10.50 / 10.95 ms (1819) |
| `lever_step_1000_300` | 11 of 11 | ok | 1109 | 0 | 2.31 rev | 29 steps | 0.0269° / 0.0397° | 1.93 ms | 10.00 / 10.38 / 10.61 ms (2820) |
| `lever_step_1500_300` | 12 of 12 | ok | 1685 | 0 | 2.31 rev | 30 steps | 0.0134° / 0.0277° | 1.95 ms | 10.00 / 10.38 / 10.73 ms (2821) |
| `lever_step_750_250` | 11 of 11 | ok | 949 | 0 | 2.64 rev | 30 steps | 0.0246° / 0.0355° | 1.94 ms | 10.00 / 10.44 / 10.73 ms (2819) |
| `lever_step_750_300` | 11 of 11 | ok | 947 | 0 | 2.64 rev | 29 steps | 0.0267° / 0.0385° | 1.92 ms | 10.00 / 10.30 / 10.72 ms (2821) |
| `overspeed` | 4 of 4 | ok | 271 | 0 | 2.31 rev | 28 steps | 0.0272° / 0.0274° | 1.89 ms | 10.00 / 10.33 / 10.78 ms (2820) |
| `start_to_idle` | 4 of 4 | ok | 383 | 0 | 2.31 rev | 29 steps | 0.0109° / 0.0135° | 1.94 ms | 10.00 / 10.54 / 10.82 ms (1519) |
| `crane_l2/hoist_step_heavy` | 12 of 12 | ok | 1451 | 0 | 2.31 rev | 30 steps | 0.0176° / 0.0273° | 1.95 ms | 10.00 / 10.48 / 10.65 ms (2621) |
| `crane_l2/hoist_and_slew_heavy` | 12 of 12 | ok | 1448 | 0 | 2.31 rev | 30 steps | 0.0173° / 0.0288° | 1.93 ms | 10.00 / 10.52 / 12.72 ms (2622) |
| `start_to_idle` (crane) | 4 of 4 | ok | 383 | 0 | 2.31 rev | 29 steps | 0.0109° / 0.0113° | 1.93 ms | 10.00 / 10.51 / 10.64 ms (1519) |
| `hold_750` (crane) | 4 of 4 | ok | 494 | 0 | 2.31 rev | 29 steps | 0.0102° / 0.0118° | 1.94 ms | 10.00 / 10.51 / 10.79 ms (1819) |
| `hold_1500` (crane) | 4 of 4 | ok | 938 | 0 | 2.31 rev | 29 steps | 0.0207° / 0.0310° | 1.94 ms | 10.00 / 10.54 / 11.10 ms (1819) |
| `hold_2100` (crane) | 4 of 4 | ok | 1239 | 0 | 2.64 rev | 29 steps | 0.0195° / 0.0303° | 1.92 ms | 10.00 / 10.50 / 10.71 ms (1820) |
| `overspeed` (crane) | 4 of 4 | ok | 270 | 0 | 2.31 rev | 29 steps | 0.0266° / 0.0274° | 1.90 ms | 10.00 / 10.49 / 11.65 ms (2821) |

`lever_step_1000_300`, `lever_step_750_250` and `start_to_idle` are from `single-rerun/`, the other `single` rows from `single/`; `overspeed` (crane) is from `crane-overspeed/`, the other crane rows from `crane/`. The runs those replace are kept where they are, with their outputs: aborted or `degraded` hard runs, from the Tang's USB.

**The release on the crane (F-102, SR-42).** Engine A's highest speed after releasing 60 t from 1900 rpm, from the trace (`plant_rpm` after 16 s):

| | v0.9 on the board (controller on the host) | v1.0 on two boards | criterion |
|---|---|---|---|
| `hoist_step_heavy` | 2247 rpm | 1895 rpm (EEC1 1900) | CR1 ≤ 2200: PASS |
| `hoist_and_slew_heavy` | 2241 rpm | 1895 rpm (EEC1 1900) | CR1 ≤ 2200: PASS |

With the ease-down, engine A does not overshoot its 1900 rpm request: the governor follows the request down from there. CR2 (the pump at 0 within 1.1 s of the release) passes in both.

**The TSC1 period, from the board against the host.** Over every run above, p50 10.00 ms, p99 10.30–10.54 ms and max 10.61–12.72 ms. From the host: p99 10.15–10.20 ms and max 12.75 ms in v0.8 ([2026-12-05-v08-board](../2026-12-05-v08-board/)), max 12.96 ms in v0.9 ([2026-12-06-v09-crane-board](../2026-12-06-v09-crane-board/)). The board's p99 is about 0.3 ms higher and its max mostly lower. A likely reason, not measured apart: the board's loop starts each step on a 1 ms `HAL_GetTick()` tick and its frames may wait for a transmit buffer, while the host's process sends when the scheduler runs it, which is usually on time and now and then later. The period is measured from `candump -L`'s timestamps on the PC, through the CANable's USB.

**The Level 1 board's own counters** (`<scenario>.l1.usart2.log`, a row a second from its virtual COM port):

| | `single` | `crane` |
|---|---|---|
| frames per step | TSC1, OC_PUMP_CMD, DM1 once a second | and OC_CRANE_VALVES, and address claiming |
| the transmit queue's high-water mark | 3 | 4 |
| frames dropped | 0 | 0 |
| worst `mc_step` (DWT, 170 MHz, Debug build) | 5487 cycles, 32 µs | 14625 cycles, 86 µs |

Each log ends with the controller in FAULT (`state` 2, `fault` 3, the engine's status lost): the plant stops when `open-crank-hil` exits while the board still runs, as in v0.9 with the controller on the host. That is outside the run and graded by no criterion.

## Level 1 on the Level 1 board

`vessel` (`oc-stm32g4-propulsion`) and `power` (`oc-stm32g4-pms`), each against `open-crank-sil` on `can0`, as in v0.6 and v0.7 on the first board:

| | v0.6 / v0.7 (2026-12-04, 2026-12-05) | v1.0, the Level 1 board |
|---|---|---|
| `vessel` | 9 of 9 scenarios, 42 of 42 criteria, 0 late steps; worst `pc_step` 3148 cycles | 9 of 9, 42 of 42, 0 late steps; worst `pc_step` 3144 cycles (18.5 µs) |
| `power` | 7 of 7 scenarios, 62 of 62 criteria, 0 late steps; worst `pms_step` 14689 cycles; bus load 36.9 % mean in `blackout_recovery` | 7 of 7, 62 of 62, 0 late steps; worst `pms_step` 14684 cycles (86.4 µs), in `close_refused`; bus load 37.0 % mean in `blackout_recovery` |

Each scenario's reactions are in `vessel/report.md` and `power/report.md`; those of v0.6 and v0.7 are in [2026-12-04-vessel-board](../2026-12-04-vessel-board/) and [2026-12-05-power-board](../2026-12-05-power-board/).

**The watchdog on the Level 1 board** (`watchdog/`): PASS. W1 reacts in 120 ms and W2 takes control again 530 ms after the fault reset, as on the first board on 2026-11-25.

## The Tang's USB

The Tang's USB link failed over and over from 19:36 on the day of the runs: 319 disconnects in about three hours (`tang-failures/disconnects_per_10min.csv`), with `error -71`, `-62` and `-110` in the kernel's log as it re-enumerated. In the morning's v0.9 runs it had none. A hard run that loses the link ends `aborted`, or `degraded` with underruns; the outputs of those runs are kept, and `tang-failures/` has the attempts that could not load the bridge at all.

Found on the bench, one change at a time:
- the Tang alone on its USB port, with no wire to the NUCLEO and no other USB device: no disconnect in 5 minutes; with the Level 2 board's ST-LINK and the CANable added: none in 3 minutes;
- with the harness to the Level 2 board connected: disconnects again;
- the harness reseated wire by wire (checked with `tools/board/wirecheck.py`: all eight lines right), the Tang pressed back fully into the breadboard (it was slightly out) and the two analog wires removed: no disconnect over the runs, except one while the Tang was being reseated during `overspeed` (crane), which was repeated.

Which contact it was is not known: a loose pin of the Tang in the breadboard, a ground or one of the long analog jumpers.

## Files

For each Level 2 scenario, as in [2026-12-06-v09-crane-board](../2026-12-06-v09-crane-board/#files): `<name>.txt`, `.verdicts.csv`, `.trace.csv`, `.frames.csv`, `.jitter.csv`, `.budget.csv`, `.candump.log.gz`, `.usart2.log` (the ECU's serial lines) and `.l1.usart2.log` (the controller's). `meta.txt`, `summary.txt` and `hilrun_stdout.txt` are hilrun's. `vessel/` and `power/` are `bench.sh`'s (`report.md`, `meta.txt`, the round trip, and for each scenario its report, verdicts, worst step and, for `power`, the bus load; traces and frame logs `xz`-compressed). `watchdog/` is `watchdog_check.sh`'s.
