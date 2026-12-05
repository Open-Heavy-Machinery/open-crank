# Level 1 governs Level 2 on the board (2026-12-05)

open-crank v0.8, step 4: the machine controller as its own process on the bus, governing the reference engine ECU on the board. The Level 2 plant and the hoist pump run on the host in `open-crank-hil --external-mc`; the reference machine controller runs as `open-crank-mc can0`, its own process on the same CAN interface; the reference engine ECU (`oc-stm32g4-ecu`) runs on a NUCLEO-G431KB, turned by open-tick's Tang Nano 20K bridge. How it works: [docs/acceptance.md, "Level 1 governs Level 2"](../../acceptance.md#level-1-governs-level-2-v08).

**Run:** `tools/board/hilrun.py --hil build/open-crank-hil --mc build/open-crank-mc --bitstream <open-tick>/build-gateware/bridge.fs --out …`, with the defaults: every scenario of `scenarios/l2` the board can play (all but `crank_tooth_lost`, a fault of the in-memory edge model), the four lever steps of v0.8 among them.

- open-crank commit `e289c863eef9d088a725d3ee4350e3361eaedab4`, with open-tick v0.5.0; bitstream md5 `6659c249a3a8c779c0f7bb9cac6e6fa5` (built from open-tick v0.5.0's `gateware/tang_nano_20k/build.sh`, the same md5 as every board run since beta.1), loaded fresh before each scenario; the NUCLEO reset before each; `open-crank-mc` started fresh before each.
- The Tang on a root USB port (`1-2`, 480 Mbit/s, no hub: `meta.txt`); its `power/control` was `auto`, not `on` (a later udev rule wins over the `50-…` one). CAN on the CANable 2 at 250 kbit/s (`can0`, `txqueuelen` 64). The host about 92 % idle.
- Result: **every scenario passed every criterion (74 of 74)**: Level 2's criteria grading the ECU, and in the lever steps the Level 1 criteria (`LV*`) grading the controller from its frames. The first hard run of `lever_step_1000_300` was `aborted` with `abort=io` 8 s in: the Tang's BL616 reset its USB (the kernel logged the disconnect of `1-2` at that second), a known open item of Level 2. It was retried: both runs are kept (`*.attempt2.*` is the retry). No hard run was `degraded`.

| Scenario | Criteria | Hard run | Injections | Misplaced | First injection | Capture lag max | Start of injection p99 / max | Round trip p99 | TSC1 period p50 / p99 / max (n) |
|---|---|---|---|---|---|---|---|---|---|
| `hoist_step` | 9 of 9 | ok | 1670 | 0 | 2.64 rev | 30 ms | 0.0157° / 0.0302° | 1.93 ms | 10.00 / 10.17 / 11.10 ms (2820) |
| `hold_1500` | 4 of 4 | ok | 930 | 0 | 2.64 rev | 29 ms | 0.0214° / 0.0278° | 1.89 ms | 10.00 / 10.20 / 10.42 ms (1819) |
| `hold_2100` | 4 of 4 | ok | 1250 | 0 | 2.31 rev | 30 ms | 0.0180° / 0.0289° | 1.92 ms | 10.00 / 10.18 / 10.75 ms (1819) |
| `hold_750` | 4 of 4 | ok | 491 | 0 | 2.64 rev | 29 ms | 0.0107° / 0.0140° | 1.92 ms | 10.00 / 10.20 / 11.26 ms (1819) |
| `lever_step_1000_300` | 11 of 11 | ok on the retry | 1109 | 0 | 2.31 rev | 30 ms | 0.0277° / 0.0398° | 1.90 ms | 10.00 / 10.20 / 11.62 ms (2819) |
| `lever_step_1500_300` | 12 of 12 | ok | 1677 | 0 | 2.64 rev | 30 ms | 0.0142° / 0.0283° | 1.91 ms | 10.00 / 10.20 / 10.58 ms (2819) |
| `lever_step_750_250` | 11 of 11 | ok | 949 | 0 | 2.64 rev | 29 ms | 0.0244° / 0.0341° | 1.91 ms | 10.00 / 10.15 / 10.22 ms (2819) |
| `lever_step_750_300` | 11 of 11 | ok | 951 | 0 | 2.31 rev | 29 ms | 0.0277° / 0.0391° | 1.91 ms | 10.00 / 10.15 / 10.40 ms (2819) |
| `overspeed` | 4 of 4 | ok | 271 | 0 | 2.31 rev | 29 ms | 0.0277° / 0.0282° | 1.92 ms | 10.00 / 10.15 / 10.28 ms (2819) |
| `start_to_idle` | 4 of 4 | ok | 383 | 0 | 2.31 rev | 29 ms | 0.0109° / 0.0124° | 1.92 ms | 10.00 / 10.19 / 12.75 ms (1519) |

- **The lever steps** (the lever from 0 to 100 % at 8 s, released at 18 s; the plant's speed from the trace):

  | Scenario | Plant minimum during the step | After the release (min / max) | Pump at full flow after the step |
  |---|---|---|---|
  | `lever_step_750_250` | 747.9 rpm | 741.5 / 1396.0 rpm | 5.46 s |
  | `lever_step_750_300` | 747.9 rpm | 739.1 / 1429.9 rpm | 5.43 s |
  | `lever_step_1000_300` | 888.2 rpm | 997.1 / 1499.4 rpm | 2.02 s |
  | `lever_step_1500_300` | 1413.5 rpm | 1495.5 / 1687.4 rpm | 2.02 s |

  In memory (the same scenarios in `open-crank-l2-run`) the minima were 747, 887–899 and 1414–1422 rpm, and full flow came after 4.5–5.4 s at 750 rpm and 2.0 s above. Without the anti-stall (v0.7.0's controller, in memory) the engine fell to 278–370 rpm and the controller stopped in FAULT. At 750 rpm the controller raises its request to its work speed (1000 rpm) while the lever asks for flow, so the minimum stays at the requested 750 until the engine has climbed; after the release it falls back to 750 from about 1400 rpm.
- **`hoist_step`** changed from v0.4's run ([2026-11-28-hil/](../2026-11-28-hil/)) because the controller now ramps the pump command at 50 %/s: the dip is to 1421.7 rpm (1267.9 in v0.4), the overshoot on release to 1786.3 rpm (1787.5).
- **The TSC1 period on the bus:** measured from `candump -L` with the kernel's timestamps (`<scenario>.candump.log.gz`), every TSC1 from `0x27` to the ECU at `0x00`: p50 10.00 ms in every run, p99 10.15–10.20 ms, max 10.22–12.75 ms. The controller runs at 10 ms on the host's wall clock, on a desktop kernel.
- **The hard runs kept as the result:** all `ok`, 0 underruns; round trip p99 1.89–1.93 ms (budget 2.2 ms); clock mapping bound 0.62–0.73 ms (1 ms); CAN send error p99 0.59–0.62 ms (1.1 ms); DUT-to-plant delay 30.9 ms (31.2 ms); the captures' lag 29–30 ms (31.2 ms). The jitter budget (start of injection p99 ≤ 0.1°, max ≤ 0.5°): the worst p99 is 0.0277°, the worst max 0.0398°.

| File | What |
|---|---|
| `summary.txt`, `hilrun_stdout.txt` | the script's table and its whole output |
| `meta.txt` | commit, bitstream, the bridge's fidelity file, the Tang's USB path and hubs, the controller |
| `<scenario>.txt` | `open-crank-hil`'s output: the fidelity check, the hard run, the frames from the controller, the criteria |
| `<scenario>.trace.csv` | the plant every 10 ms (the controller's own columns are empty: it is another process) |
| `<scenario>.frames.csv` | every CAN frame with its logical time and its bus time on the bridge's clock |
| `<scenario>.candump.log.gz` | the bus as the kernel saw it (`candump -L`), for the TSC1 period |
| `<scenario>.mc.log` | `open-crank-mc`'s output |
| `<scenario>.verdicts.csv` | the oracle's verdicts |
| `<scenario>.jitter.csv` | the jitter budget (start of injection) |
| `<scenario>.budget.csv` | open-tick's budget of the hard run |
| `<scenario>.usart2.log` | the ECU's own USART2 rows during the run |

`md5sum -c md5.txt` checks the files. After the run the NUCLEO was programmed with `oc-stm32g4-demo`.
