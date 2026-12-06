# The crane on the board (2026-12-06)

open-crank v0.9, exit criterion 3: the machine `crane` in hard runs at 1 ms. Engine A, the superstructure's `d936la6`, is the Level 2 plant on the host (`open-crank-hil --machine crane --external-mc`), with the crane's plant on it and engine B, the chassis' `d9508a7`, simulated beside it as Level 1 runs it. The reference engine ECU claiming its address (`oc-stm32g4-ecu-claim`) runs on a NUCLEO-G431KB, turned by open-tick's Tang Nano 20K bridge. The reference machine controller runs as its own process on the same CAN interface (`open-crank-mc can0 --claim --crane`). How it works: [docs/acceptance.md, "The crane at Level 2"](../../acceptance.md#the-crane-at-level-2).

**Run:** `tools/board/hilrun.py --hil build/open-crank-hil --mc build/open-crank-mc --machine crane --bitstream <open-tick>/build-gateware/bridge.fs --scenarios crane_l2/hoist_step_heavy,crane_l2/hoist_and_slew_heavy,start_to_idle,hold_750,hold_1500,hold_2100,overspeed --out …`

- open-crank commit `ad7df2bf9a52a79fc509bea1e4ccca54547af138`, with open-tick v0.5.0. Bitstream md5 `6659c249a3a8c779c0f7bb9cac6e6fa5`, built from open-tick v0.5.0's `gateware/tang_nano_20k/build.sh`, the same as every board run since beta.1. Before each scenario the bitstream was loaded fresh, the NUCLEO was reset and `open-crank-mc` was started fresh.
- The Tang was on a root USB port (`3-2`, 480 Mbit/s, no hub: `meta.txt`; F-23). CAN ran on the CANable 2 at 250 kbit/s (`can0`, `txqueuelen` 64).
- **Result: every scenario passed every criterion (40 of 40).** Every hard run was `ok` at the first attempt, with 0 underruns, 0 late setpoints and 0 timeouts. No run was retried and none was `degraded`.

| Scenario | Criteria | Hard run | Injections | Misplaced | First injection | Capture lag max | Start of injection p99 / max | Round trip p99 | TSC1 period p50 / p99 / max (n) |
|---|---|---|---|---|---|---|---|---|---|
| `crane_l2/hoist_step_heavy` | 10 of 10 | ok | 1383 | 0 | 2.31 rev | 30 steps | 0.0182° / 0.0282° | 1.92 ms | 10.00 / 10.17 / 12.17 ms (2595) |
| `crane_l2/hoist_and_slew_heavy` | 10 of 10 | ok | 1383 | 0 | 2.31 rev | 30 steps | 0.0181° / 0.0272° | 1.93 ms | 10.00 / 10.16 / 12.96 ms (2595) |
| `start_to_idle` | 4 of 4 | ok | 382 | 0 | 2.31 rev | 29 steps | 0.0110° / 0.0122° | 1.90 ms | 10.00 / 10.16 / 10.20 ms (1493) |
| `hold_750` | 4 of 4 | ok | 490 | 0 | 2.64 rev | 29 steps | 0.0095° / 0.0138° | 1.92 ms | 10.00 / 10.16 / 10.60 ms (1794) |
| `hold_1500` | 4 of 4 | ok | 936 | 0 | 2.31 rev | 29 steps | 0.0207° / 0.0289° | 1.90 ms | 10.00 / 10.16 / 10.26 ms (1794) |
| `hold_2100` | 4 of 4 | ok | 1249 | 0 | 2.31 rev | 29 steps | 0.0192° / 0.0282° | 1.91 ms | 10.00 / 10.16 / 10.62 ms (1794) |
| `overspeed` | 4 of 4 | ok | 263 | 0 | 2.64 rev | 29 steps | 0.0277° / 0.0303° | 1.92 ms | 10.00 / 10.16 / 10.27 ms (2794) |

The two `crane_l2` scenarios are the crane's own: the crane's levers move and the controller is in crane mode. The five others are Level 2's scenarios of v0.4 with `--machine crane`: engine A is held, started or tripped with engine B and the crane on the segment, and the levers stay at rest. v0.8's lever steps are left out: they move the hoist lever (OC_OPERATOR), which the controller in crane mode does not read.

## The two crane scenarios

The hoist lever, or the hoist and slew levers together, step from 0 to 100 % at 6 s with 60 t on eight falls, from 1000 rpm. They are released at 16 s.

| | `hoist_step_heavy` board | in memory | `hoist_and_slew_heavy` board | in memory |
|---|---|---|---|---|
| speed with flow: TSC1 at 1900 rpm (CS1) | 1813 ms after the step | 1791 ms | 1813 ms | 1791 ms |
| the pump's flow delivered (CP1) | 4770 ms | 4631 ms | 4825 ms | 4671 ms |
| engine A's lowest speed after the step | 997.1 rpm | | 997.5 rpm | |
| engine A's highest speed after the release | 2247 rpm | 2277 rpm | 2241 rpm | 2280 rpm |
| back within 0.5 % of 1000 rpm (R2) | 2252 ms after the release | 2565 ms | 2232 ms | 2942 ms |

Engine A does not dip at the step. Speed with flow raises the request at 500 rpm/s while the pump's ramp brings the flow up, so the engine is already rising when the load comes. **At the release, the overshoot comes within 53 rpm of the controller's overspeed fault (2300 rpm) on the board, and within 20 rpm in memory.** The pump's 955 Nm goes at once (v0.8: the pump command falls at once) while the engine runs at 1900 rpm, and the governor needs about 1.9 s to bring it back. No criterion failed and no FAULT followed (CZ1), but the margin is small. This is written down as a finding, not changed here.

## The address claims on the bus

Each scenario's `candump` log starts after the NUCLEO's reset, so the ECU's power-on claim is not in it. Its claim at power-on, with the 250 ms wait, is measured in [2026-12-06-v09-ecu-claim](../2026-12-06-v09-ecu-claim/). Here the board's ECU answers the controller's Request for Address Claimed with `18EEFF00#0100E0FF00000030` (NAME `0x30000000FFE00001`). Engine B, simulated on the host, claims `0x01` on the same bus with `18EEFF01#0200E0FF08000030`. The controller's own Request and claim go out as it starts, before `candump` is reading, so they are not in the logs. Its TSC1 to `0x00` (`0C000027`, 2596 frames in `hoist_step_heavy`) shows that it found its engine by NAME: without that it sends no TSC1.

After each run the controller's log ends in `FAULT: stall`, about 2.5 s after the scenario's end. The plant stops when `open-crank-hil` exits, while the controller still runs. That is outside the run and graded by no criterion.

## Files

For each scenario: `<name>.txt` (the runner's output), `.verdicts.csv`, `.trace.csv`, `.frames.csv`, `.jitter.csv`, `.budget.csv` (open-tick's budget of the hard run), `.candump.log.gz` (the bus with the kernel's timestamps), `.mc.log` (the controller's output) and `.usart2.log` (the ECU's serial lines). `meta.txt` and `summary.txt` are hilrun's; `hilrun_stdout.txt` is its whole output.

After the run, one criterion's text changed in the repository: CP1 of `hoist_and_slew_heavy`, which named a requirement in the middle of its text, which `tools/check_requirements.py` refuses. Its condition and window are the same, so the verdicts here keep the old text.
