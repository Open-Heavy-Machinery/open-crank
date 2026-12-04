# `vessel` on the board (2026-12-04)

The machine `vessel`, one `s50me` on the fixed-pitch propeller `fpp`, against the reference propulsion controller (`oc-stm32g4-propulsion`, `portable/propulsion_ctrl`) on a NUCLEO-G431KB. This is Level 1: the board is the bridge's remote control, and the engine, its control system and the propeller are simulated on the host. It is v0.6's exit criterion 4 (ROADMAP). How the vessel works: [docs/acceptance.md, "The vessel"](../../acceptance.md) and [docs/bus-interface.md, "The two-stroke engine's control interface"](../../bus-interface.md).

**Run:** `tools/board/bench.sh --machine vessel`, then `tools/board/bench.sh` for `single`.

- open-crank commit `470a1a9` (`main` at `b3eeeab` plus `bench.sh --machine vessel`); Arm GNU Toolchain 14.2.rel1; the CMake build.
- CAN on the CANable 2 at 250 kbit/s (`can0`); the board was reset before each scenario. The desktop was quiet: the browser was closed before the runs.
- The ST-LINK's and the adapter's serial numbers are masked (`<serial>`), and the scenario paths are relative to the repository.

**Verdict: BENCH OK.** Nine of nine scenarios pass, 42 of 42 criteria, 0 late steps.

| Scenario | Criteria | Late steps | Reactions on the board | In memory |
|---|---|---|---|---|
| `crash_stop` | 5 of 5 | 0 | L1 110, L2 110 ms | L1 110, L2 110 ms |
| `engine_status_lost` | 5 of 5 | 0 | L1 110, D1 1110, D2 140 ms | L1 110, D1 1010, D2 1010 ms |
| `heavy_running` | 4 of 4 | 0 | L1 100 ms | L1 110 ms |
| `lube_oil_shutdown` | 6 of 6 | 0 | U1 1100, U2 1100, R1 1170, R2 180 ms | U1 1110, U2 2010, R1 1010, R2 110 ms |
| `propeller_emergence` | 5 of 5 | 0 | L1 110, E1 480, E2 1180 ms | L1 110, E1 410, E2 1010 ms |
| `remote_orders_lost` | 4 of 4 | 0 | L1 110 ms | L1 110 ms |
| `slowdown` | 4 of 4 | 0 | L1 110 ms | L1 110 ms |
| `start_ahead` | 5 of 5 | 0 | L1 120 ms | L1 110 ms |
| `start_air_exhausted` | 4 of 4 | 0 | L1 110 ms | L1 110 ms |

"In memory" is `open-crank-accept-loop scenarios/vessel/<name>.csv --machine vessel` on the same commit.

- **Round trip:** 1000 sent, 0 lost, p50 1.674 ms, p99 1.901 ms.
- **Worst observed `pc_step`:** 3148 cycles (18.5 µs, 0.19 % of the 10 ms period), in `engine_status_lost`. This is an observation, not a bound.
- **Board against memory:** L1, L2 and U1 are within 10 ms of memory. The others differ, and every difference is within the period of the message that criterion reads:
  - **D1, D2, U2, R1, E2** read the controller's DM1 (`dm1_red_stop`, `dm1_spn`), which it sends once a second. On the board the controller starts at its reset, before the bench, so its DM1 falls at another point of the second than in memory (as F1 on `twin` and `mixed`, [2026-12-03-claim-board](../2026-12-03-claim-board/README.md)). Each differs from memory by less than 1000 ms.
  - **E1 and R2** read the order (`me_order_rpm`), as L1, L2 and U1 do. They differ from memory by 70 ms, less than one 100 ms period of OC_ME_TELEGRAPH. Why these two and not the other three was not traced further.
  - All of them are inside their criteria's windows.
- **`single` with the reference controller** (`oc-stm32g4-demo`), on the same commit right after: BENCH OK, fifteen of fifteen PASS, 0 late steps, every reaction within one step of the reference bench; round trip 0 lost, p99 1.730 ms; worst observed `mc_step` 4206 cycles (24.7 µs).

**Files:**
- `vessel/`:
  - `report.md` and `meta.txt`, from `bench.sh`;
  - `rtt.txt`, the round trip;
  - for each scenario, its report (`.txt`), trace (`.csv`), verdicts (`.verdicts.csv`) and worst `pc_step` (`.pc_step.txt`).
- `single/`: `report.md`, `meta.txt` and `rtt.txt` of the run of `single`.
