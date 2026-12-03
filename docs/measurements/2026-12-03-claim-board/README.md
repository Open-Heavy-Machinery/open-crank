# The claiming controller on the board (2026-12-03)

open-crank v0.5, step 5: the reference controller with J1939-81 (`oc-stm32g4-demo-claim`) on a NUCLEO-G431KB, against the two-engine machines simulated on the host. How it works: [docs/acceptance.md, "Two-engine machines"](../../acceptance.md#two-engine-machines-v05) and [docs/bus-interface.md, "Address claiming"](../../bus-interface.md#address-claiming-j1939-81).

**Runs:** `tools/board/bench.sh --iface can0 --machine <machine>`, one per machine, and `tools/board/bench.sh --iface can0 --no-rtt` for `single` with the reference firmware `oc-stm32g4-demo`.

- open-crank commit `8824166` (the claiming firmware and the scenarios are unchanged in the next commit, which fixes only a mutant's pattern); Arm GNU Toolchain 14.2.rel1; the CMake build (Debug, `-O0`).
- CAN on the CANable 2 at 250 kbit/s (`can0`); the board reset before each scenario. The host was not idle (a browser used about 1.3 CPUs); every run still had 0 late steps.
- The ST-LINK's and the adapter's serial numbers are masked (`<serial>`), and the scenario paths are relative to the repository.

| Machine | Firmware | Scenario | Criteria | Late steps | Reactions |
|---|---|---|---|---|---|
| `twin` | `oc-stm32g4-demo-claim` | `hoist_step` | 9 of 9 | 0 | S2 990, H2 30, H3 20 ms |
| | | `engine_a_faults` | 9 of 9 | 0 | S2 1000, E1 20, E2 200, F1 1020 ms |
| | | `engine_b_faults` | 8 of 8 | 0 | S2 1000, E1 20 ms |
| | | `mc_address_lost` | 9 of 9 | 0 | S2 990, H1 20, L1 210, L2 210 ms |
| `twin_conflict_a_wins` | `oc-stm32g4-demo-claim` | `hoist_step` | 9 of 9 | 0 | S2 990, H2 20, H3 20 ms |
| `twin_conflict_b_wins` | `oc-stm32g4-demo-claim` | `engine_b_takes_address` | 9 of 9 | 0 | S2 1000, H1 20, B1 210, B2 10, B3 20 ms |
| `single` | `oc-stm32g4-demo` | the fifteen of `scenarios/` | every one | 0 | every reaction within one step of `tools/board/bench_reference.csv` (BENCH OK) |

- **Round trip** (`twin` run): 1000 sent, 0 lost, p50 1.543 ms, p99 1.739 ms.
- **Worst observed `mc_step`:** 4334 cycles (25.5 µs) with claiming; 4206 cycles (24.7 µs) on `single`. These are observations, not a bound.
- **On the board the controller starts before the bench**, so it claims `0x27` and waits 250 ms before the engines are keyed on, and binds to engine A when engine A claims `0x00` at key-on. Its DM1 period therefore falls elsewhere than in memory: `twin/engine_a_faults` F1 is 1020 ms here and 260 ms in memory, both within the criterion's 1.1 s.

Files: for each machine, `report.md` and `meta.txt` (bench.sh), and for each scenario its report (`.txt`), trace (`.csv`), verdicts (`.verdicts.csv`) and `mc_step` (`.mc_step.txt`); for `single`, the report, verdicts and `mc_step` files.
