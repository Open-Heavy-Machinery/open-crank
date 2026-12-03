# `mixed` on the board (2026-12-03)

The machine `mixed`, a `d936la6` (engine A) and a `d9508a7` (engine B), against the reference controller with J1939-81 (`oc-stm32g4-demo-claim`) on a NUCLEO-G431KB. This is Level 1: the board is the controller, and both engines are simulated on the host. "SIL only" for `mixed` means that it has no Level 2, since `d9508a7` has no Level 2 section. The v0.5 design allowed this run but did not require it. How the two-engine machines work: [docs/acceptance.md, "Two-engine machines"](../../acceptance.md#two-engine-machines-v05) and [docs/bus-interface.md, "Address claiming"](../../bus-interface.md#address-claiming-j1939-81).

**Run:** `tools/board/bench.sh --iface can0 --machine mixed`.

- open-crank `v0.5.0` (commit `9ab670f`); Arm GNU Toolchain 14.2.rel1; the CMake build.
- CAN on the CANable 2 at 250 kbit/s (`can0`); the board was reset before each scenario. The host's load average was 1.15 at the start.
- The ST-LINK's and the adapter's serial numbers are masked (`<serial>`), and the scenario paths are relative to the repository.

| Scenario | Criteria | Late steps | Reactions on the board | In memory |
|---|---|---|---|---|
| `engine_a_faults` | 9 of 9 | 0 | S2 1000, E1 30, E2 200, F1 1020 ms | S2 990, E1 20, E2 210, F1 260 ms |
| `engine_b_faults` | 8 of 8 | 0 | S2 1000, E1 30 ms | S2 990, E1 20 ms |
| `hoist_step` | 9 of 9 | 0 | S2 1000, H2 20, H3 20 ms | S2 990, H2 20, H3 20 ms |

- **Round trip:** 1000 sent, 0 lost, p50 1.498 ms, p99 1.731 ms.
- **Worst observed `mc_step`:** 4334 cycles (25.5 µs), the same as on `twin` ([2026-12-03-claim-board](../2026-12-03-claim-board/README.md)). This is an observation, not a bound.
- **Board against memory:** every reaction is within 10 ms of the in-memory run except F1. On the board the controller starts before the bench, so its DM1 period falls elsewhere than in memory, as on `twin` ([2026-12-03-claim-board](../2026-12-03-claim-board/README.md)). F1 is 1020 ms on the board and 260 ms in memory, and both are within the criterion's 1.1 s.
- **Engine B,** the `d9508a7`, changes nothing the controller sees. Its reactions are the same as `twin`'s on the board, within one 10 ms step.

**Files** (`mixed/`):
- `report.md` and `meta.txt`, from `bench.sh`;
- `rtt.txt`, the round trip;
- for each scenario, its report (`.txt`), trace (`.csv`), verdicts (`.verdicts.csv`) and worst `mc_step` (`.mc_step.txt`).
