# `bench.sh`'s reference with v0.8's pump ramp (2026-12-15)

Since v0.8 the reference controller moves the hoist pump at 50 %/s. The criteria have named that ramp since then ("within 1.8 s, its 50 %/s ramp, v0.8"), but `tools/board/bench_reference.csv` still held the v0.2.1 board's reaction times. So `bench.sh` passed every scenario and ended with "BENCH DOES NOT MATCH THE REFERENCE" on eight reactions, for example `hoist_step` H2 at 1720 ms against 20 ms (F-168). These runs record the eight rows again and check them.

**Runs:** `tools/board/bench.sh` (`single`), the reference controller `oc-stm32g4-demo` on the Level 1 NUCLEO-G431KB.

- **`reference/`**: open-crank `4c3109c` (`main`), the run the new rows come from.
- **`check/`**: `28b800c`, the same commit plus the new `bench_reference.csv`. The firmware is byte-identical in both runs (`8d947e27…`).
- Arm GNU Toolchain 14.2.rel1, the CMake build. CAN on the CANable 2 at 250 kbit/s (`can0`). The Level 2 board was halted on the bus, and the board was reset before each scenario.
- The ST-LINK's and the adapter's serial numbers are masked (`<serial>`).

**Verdict of `check/`: BENCH OK.** 15 of 15 scenarios, 122 of 122 criteria, 0 late steps, and every reaction within one 10 ms step of the reference. The round trip: 1000 sent, 0 lost, p50 1.588 ms, p99 1.804 ms.

## The eight rows

Each row moved by the ramp's time and by nothing else. The row's lever is in its criterion (`scenarios/<name>.accept.csv`).

| Scenario | Criterion | What it waits for | By the ramp | Before | `reference/` | `check/` |
|---|---|---|---|---|---|---|
| `hoist_step` | H2 | the pump at the lever's 85 % | 85 % / 50 %/s = 1.7 s | 20 | 1710 | 1710 |
| `engine_dtc_amber` | E1 | the pump at 85 % | 1.7 s | 30 | 1720 | 1710 |
| `engine_dtc_amber` | A3 | back at 1500 rpm and 85 % after the amber lamp | from the 50 % limp-home limit: 35 % / 50 %/s = 0.7 s | 600 | 700 | 700 |
| `engine_dtc_red` | E1 | the pump at 50 % | 50 % / 50 %/s = 1.0 s | 20 | 1010 | 1010 |
| `engine_status_delay` | E1 | the pump at 50 % | 1.0 s | 20 | 1010 | 1000 |
| `engine_status_jitter` | J2 | the pump at 50 % | 1.0 s | 30 | 1010 | 1000 |
| `engine_status_loss` | E1 | the pump at 50 % | 1.0 s | 20 | 1000 | 1010 |
| `speed_command_intermittent` | I2 | the pump at 50 % | 1.0 s | 20 | 1010 | 1010 |

The times are in ms. "Before" is the old reference, from v0.2.1 or v0.3.1, when the pump followed its lever within one step. Before v0.8, A3 waited for the speed to come back from the limp-home 1200 rpm (600 ms). Now the pump's return from its 50 % limit, 0.7 s, is the longer of the two.

Every other reaction matched its old reference in both runs, so those rows did not change. The eight new rows are the same eight that differed in the run of 2026-12-09 (open-crank `41b7979`), with the same times within one step.

## A run that was discarded

A first run on `4c3109c`, before these two, stopped being valid in `engine_status_jitter`. The PC stopped receiving from the CANable, and no frame on the bus was acknowledged any more. The board kept running: `rx_frames` 0, and `tx_dropped` climbing by about 200 a second. From then on every scenario failed with "no TSC1 from the board". The kernel logged nothing. Restarting `slcand` brought the bus back. This is the same symptom as run2 of open-crane's demo cut 1 (2026-12-08), there with the Level 2 board also on the bus. Its cause is not known, and the run is not kept here.
