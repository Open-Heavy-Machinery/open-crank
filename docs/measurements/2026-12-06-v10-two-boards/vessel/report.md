# open-crank bench report

| | |
|---|---|
| Date | 2026-12-06 21:20:42 +0900 |
| open-crank commit | 73b6086 (with local changes) |
| Firmware (ELF SHA-256) | oc-stm32g4-propulsion.elf 4929864d83eefc73… |
| Toolchain | arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119 |
| OpenOCD | Open On-Chip Debugger 0.11.0 |
| ST-LINK | usb-STMicroelectronics_STLINK-V3_<serial>-if02 |
| USB-CAN adapter | usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00 |
| CAN interface | can0 |

## 1. Bus round trip (echo firmware)

| Sent | Lost | min | p50 | p99 | max | Limits | Result |
|---|---|---|---|---|---|---|---|
| 1000 | 0 | 1.291 ms | 1.606 ms | 1.847 ms | 1.938 ms | lost 0, p99 ≤ 5.0 ms | OK |

Reference bench: p50 1.499 ms, p99 1.735 ms, 0 lost (2026-11-24).

## 2. Acceptance suite on the board (reference controller)

Each scenario after a software reset of the board. Reactions in ms, with the reference bench's in brackets; a reaction matches when it is within one 10 ms step of the reference.

| Scenario | Result | Late steps | Reactions (reference) | pc_step max (cycles, µs) |
|---|---|---|---|---|
| `vessel/crash_stop` | PASS 5/5 | 0 | L1 100 (no reference), L2 180 (no reference) | 3093, 18.2 |
| `vessel/engine_status_lost` | PASS 5/5 | 0 | L1 100 (no reference), D1 980 (no reference), D2 980 (no reference) | 3144, 18.5 |
| `vessel/heavy_running` | PASS 4/4 | 0 | L1 100 (no reference) | 3093, 18.2 |
| `vessel/lube_oil_shutdown` | PASS 6/6 | 0 | U1 1180 (no reference), U2 1980 (no reference), R1 970 (no reference), R2 170 (no reference) | 3093, 18.2 |
| `vessel/propeller_emergence` | PASS 5/5 | 0 | L1 100 (no reference), E1 470 (no reference), E2 970 (no reference) | 3093, 18.2 |
| `vessel/remote_orders_lost` | PASS 4/4 | 0 | L1 100 (no reference) | 3093, 18.2 |
| `vessel/slowdown` | PASS 4/4 | 0 | L1 100 (no reference) | 3093, 18.2 |
| `vessel/start_ahead` | PASS 5/5 | 0 | L1 100 (no reference) | 3093, 18.2 |
| `vessel/start_air_exhausted` | PASS 4/4 | 0 | L1 100 (no reference) | 3093, 18.2 |

worst observed pc_step: 3144 cycles (18.5 µs, 0.18 % of the 10 ms period), in `vessel/engine_status_lost`

pc_step max: the firmware's `pc_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## Verdict

**BENCH OK**: the round trip is within its limits, every scenario passes with 0 late steps, and every reaction is within one step of the reference bench.
