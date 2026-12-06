# open-crank bench report

| | |
|---|---|
| Date | 2026-12-06 21:33:22 +0900 |
| open-crank commit | 73b6086 (with local changes) |
| Firmware (ELF SHA-256) | oc-stm32g4-pms.elf ef210fd058400437… |
| Toolchain | arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119 |
| OpenOCD | Open On-Chip Debugger 0.11.0 |
| ST-LINK | usb-STMicroelectronics_STLINK-V3_<serial>-if02 |
| USB-CAN adapter | usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00 |
| CAN interface | can0 |

## 1. Bus round trip (echo firmware)

| Sent | Lost | min | p50 | p99 | max | Limits | Result |
|---|---|---|---|---|---|---|---|
| 1000 | 0 | 1.294 ms | 1.735 ms | 1.957 ms | 2.028 ms | lost 0, p99 ≤ 5.0 ms | OK |

Reference bench: p50 1.499 ms, p99 1.735 ms, 0 lost (2026-11-24).

## 2. Acceptance suite on the board (reference controller)

Each scenario after a software reset of the board. Reactions in ms, with the reference bench's in brackets; a reaction matches when it is within one 10 ms step of the reference.

| Scenario | Result | Late steps | Reactions (reference) | pms_step max (cycles, µs) |
|---|---|---|---|---|
| `power/blackout_recovery` | PASS 11/11 | 0 | B4 200 (no reference), B5 300 (no reference), B6 15400 (no reference) | 13655, 80.3 |
| `power/close_refused` | PASS 7/7 | 0 | R1 100 (no reference), R2 24430 (no reference) | 14684, 86.4 |
| `power/load_step_sharing` | PASS 10/10 | 0 | S3 2900 (no reference), S4 1400 (no reference) | 13655, 80.3 |
| `power/set_lost` | PASS 10/10 | 0 | L1 600 (no reference), L2 3600 (no reference), L3 17600 (no reference), L4 980 (no reference), L5 3970 (no reference) | 13655, 80.3 |
| `power/standby_start_on_load` | PASS 10/10 | 0 | T2 26120 (no reference), T4 23100 (no reference) | 14538, 85.5 |
| `power/switchboard_status_lost` | PASS 7/7 | 0 | W2 980 (no reference), W3 970 (no reference) | 13655, 80.3 |
| `power/tsc1_lost` | PASS 7/7 | 0 | N1 1970 (no reference), N2 23730 (no reference) | 14287, 84.0 |

worst observed pms_step: 14684 cycles (86.4 µs, 0.86 % of the 10 ms period), in `power/close_refused`

pms_step max: the firmware's `pms_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## 2b. Bus load and the board's queues

| Scenario | Frames/s | Bus load, mean (largest second) | With the intermission | TX queue max | TX dropped | RX FIFO lost |
|---|---|---|---|---|---|---|
| `power/blackout_recovery` | 667.1 | 37.0 % (37.1 %) | 37.8 % (37.9 %) | 3 | 0 | 0 |
| `power/close_refused` | 667.1 | 36.9 % (37.1 %) | 37.7 % (37.9 %) | 3 | 0 | 0 |
| `power/load_step_sharing` | 667.1 | 37.1 % (37.4 %) | 37.9 % (38.2 %) | 3 | 0 | 0 |
| `power/set_lost` | 608.8 | 33.7 % (37.1 %) | 34.4 % (37.9 %) | 3 | 0 | 0 |
| `power/standby_start_on_load` | 646.5 | 35.8 % (37.1 %) | 36.5 % (37.9 %) | 3 | 0 | 0 |
| `power/switchboard_status_lost` | 657.7 | 36.5 % (37.1 %) | 37.2 % (37.9 %) | 3 | 0 | 0 |
| `power/tsc1_lost` | 622.9 | 34.5 % (37.1 %) | 35.2 % (38.0 %) | 3 | 0 | 0 |

Bus load: every frame of the scenario's candump log (the first second left out), each counted bit by bit with its stuff bits (tools/board/busload.py), over 250000 bit/s; the largest one-second window in brackets. A measurement, not a criterion of BENCH OK. A frame the board dropped (TX dropped) or could not receive (RX FIFO lost) is a problem.

## Verdict

**BENCH OK**: the round trip is within its limits, every scenario passes with 0 late steps, and every reaction is within one step of the reference bench.
