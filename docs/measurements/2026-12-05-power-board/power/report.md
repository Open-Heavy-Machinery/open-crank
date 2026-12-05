# open-crank bench report

| | |
|---|---|
| Date | 2026-12-05 15:38:32 +0900 |
| open-crank commit | d464752 |
| Firmware (ELF SHA-256) | oc-stm32g4-pms.elf 432b266e7e5b7b82… |
| Toolchain | arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119 |
| OpenOCD | Open On-Chip Debugger 0.11.0 |
| ST-LINK | usb-STMicroelectronics_STLINK-V3_<serial>-if02 |
| USB-CAN adapter | usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00 |
| CAN interface | can0 |

## 1. Bus round trip (echo firmware)

| Sent | Lost | min | p50 | p99 | max | Limits | Result |
|---|---|---|---|---|---|---|---|
| 1000 | 0 | 1.331 ms | 1.768 ms | 2.039 ms | 2.096 ms | lost 0, p99 ≤ 5.0 ms | OK |

Reference bench: p50 1.499 ms, p99 1.735 ms, 0 lost (2026-11-24).

## 2. Acceptance suite on the board (reference controller)

Each scenario after a software reset of the board. Reactions in ms, with the reference bench's in brackets; a reaction matches when it is within one 10 ms step of the reference.

| Scenario | Result | Late steps | Reactions (reference) | pms_step max (cycles, µs) |
|---|---|---|---|---|
| `power/blackout_recovery` | PASS 11/11 | 0 | B4 200 (no reference), B5 200 (no reference), B6 14900 (no reference) | 13660, 80.4 |
| `power/close_refused` | PASS 7/7 | 0 | R1 100 (no reference), R2 27530 (no reference) | 14689, 86.4 |
| `power/load_step_sharing` | PASS 10/10 | 0 | S3 2900 (no reference), S4 1400 (no reference) | 13655, 80.3 |
| `power/set_lost` | PASS 10/10 | 0 | L1 600 (no reference), L2 3600 (no reference), L3 17600 (no reference), L4 1110 (no reference), L5 4120 (no reference) | 13702, 80.6 |
| `power/standby_start_on_load` | PASS 10/10 | 0 | T2 20130 (no reference), T4 23200 (no reference) | 14537, 85.5 |
| `power/switchboard_status_lost` | PASS 7/7 | 0 | W2 1100 (no reference), W3 130 (no reference) | 13660, 80.4 |
| `power/tsc1_lost` | PASS 7/7 | 0 | N1 1110 (no reference), N2 20530 (no reference) | 14329, 84.3 |

worst observed pms_step: 14689 cycles (86.4 µs, 0.86 % of the 10 ms period), in `power/close_refused`

pms_step max: the firmware's `pms_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## 2b. Bus load and the board's queues

| Scenario | Frames/s | Bus load, mean (largest second) | With the intermission | TX queue max | TX dropped | RX FIFO lost |
|---|---|---|---|---|---|---|
| `power/blackout_recovery` | 666.5 | 36.9 % (37.1 %) | 37.7 % (37.9 %) | 3 | 0 | 0 |
| `power/close_refused` | 666.5 | 36.9 % (37.1 %) | 37.7 % (37.9 %) | 3 | 0 | 0 |
| `power/load_step_sharing` | 666.5 | 37.1 % (37.3 %) | 37.9 % (38.1 %) | 3 | 0 | 0 |
| `power/set_lost` | 608.1 | 33.7 % (37.1 %) | 34.4 % (37.9 %) | 3 | 0 | 0 |
| `power/standby_start_on_load` | 645.9 | 35.7 % (37.1 %) | 36.5 % (37.9 %) | 3 | 0 | 0 |
| `power/switchboard_status_lost` | 657.0 | 36.4 % (37.1 %) | 37.2 % (37.9 %) | 3 | 0 | 0 |
| `power/tsc1_lost` | 619.1 | 34.3 % (37.1 %) | 35.0 % (37.9 %) | 3 | 0 | 0 |

Bus load: every frame of the scenario's candump log (the first second left out), each counted bit by bit with its stuff bits (tools/board/busload.py), over 250000 bit/s; the largest one-second window in brackets. A measurement, not a criterion of BENCH OK. A frame the board dropped (TX dropped) or could not receive (RX FIFO lost) is a problem.

## Verdict

**BENCH OK**: the round trip is within its limits, every scenario passes with 0 late steps, and every reaction is within one step of the reference bench.
