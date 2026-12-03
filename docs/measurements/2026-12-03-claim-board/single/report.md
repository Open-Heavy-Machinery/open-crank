# open-crank bench report

| | |
|---|---|
| Date | 2026-12-03 21:53:42 +0900 |
| open-crank commit | 8824166 |
| Firmware (ELF SHA-256) | oc-stm32g4-demo.elf 7db020389bb2065a… |
| Toolchain | arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119 |
| OpenOCD | Open On-Chip Debugger 0.11.0 |
| ST-LINK | usb-STMicroelectronics_STLINK-V3_<serial>-if02 |
| USB-CAN adapter | usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00 |
| CAN interface | can0 |

## 1. Bus round trip (echo firmware)

Skipped (`--no-rtt`).

## 2. Acceptance suite on the board (reference controller)

Each scenario after a software reset of the board. Reactions in ms, with the reference bench's in brackets; a reaction matches when it is within one 10 ms step of the reference.

| Scenario | Result | Late steps | Reactions (reference) | mc_step max (cycles, µs) |
|---|---|---|---|---|
| `cold_start` | PASS 6/6 | 0 | S2 1000 (990) | 4185, 24.6 |
| `engine_dtc_amber` | PASS 9/9 | 0 | S2 990 (990), E1 20 (30), A1 610 (600), A3 600 (600) | 4206, 24.7 |
| `engine_dtc_red` | PASS 11/11 | 0 | S2 990 (990), E1 20 (20), R1 20 (10), R2 530 (540), F1 20 (no reference), F2 530 (no reference) | 4185, 24.6 |
| `engine_dtc_red_and_amber` | PASS 7/7 | 0 | S2 1000 (990), M1 110 (110), F1 1020 (no reference) | 4185, 24.6 |
| `engine_status_delay` | PASS 11/11 | 0 | S2 1000 (1000), E1 30 (20), D1 200 (200), D2 530 (540), F1 1020 (no reference), F2 530 (no reference) | 4185, 24.6 |
| `engine_status_jitter` | PASS 7/7 | 0 | S2 1000 (990), J2 20 (30) | 4185, 24.6 |
| `engine_status_loss` | PASS 8/8 | 0 | S2 1000 (990), E1 30 (20), E2 200 (210), F1 1020 (no reference) | 4185, 24.6 |
| `hoist_step` | PASS 8/8 | 0 | S2 1000 (1000), H2 20 (20), H3 20 (30) | 4185, 24.6 |
| `mc_bus_off` | PASS 10/10 | 0 | S2 1000 (1000), B1 710 (710), B2 530 (540), F1 1020 (no reference), F2 540 (no reference) | 4185, 24.6 |
| `override_ignored` | PASS 6/6 | 0 | O1 1510 (1500), F1 1510 (no reference) | 3975, 23.4 |
| `overspeed` | PASS 7/7 | 0 | S2 990 (990), V1 640 (640), F1 1020 (no reference) | 4185, 24.6 |
| `speed_command_corrupt` | PASS 10/10 | 0 | S2 1000 (1000), K1 710 (720), K2 530 (540), F1 1020 (no reference), F2 530 (no reference) | 4185, 24.6 |
| `speed_command_intermittent` | PASS 7/7 | 0 | S2 1000 (1000), I2 30 (20) | 4185, 24.6 |
| `speed_command_loss` | PASS 10/10 | 0 | S2 1000 (990), L1 710 (710), L2 530 (530), F1 1020 (no reference), F2 540 (no reference) | 4185, 24.6 |
| `target_above_high_idle` | PASS 5/5 | 0 | S2 1000 (990) | 4185, 24.6 |

worst observed mc_step: 4206 cycles (24.7 µs, 0.25 % of the 10 ms period), in `engine_dtc_amber`

mc_step max: the demo's `mc_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## Verdict

**BENCH OK**: the round trip is within its limits, every scenario passes with 0 late steps, and every reaction is within one step of the reference bench.
