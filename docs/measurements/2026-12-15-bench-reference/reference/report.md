# open-crank bench report

| | |
|---|---|
| Date | 2026-12-15 22:46:34 +0900 |
| open-crank commit | 4c3109c |
| Firmware (ELF SHA-256) | oc-stm32g4-demo.elf 8d947e270a80e4eb… |
| Toolchain | arm-none-eabi-gcc (Arm GNU Toolchain 14.2.Rel1 (Build arm-14.52)) 14.2.1 20241119 |
| OpenOCD | Open On-Chip Debugger 0.11.0 |
| ST-LINK | usb-STMicroelectronics_STLINK-V3_<serial>-if02 |
| USB-CAN adapter | usb-Openlight_Labs_CANable2_b158aa7_github.com_normaldotcom_canable2.git_<serial>-if00 |
| CAN interface | can0 |

## 1. Bus round trip (echo firmware)

| Sent | Lost | min | p50 | p99 | max | Limits | Result |
|---|---|---|---|---|---|---|---|
| 1000 | 0 | 1.280 ms | 1.561 ms | 1.785 ms | 1.882 ms | lost 0, p99 ≤ 5.0 ms | OK |

Reference bench: p50 1.499 ms, p99 1.735 ms, 0 lost (2026-11-24).

## 2. Acceptance suite on the board (reference controller)

Each scenario after a software reset of the board. Reactions in ms, with the reference bench's in brackets; a reaction matches when it is within one 10 ms step of the reference.

| Scenario | Result | Late steps | Reactions (reference) | mc_step max (cycles, µs) |
|---|---|---|---|---|
| `cold_start` | PASS 6/6 | 0 | S2 990 (990) | 5377, 31.6 |
| `engine_dtc_amber` | PASS 9/9 | 0 | S2 990 (990), **E1 1720 (30)**, A1 600 (600), **A3 700 (600)** | 5406, 31.8 |
| `engine_dtc_red` | PASS 11/11 | 0 | S2 990 (990), **E1 1010 (20)**, R1 20 (10), R2 530 (540), F1 990 (no reference), F2 490 (no reference) | 5406, 31.8 |
| `engine_dtc_red_and_amber` | PASS 7/7 | 0 | S2 990 (990), M1 120 (110), F1 1000 (no reference) | 5406, 31.8 |
| `engine_status_delay` | PASS 11/11 | 0 | S2 990 (1000), **E1 1010 (20)**, D1 200 (200), D2 530 (540), F1 990 (no reference), F2 490 (no reference) | 5406, 31.8 |
| `engine_status_jitter` | PASS 7/7 | 0 | S2 990 (990), **J2 1010 (30)** | 5406, 31.8 |
| `engine_status_loss` | PASS 8/8 | 0 | S2 990 (990), **E1 1000 (20)**, E2 210 (210), F1 1000 (no reference) | 5406, 31.8 |
| `hoist_step` | PASS 8/8 | 0 | S2 990 (1000), **H2 1710 (20)**, H3 20 (30) | 5406, 31.8 |
| `mc_bus_off` | PASS 10/10 | 0 | S2 990 (1000), B1 710 (710), B2 530 (540), F1 990 (no reference), F2 490 (no reference) | 5377, 31.6 |
| `override_ignored` | PASS 6/6 | 0 | O1 1500 (1500), F1 1500 (no reference) | 5223, 30.7 |
| `overspeed` | PASS 7/7 | 0 | S2 990 (990), V1 640 (640), F1 990 (no reference) | 5377, 31.6 |
| `speed_command_corrupt` | PASS 10/10 | 0 | S2 990 (1000), K1 710 (720), K2 530 (540), F1 990 (no reference), F2 490 (no reference) | 5377, 31.6 |
| `speed_command_intermittent` | PASS 7/7 | 0 | S2 990 (1000), **I2 1010 (20)** | 5406, 31.8 |
| `speed_command_loss` | PASS 10/10 | 0 | S2 990 (990), L1 710 (710), L2 530 (530), F1 990 (no reference), F2 490 (no reference) | 5377, 31.6 |
| `target_above_high_idle` | PASS 5/5 | 0 | S2 990 (990) | 5487, 32.3 |

worst observed mc_step: 5487 cycles (32.3 µs, 0.32 % of the 10 ms period), in `target_above_high_idle`

mc_step max: the firmware's `mc_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## Verdict

**BENCH DOES NOT MATCH THE REFERENCE**

- engine_dtc_amber: E1 reaction 1720 ms, reference 30 ms
- engine_dtc_amber: A3 reaction 700 ms, reference 600 ms
- engine_dtc_red: E1 reaction 1010 ms, reference 20 ms
- engine_status_delay: E1 reaction 1010 ms, reference 20 ms
- engine_status_jitter: J2 reaction 1010 ms, reference 30 ms
- engine_status_loss: E1 reaction 1000 ms, reference 20 ms
- hoist_step: H2 reaction 1710 ms, reference 20 ms
- speed_command_intermittent: I2 reaction 1010 ms, reference 20 ms
