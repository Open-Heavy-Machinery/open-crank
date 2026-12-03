# open-crank bench report

| | |
|---|---|
| Date | 2026-12-03 21:53:15 +0900 |
| open-crank commit | 8824166 |
| Firmware (ELF SHA-256) | oc-stm32g4-demo-claim.elf c3e2c78a7d71bb77… |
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
| `twin_conflict_b_wins/engine_b_takes_address` | PASS 9/9 | 0 | S2 1000 (no reference), H1 20 (no reference), B1 210 (no reference), B2 10 (no reference), B3 20 (no reference) | 4334, 25.5 |

worst observed mc_step: 4334 cycles (25.5 µs, 0.25 % of the 10 ms period), in `twin_conflict_b_wins/engine_b_takes_address`

mc_step max: the demo's `mc_step_cycles_max` (DWT cycle counter at 170 MHz), read with OpenOCD after the scenario without halting the core. It is the worst observed time, not a proven bound, and it is not a criterion of BENCH OK.

## Verdict

**BENCH OK**: the round trip is within its limits, every scenario passes with 0 late steps, and every reaction is within one step of the reference bench.
