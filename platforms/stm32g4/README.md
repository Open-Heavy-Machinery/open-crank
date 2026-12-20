# STM32G4 reference board (v0.2; the engine ECU since v0.4; two boards since v1.0)

## What this is

The reference board of [v0.2](../../ROADMAP.md#v02-reference-board-on-the-bus): an STM32G431KB running the reference machine controller (`portable/machine_ctrl`), as a Level 1 device under test, against `open-crank-sil` over a real CAN bus. To set it up from nothing, follow [BRINGUP.md](BRINGUP.md). For [v0.4](../../ROADMAP.md#v04-level-2-your-firmware-as-the-engine-ecu), where the board runs as the engine ECU against a Tang Nano 20K, the wiring is in [WIRING-L2.md](WIRING-L2.md) and the firmware in [`ecu/main.c`](ecu/main.c): see [The engine ECU (Level 2)](#the-engine-ecu-level-2).

There are two ways to build it:

- **With CMake, from this repository alone** (v0.2.2): [`demo/main.c`](demo/main.c) and [`echo/main.c`](echo/main.c) are complete firmware, with the board set-up in [`board/`](board/). This is the reference for tests and automation: see [Build and program without CubeIDE](#build-and-program-without-cubeide).
- **With STM32CubeIDE**, the entry point for beginners and for applications that depend on CubeIDE: [`demo/main_user_code.c`](demo/main_user_code.c) holds only the `USER CODE` zones of a CubeIDE project's `main.c`, and [`echo/main_user_code.c`](echo/main_user_code.c) the same for the round-trip echo. Follow [BRINGUP.md](BRINGUP.md). Test automation does not use this path.

Both have the same behaviour; when one changes, the other must follow.

## Hardware

**Bill of materials** (the maintainer's bench)

| Qty | Part | Notes |
|---|---|---|
| 1 | NUCLEO-G431KB | STM32G431KB; powered and programmed through its micro-USB (ST-LINK) |
| 1 | MCP2562FD CAN transceiver, DIP-8 | on a breadboard; VDD from the Nucleo's 5V, VIO from its 3V3 |
| 1 | USB-CAN adapter compatible with CANable 2.0 (slcan firmware), USB-C | its on-board 120 Ω termination enabled with its jumper |
| 1 | 120 Ω resistor, ±5 % | between CANH and CANL at the transceiver: the other end of the bus |
| 1 | breadboard and jumper wires | |
| 1 | micro-USB cable | for the Nucleo |
| 1 | USB-C cable | for the adapter (USB-C to USB-C or to USB-A, as the PC needs) |
| 2 | 100 nF ceramic capacitors | **recommended, not fitted on the maintainer's bench**: decoupling at the transceiver's VDD and VIO pins, as its datasheet recommends |

**Wiring**

| MCP2562FD pin | Connects to |
|---|---|
| 1 TXD | PA12 (FDCAN1_TX) |
| 2 VSS | GND |
| 3 VDD | 5V of the Nucleo |
| 4 RXD | PA11 (FDCAN1_RX) |
| 5 VIO | 3V3 of the Nucleo |
| 6 CANL | CANL of the adapter |
| 7 CANH | CANH of the adapter |
| 8 STBY | GND (normal mode) |

The 120 Ω resistor goes between pins 6 and 7; with the adapter's termination on, the bus has one terminator at each end (about 60 Ω between CANH and CANL with everything unpowered). VIO at 3.3 V keeps TXD and RXD at the STM32's logic level while the bus side runs from 5 V. Pin numbers are those of Microchip's MCP2562FD datasheet; check them against your copy.

## Build and program without CubeIDE

On a Linux PC (Debian or Ubuntu), with the Nucleo on USB:

```sh
tools/board/setup.sh          # checks the PC; installs what is missing after asking
tools/board/flash.sh demo     # builds, programs, verifies and starts the reference controller
tools/board/reset.sh          # resets the board, as the reset button does
```

- `setup.sh` installs `openocd`, `can-utils`, `cmake` and a host compiler with `apt` (it asks first), and the pinned Arm GNU Toolchain 14.2.rel1 into `~/.cache/open-crank` without `sudo` ([`tools/board/arm_toolchain.sh`](../../tools/board/arm_toolchain.sh), SHA-256 checked). It reports, and never changes, group membership (`plugdev`, `dialout`) and whether an ST-LINK and a USB-CAN adapter are plugged in. `--check` installs nothing.
- `flash.sh echo` programs the round-trip echo instead. `--no-build` programs what is already built.
- `flash.sh demo-claim` (v0.5) programs `oc-stm32g4-demo-claim`, the reference controller built with `OC_MC_ADDRESS_CLAIMING`. It claims `0x27` and follows its engine by NAME (J1939-81), as the two-engine machines (`twin`, `mixed`, …) expect. `oc-stm32g4-demo` does not claim, as the machine `single` expects.
- `flash.sh demo-crane` (v1.0) programs `oc-stm32g4-demo-crane`, the claiming controller in crane mode (`McParams.crane`): the Level 1 board of [the two-board bench](#two-boards-on-one-bench-v10).
  - Since v1.3.0, `demo-crane` also drives two optional LEDs that show the load moment limiter, so that a viewer can see the board is the controller: green on PB4, red on PB6, each pin through 1 kΩ to the LED's anode, its cathode to GND. In RUN: green steady below 90 % (normal), red blinking at 2 Hz from 90 % (warning), red steady from 100 % or with the sensors stale (the cut). In FAULT, red steady. While the controller waits for its engine, or when the board is reset or stops, both are off. They show the state the board sends in OC_CRANE_VALVES. Without the LEDs fitted, nothing changes.
  - After v1.3.0, a third optional LED on PB3 (D13), wired the same way, is the **bus heartbeat**: on while the board receives frames, off once 200 ms pass without one, so a bus that stops (the cable pulled, the adapter stopped) shows on camera. It also shows the board's own bus-off, for instance after a cable is pulled and plugged in while frames flow: up to v1.3.0 the FDCAN then stayed off the bus until a reset; since SR-44 the controller's firmware rejoins by itself within milliseconds, so the LED comes back as soon as frames do. It counts every extended frame, whoever sent it: with a Level 2 board running on the same bus, it stays on. PB3 is otherwise the ST-LINK's SWO through SB4, which nothing here uses.
  - **The LEDs belong on the Level 1 board only.** On a board wired for Level 2, PB4 and PB6 are injectors 4 and 6, wired to the Tang ([WIRING-L2.md](WIRING-L2.md)). `demo-crane` flashed onto that board would drive the limiter's state onto those two lines, and the Tang would capture its edges as injections. On the two-board bench, name each board by its serial ([Two boards on one bench](#two-boards-on-one-bench-v10)), so that each gets its own firmware.
- `--serial <ST-LINK serial>` (or `OC_STLINK_SERIAL`) names the board, for `flash.sh`, `reset.sh` and every other tool here. With one ST-LINK connected it may be left out; with two, the tools refuse to run without it (F-105).
- `flash.sh propulsion` (v0.6) programs `oc-stm32g4-propulsion`, the reference propulsion controller (`portable/propulsion_ctrl`) for the machine `vessel`: it follows the bridge lever (OC_ME_BRIDGE) and sends OC_ME_TELEGRAPH to the two-stroke engine.
- `flash.sh pms` (v0.7) programs `oc-stm32g4-pms`, the reference power management system (`portable/pms_ctrl`) for the machine `power`: it sends TSC1 to the four generator sets (two per 10 ms step, each set every 20 ms) and OC_EP_BREAKER to the switchboard. `pms_step` returns up to four frames and the FDCAN has three transmit buffers, so the frames wait in a queue of the firmware's own (eight frames) and go into the buffers as they free, in order; the loop never blocks. The firmware counts the queue's deepest point (`tx_queue_max`), frames lost because it was full (`tx_dropped`) and frames the FDCAN lost because RX FIFO 0 was full (`rx_fifo_lost`).
- Programming and reset go through the Nucleo's on-board ST-LINK with OpenOCD (`interface/stlink.cfg`, `target/stm32g4x.cfg`); the reset is a system reset over SWD, no wire to add.

Or by hand, with the pinned toolchain first on `PATH`:

```sh
cmake -S platforms/stm32g4 -B build-stm32g4 -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/arm-none-eabi.cmake
cmake --build build-stm32g4
openocd -f interface/stlink.cfg -f target/stm32g4x.cfg -c "program build-stm32g4/oc-stm32g4-demo.elf verify reset exit"
```

The build type defaults to Debug (`-O0 -g`), as CubeIDE's, which is how the execution times below were measured. CI builds every firmware on every push (job `firmware`) and keeps the ELF, BIN and MAP files as an artefact.

### The Level 2 harness check

For v0.4's wiring to a Tang Nano 20K, `tools/board/wirecheck.py` checks each wire on its own. The NUCLEO runs `oc-stm32g4-wirecheck`: it counts the crank and cam edges it receives, sums the crank's tooth periods, and reports both on its virtual COM port once a second. open-tick's `otk-hard-probe wires` turns a 60-2 crank on the bridge and captures the six injector lines. Once the bridge is running, the script asks the NUCLEO, over the same virtual COM port, for a counted series of bursts (`bursts <hz> <n>`): in each, injector k goes high for k × 100 µs. Every channel must then capture exactly n pulses, so a single lost capture shows.

```sh
eval "$(<open-tick>/tools/fpga_toolchain.sh)"     # openFPGALoader
tools/board/wirecheck.py --probe <open-tick build>/otk-hard-probe \
    --bitstream <open-tick>/build-gateware/bridge.fs [--seconds 10] [--rpm 1500] \
    [--inj-hz 10] [--lines crank,cam,inj1] [--out DIR]
```

- `--inj-hz` sets the bursts a second (1–100, dividing 1000; default 10). The bursts start 3 s into the run and end 2 s before it, so `--seconds` must be over 5.
- The crank line also gives the tooth period as TIM2 reads it, the gap excluded, over the seconds wholly inside the steady run: mean, standard deviation, max − min and the largest deviation from the mean, in ns of the NUCLEO's clock. That clock is the HSI ([Clock](#stm32cubeide-project): about −0.27 % against the host), so these numbers are the bridge's jitter plus the NUCLEO's own: an upper bound for the bridge.
- `--out DIR` keeps the NUCLEO's lines (`nucleo.log`) and the probe's output (`probe.txt`).

One line per wire, `ok` or `FAIL` with the reason: no pulse (open), the wrong width (crossed with the injector that width belongs to), or the wrong tooth count or speed. Exit 0 every checked line ok, 1 a line failed, 2 the bench is not ready. Program `demo` again afterwards for the bench check.

### The engine ECU (Level 2)

`oc-stm32g4-ecu` ([`ecu/main.c`](ecu/main.c), `tools/board/flash.sh ecu`) is v0.4's reference engine ECU: the logic of [`portable/engine_ecu`](../../portable/engine_ecu) on the pins of [WIRING-L2.md](WIRING-L2.md). The firmware only sets up the timers, the interrupt, CAN and the UART ([docs/porting.md](../../docs/porting.md#the-engine-ecu-level-2)); registers through CMSIS beyond `board_init()`'s HAL clock and FDCAN set-up.

- **The wheel** runs in TIM2's interrupt. TIM2 is free-running, 32 bits at 170 MHz; CH1 (PA0) captures every rising crank edge and CH2 (PA1) every rising cam edge, each with a pull-down and a 47 ns input filter. The interrupt calls `ecu_wheel_tooth()` and `ecu_wheel_cam()` (the earlier of the two first, when both are pending) and, from a CH3 compare every 50 ms, `ecu_wheel_poll()`.
- **The injectors** are timers in one-pulse mode: injectors 1–3 on TIM1 CH1–3 (PA8, PA9, PA10), 4 and 5 on TIM3 CH1–2 (PB4, PB5), 6 on TIM4 CH1 (PB6). Each is a slave in trigger mode on `tim_itr1`, which is `tim2_trgo` for TIM1, TIM3 and TIM4 (RM0440, tables 267 and 291), and TIM2's TRGO is "Compare Pulse" (MMS = 011): a pulse at every CH1 capture. When `ecu_wheel_tooth()` returns an `EcuArm`, the interrupt programs that injector's timer, still stopped: the delay in its CCR, delay + width − 1 in ARR (PWM mode 2: high from CCR to ARR), and a prescaler so that both fit in 16 bits (it divides by 1 while delay + width is under 65 000 ticks, by 19 at 200 rpm). It sets the other channels of that timer to forced low and enables the trigger. **The next crank edge starts the counter in hardware**, and the compare match and the update set both edges: no injector edge is set by software, so interrupt latency does not move an injection. At that next edge the interrupt disables the trigger again, so each arming fires once; it counts the arming as *fired* if the counter is running then, and as *missed* if it is not (an arming that came after its edge). An arming for a timer whose last pulse is not over is refused and counted. The injectors of one timer are 240° apart, so their pulses never overlap.
- **Every 10 ms** the main loop hands the received frames (FDCAN1, as the demo) to `ecu_handle_frame()`; copies the wheel's status with TIM2's interrupt masked; runs `ecu_step()` and sends its EEC1; hands the commanded width to the wheel, masked again; and kicks the IWDG (as the demo, 100 ms).
- **USART2** (the ST-LINK's virtual COM port, 115200 8N1) gives a line `# oc-stm32g4-ecu start; build=…; reset=…` at start, a CSV header, and one row every 100 ms, sent from a buffer without blocking the loop: `ms`, `sync`, `rpm` (as the ECU reads it), `target_rpm`, `fuel_pct`, `width_us`, `sync_losses`, `gaps`, `injections` (fired), `arms`, `missed`, `conflicts` (refused), `teeth`, `cam`, `stops`, `overruns` (captures lost by TIM2), `isr_cycles_max` (the worst TIM2 interrupt that handled a tooth, DWT), `step_cycles_max` (the worst `ecu_step()`, DWT) and `tx_dropped` (CAN frames dropped with the TX FIFO full).
- **`oc-stm32g4-ecu-fixedfuel`** is a test build only (`tools/board/flash.sh ecu-fixedfuel`): the same firmware with the width handed to the wheel fixed at 20 % fuel, 520 µs through the injector model, instead of the governor's. At a constant bridge speed the real governor would cut fuel, and nothing would be injected. CI fails if any other firmware contains its `oc_test_fixed_fuel_ticks`.

#### Checking it on the board

`tools/board/ecucheck.py` runs the ECU against the Tang Nano 20K at constant crank speeds, without a plant (the closed loop with the plant is `tools/board/hilrun.py`, in [docs/acceptance.md](../../docs/acceptance.md#on-the-board-in-a-closed-loop)):

```sh
eval "$(<open-tick>/tools/fpga_toolchain.sh)"     # openFPGALoader
tools/board/ecucheck.py --check build/open-crank-ecu-check \
    --bitstream <open-tick>/build-gateware/bridge.fs [--rpm 200,750,1500,2400] \
    [--seconds 30] [--eec1-seconds 10] [--iface can0] [--no-eec1] [--out DIR]
```

1. **Injections**, with `oc-stm32g4-ecu-fixedfuel`. For each speed the bridge is loaded fresh, because its phase accumulator is the crank angle only from a freshly loaded bitstream. `open-crank-ecu-check` (`platforms/linux-socketcan/`) configures the bridge with the Level 2 wheel (`oc_l2_bridge_config()`), holds one `crank_phase_inc` for 2 s of warm-up, the judged seconds and 0.5 s more through open-tick's hard loop, and collects every capture. The angle of each injection's start is the bridge's accumulator at its tick, `inc × (t − t_start)` mod 2⁴⁸ = 720°, as the Level 2 plant computes it. Its criteria:
   - per channel, the injections that start in the judged window are rpm / 120 × seconds, ±1;
   - every injection on its cylinder's channel, its start within 0.5° of that cylinder's TDC − 10°, and p99 of the error ≤ 0.1° (the jitter budget of the Level 2 design);
   - every width 520 µs × 1.0027 ± 1 µs (the NUCLEO's HSI runs 0.27 % slow, so its pulses come out long; see [Clock](#stm32cubeide-project));
   - no capture lost.

   The script adds the ECU's own view, from USART2 rows inside the judged window only (the ST-LINK keeps what was printed while the port was closed): sync FULL in every row, and no sync loss, missed or refused arming, or TIM2 overrun. A hard run that ends aborted is retried once, and the summary says so; both outputs are kept (`check_<rpm>rpm.txt`, `check_<rpm>rpm.attempt2.txt`).
2. **EEC1**, with the reference build `oc-stm32g4-ecu`: at each speed, the ECU's EEC1 frames on the CAN interface (`candump`, kernel times) must come every 10 ms (mean within 1 %, no gap over 20 ms) with an engine speed of rpm × 1.0027 ± 0.2 % (the HSI again).

It writes, per speed, the captures (`captures_<rpm>rpm.csv`, one row per injection with its angle and error), the jitter budget (`jitter_<rpm>rpm.csv`, the format of `open-crank-l2-run --jitter`), open-tick's budget of the hard run, the check's output and the EEC1 log, plus the NUCLEO's lines and a `summary.txt`. Exit 0 every check ok, 1 a check failed, 2 the bench is not ready. **The NUCLEO is left running `oc-stm32g4-ecu`**, the reference build (`--no-eec1` leaves the fixed-fuel build: program `ecu` afterwards).

**On the reference bench** (2026-11-28, commit `7dcdb0f`, bridge `6659c249…` on a root USB port, the host idle; every check ok, no retry). The start error is the captured angle minus TDC − 10°; widths are what the bridge captured, against 520 µs commanded:

| rpm | injections per channel in 30 s (expected) | start error: mean | p99 of \|error\| | max \|error\| | width: mean (min–max) | the ECU reads | EEC1: period mean, speed / rpm |
|---|---|---|---|---|---|---|---|
| 200 | 50 on each (50) | +0.0003° | 0.0030° | 0.0035° | 521.35 µs (521.11–521.63) | 200.5 rpm | 10.027 ms, 1.0025–1.0031 |
| 750 | 187–188 (187.5) | +0.0012° | 0.0038° | 0.0048° | 521.35 µs (521.00–521.67) | 752.0 rpm | 10.027 ms, 1.0023–1.0030 |
| 1500 | 375 on each (375) | +0.0024° | 0.0050° | 0.0060° | 521.37 µs (521.11–521.74) | 1503.9 rpm | 10.027 ms, 1.0023–1.0032 |
| 2400 | 600 on each (600) | +0.0038° | 0.0066° | 0.0084° | 521.36 µs (521.04–521.67) | 2406.3 rpm | 10.027 ms, 1.0022–1.0032 |

- Every injection was on its own cylinder's channel; 0 captures lost; 0 sync losses, missed or refused armings and TIM2 overruns while judged; every USART2 row FULL. The hard runs were `ok`, 0 underruns, round trip p99 1.32–1.34 ms.
- **Against the jitter budget** (p99 ≤ 0.1°, max ≤ 0.5°): the worst p99 is 0.0066°, fifteen times inside it. The mean error grows with speed, by the same constant time: 264–267 ns between the bridge's crank edge and the injector edge it captures, at 750, 1500 and 2400 rpm. Its parts (TIM2's 47 ns input filter, the slave timers' trigger synchronisation, the bridge's own capture) are not measured one by one. The spread around the mean (standard deviation 0.0011° at every speed) includes the NUCLEO's HSI noise (about 200 ppm, see the harness check) over the 8° from the reference tooth.
- **Widths:** 0.26 % long, the HSI's bias; standard deviation 0.10 µs. Inside the budget's 0.3 % + 1 µs by 0.82 µs at worst (`width_err_over_0.3pct_us` 0.18 µs, at 1500 rpm).
- Evidence: [`docs/measurements/2026-11-28-ecu-board/`](../../docs/measurements/2026-11-28-ecu-board/).

**Execution time**, the worst seen on USART2 over that run (DWT cycles, Debug `-O0`, the CMake build; observed, not a proven bound): the TIM2 interrupt that handles a tooth, **3565 cycles (21.0 µs)**, 5 % of a tooth period at 2400 rpm (417 µs); `ecu_step()`, **5518 cycles (32.5 µs)**, 0.33 % of its 10 ms period. The fixed-fuel build gives the same within 10 cycles. The arming only has to finish before the next crank edge, since the injection itself is in hardware.

### The bench check

`tools/board/bench.sh [--iface can0] [--include-serials] [--machine NAME] [SCENARIO...]` is the standard check of a physical setup. Run it before bringing your own firmware, and after changing anything on the bench. The report names the ST-LINK and the USB-CAN adapter by their `/dev/serial/by-id` names. Their serial numbers are written as `<serial>`, so a report can be shared as it is; `--include-serials` keeps them, for example to tell two benches with the same hardware apart.

1. **Round trip.** It programs `oc-stm32g4-echo` and sends 1000 requests at 100 Hz (`tools/can_rtt.py`). The limits are 0 lost and p99 ≤ 5 ms, half a controller step: above that, the bus could move reactions by more than one step. On the reference bench (2026-11-24): p50 1.499 ms, p99 1.735 ms.
2. **The reference controller.** It programs `oc-stm32g4-demo`. OpenOCD's verify makes sure that the board runs exactly the firmware built from this commit. Then, for every scenario:
   - it resets the board;
   - it waits up to 2 s for its first TSC1. A fresh reset starts the controller in WAIT_ENGINE, never in FAULT, and the frame shows it is alive;
   - it runs `open-crank-accept`.
3. **Report.** `report.md` in the run directory (`bench-<date>-<time>/`), next to each scenario's report, trace and verdict file (`<scenario>.verdicts.csv`, open-tick's verdict format), and the round-trip CSV. Open a trace with its verdict file in [open-rig](https://github.com/Open-Heavy-Machinery/open-rig) to see where each criterion's window, reaction and any failure fall on the signals. Every reaction is compared with the reference bench ([`tools/board/bench_reference.csv`](../../tools/board/bench_reference.csv), the v0.2.1 board run). A reaction matches when it is within one 10 ms step of the reference: it lands in the same step or the next one, depending on where the board's tick falls after the reset.

**`--machine twin`** (v0.5; any two-engine machine) programs `oc-stm32g4-demo-claim` instead and runs the scenarios of `scenarios/twin/`, reported as `twin/<name>`. The alive check waits for the pump command (`0x0CFF2127`), because the claiming controller sends no TSC1 until it has found its engine. Its reactions have no reference yet: `report.md` shows them as "no reference".

**`--machine vessel`** (v0.6) programs `oc-stm32g4-propulsion` and runs the nine scenarios of `scenarios/vessel/`, reported as `vessel/<name>`. The alive check waits for its OC_ME_TELEGRAPH (`0x0CFF3027`), which it sends every 100 ms from the start. After each scenario the script reads `pc_step_cycles_max`, the worst observed `pc_step`, instead of `mc_step_cycles_max`. The vessel's scenarios last up to 110 s, (745 s in all), so a full run takes about 13 minutes. Its reactions have no reference either.

**`--machine power`** (v0.7) programs `oc-stm32g4-pms` and runs the seven scenarios of `scenarios/power/`, reported as `power/<name>`. The alive check waits for its TSC1 to set 1 (`0x0C000027`), which it sends from its first step. After each scenario the script reads `pms_step_cycles_max` and the firmware's three counters, and measures the scenario's bus load: `candump -L` records the bus while the scenario runs, and [`tools/board/busload.py`](../../tools/board/busload.py) counts every frame bit by bit (stuff bits included) and gives the mean and the largest one-second load. `report.md` adds a table of them; a frame the board dropped or lost is a problem. **The CAN interface's transmit queue must hold 32 frames or more** (`sudo ip link set can0 txqueuelen 64`; the default is 10): the bench sends up to 17 frames in one step, and a shorter queue loses the rest at the source. The script refuses to start otherwise. The scenarios last up to 140 s (705 s in all), so a full run takes about 13 minutes.

**`--machine crane` and `--machine crane_mj` are refused** (exit 2), before anything is built or programmed (F-169). Their controller is `oc-stm32g4-demo-crane`, and their scenarios need a plant that `bench.sh` does not start. The crane runs on the board in the closed loop of `tools/board/hilrun.py --mc-board --machine crane` ([Two boards on one bench](#two-boards-on-one-bench-v10)); the crane on MuJoCo runs against the Level 1 board with open-crane's `tools/board_cosim.sh`, after `flash.sh demo-crane`. `tools/board/test_bench_machine.sh` (CTest `bench_machine`) checks the refusal without a board.

Exit 0 **BENCH OK**, 1 the bench does not match (the report lists why), 2 the PC or the CAN interface is not ready, or the machine is one `bench.sh` does not run. A full run takes about 5 minutes with the fifteen scenarios. On the reference bench on 2026-12-15, after v1.3.0 (`28b800c`): BENCH OK; round trip 0 lost, p99 1.804 ms; fifteen PASS, 122 of 122 criteria, 0 late steps, every reaction within one step of the reference. Eight of its rows were recorded the same day, because v0.8's 50 %/s pump ramp had moved them ([docs/measurements/2026-12-15-bench-reference/](../../docs/measurements/2026-12-15-bench-reference/README.md), F-168). Earlier, on v0.3.1's code (`7a8dccb`, 2026-11-25): BENCH OK; round trip 0 lost, p99 1.900 ms; fifteen PASS, 0 late steps, every reaction within one step of the reference. Earlier, on v0.2.2's commit (2026-11-24): BENCH OK; round trip 0 lost, p99 1.895 ms; seven PASS, 0 late steps, every reaction within one step.

### Where each piece comes from

| Piece | Source | Licence |
|---|---|---|
| `board/` (clock, FDCAN1, HAL configuration, linker script), `demo/main.c`, `echo/main.c`, `wirecheck/main.c`, `ecu/main.c` | written in this repository | Apache-2.0 |
| `portable/` (the controller) | this repository, unchanged | Apache-2.0 |
| CMSIS Core (`core_cm4.h` and friends) | [STMicroelectronics/cmsis_core](https://github.com/STMicroelectronics/cmsis_core) `v5.9.0_20250520`, downloaded at configure time | Apache-2.0 |
| Device header, `system_stm32g4xx.c`, `startup_stm32g431xx.s` | [STMicroelectronics/cmsis_device_g4](https://github.com/STMicroelectronics/cmsis_device_g4) `v1.2.6`, downloaded, used as they come | Apache-2.0 |
| HAL (RCC, PWR, FLASH, GPIO, CORTEX, FDCAN) | [STMicroelectronics/stm32g4xx_hal_driver](https://github.com/STMicroelectronics/stm32g4xx_hal_driver) `v1.2.7`, downloaded, used as it comes | BSD-3-Clause |

Each download is pinned by its SHA-256 in [`CMakeLists.txt`](CMakeLists.txt). Nothing generated by STM32CubeMX and no file from ST is in this repository.

## STM32CubeIDE project

Set these in the `.ioc` and let CubeIDE generate the code; do not edit `MX_FDCAN1_Init` by hand, or the next generation overwrites it.

**FDCAN1**

Only the *Nominal* fields count in Classic mode; leave the *Data* fields as CubeMX sets them. The sync jump width goes in *Nominal Sync Jump Width*.

| Setting | Value |
|---|---|
| Frame format | Classic mode (`FDCAN_FRAME_CLASSIC`) |
| Mode | Normal |
| Auto retransmission | Enabled |
| Nominal prescaler | 17 |
| Nominal sync jump width | 5 |
| Nominal time seg 1 | 34 |
| Nominal time seg 2 | 5 |
| Bit rate | 250 kbit/s (170 MHz / 17 / (1 + 34 + 5)) |
| Sample point | 87.5 % ((1 + 34) / 40) |
| Identifiers | extended (29-bit) |
| TX | FIFO (`FDCAN_TX_FIFO_OPERATION`) |

**Clock.** HSI (16 MHz) into the PLL with M = 4, N = 85, R = 2: 170 MHz system clock; AHB, APB1 and APB2 at 170 MHz; FDCAN kernel clock 170 MHz. Regulator in Scale 1 boost mode, flash latency 4. The board's 24 MHz HSE crystal is not used: enabling it needs a hardware change on the Nucleo (see ST's UM2397). The HSI is less accurate than a crystal; that is enough for this two-node bench, not for a vehicle network.

**Pins**

| Pin | Signal | Used by the demo |
|---|---|---|
| PA11 | FDCAN1_RX | yes |
| PA12 | FDCAN1_TX | yes |
| PA2 | USART2_TX, the serial lines (after v1.3.0) | `main_user_code.c` sets it up itself, by register; it need not be in the `.ioc` |
| PA3 | USART2_RX | no: board default, can stay or go |
| PB8 | GPIO output, `LED_USER` | no: board default, can stay or go |
| PB4 | GPIO output, the LMB's green LED (since v1.3.0) | `demo-crane` only, optional; injector 4 on a Level 2 board |
| PB6 | GPIO output, the LMB's red LED (since v1.3.0) | `demo-crane` only, optional; injector 6 on a Level 2 board |
| PB3 | GPIO output, the bus heartbeat LED (after v1.3.0) | `demo-crane` only, optional; SWO through SB4, unused |

In `main_user_code.c` the LEDs are set up by the pasted code, not in the `.ioc`, and only with `OC_MC_CRANE` defined.

## Bringing in the code without copying files

1. **Link `portable/`** into the project as a linked folder: *New > Folder > Advanced > Link to alternate location*, pointing at this repository's `portable/`.
2. **Add `portable/j1939` and `portable/machine_ctrl` as source locations** (*Project > Properties > C/C++ General > Paths and Symbols > Source Location > Add Folder…*, then select each, under `portable`). A generated project compiles only `Core` and `Drivers`; without this step the link fails with undefined references to `mc_init` and the other controller functions. Do not add all of `portable`: since v0.7 it also holds `engine_ecu`, `pms_ctrl` and `propulsion_ctrl`, whose headers are not on the include paths below, and the build fails with `opencrank/pms_ctrl.h: No such file or directory`.
3. **Add include paths** (*Project > Properties > C/C++ Build > Settings > MCU GCC Compiler > Include paths*), as **absolute paths**:
   - `<path to open-crank>/portable/j1939/include`
   - `<path to open-crank>/portable/machine_ctrl/include`

   A build variable such as `${...}` does not resolve in the maintainer's installation; see the notes.
4. **Paste [`demo/main_user_code.c`](demo/main_user_code.c)** into the matching `USER CODE` zones of `Core/Src/main.c`: `Includes`, `PV`, `0`, `2` and `WHILE`. The `WHILE` zone opens the `while (1)` loop; its closing brace is the generated one after `USER CODE BEGIN 3`.

## Two boards on one bench (v1.0)

From v1.0 the reference bench has two NUCLEO-G431KBs on the same CAN bus, each with its own MCP2562FD wired as in [Hardware](#hardware): the **Level 2 board** runs the engine ECU (`ecu`, `ecu-claim`), turned by the Tang Nano 20K as [WIRING-L2.md](WIRING-L2.md) says, and the **Level 1 board** runs the machine controller (`demo`, `demo-claim`, `demo-crane`) or, for `vessel` and `power`, `propulsion` and `pms`. The bus keeps one 120 Ω terminator at each of its two ends. How the two levels meet is in [docs/porting.md, "The two-board bench"](../../docs/porting.md#the-two-board-bench-v10).

The two boards are the same part: only the ST-LINK's serial number tells them apart, and OpenOCD would otherwise program whichever it finds first. List them, then name one in every command:

```sh
for d in /sys/bus/usb/devices/*; do [ "$(cat $d/idVendor 2>/dev/null)" = 0483 ] && cat $d/serial; done
tools/board/flash.sh demo-crane --serial <Level 1 serial>
tools/board/flash.sh ecu-claim --serial <Level 2 serial>
tools/board/hilrun.py --mc-board --machine crane --l1-serial <Level 1 serial> --l2-serial <Level 2 serial> \
    --hil build/open-crank-hil --bitstream <open-tick>/build-gateware/bridge.fs
```

`hilrun.py --mc-board` programs the controller build that matches the machine into the Level 1 board, resets both boards before each run, and keeps both boards' serial lines. `tools/board/test_select.sh` (CTest `board_select`) checks the choice and the refusal against a fake sysfs.

**The controller's serial lines (v1.0, CMake build only).** `oc-stm32g4-demo` and its variants print on the ST-LINK's virtual COM port (USART2 on PA2, 115200 8N1) a header and one row a second:

```
# oc-stm32g4-demo start; build=crane; reset=other
ms,state,fault,rx_frames,tx_sent,txq_max,tx_dropped,mc_step_cycles_max,bus_off,tx_flushed
1005,0,0,101,228,4,0,11859,0,0
```

`state` and `fault` are `McState` and `McFault`, `rx_frames` the frames received, `tx_sent` the frames handed to the FDCAN, `txq_max` the software transmit queue's deepest point, `tx_dropped` the frames that found it full, `mc_step_cycles_max` the worst `mc_step()` in CPU cycles at 170 MHz, `bus_off` the bus-offs the board has left by itself (SR-44) and `tx_flushed` the frames they dropped (after v1.3.0). The queue (16 frames) sits in front of the FDCAN's three transmit buffers, because a crane step returns up to five frames (`MC_STEP_MAX_FRAMES`); it is drained every pass of the main loop and never blocks. After v1.3.0, `demo/main_user_code.c` (CubeIDE) has the same queue and lines, with `cubeide` in place of `reset=` in the header, as it has no watchdog. It builds `single`, or `crane` with `OC_MC_CRANE` defined (the line at the top of its `PV` zone), with the three LEDs.

## Running the demo

```sh
sudo slcand -o -c -s5 /dev/serial/by-id/<your-adapter> can0
sudo ip link set can0 up txqueuelen 64   # 64 frames: power's bench sends up to 17 in one step (v0.7)
./build/open-crank-sil can0 scenarios/hoist_step.csv
candump can0
```

`-s5` is 250 kbit/s. (`-s6` is 500 kbit/s, which is not the J1939 rate used here.)

Reset the board before each run (`tools/board/reset.sh`, or the button). When `open-crank-sil` stops, the controller loses EEC1 and latches `MC_FAULT_ENGINE_STATUS_LOST`; it leaves the fault only on a fault reset, which `hoist_step.csv` does not send. Without a reset, the next run shows `speed set by 0x00` and the pump at 0 %: the controller is holding its safe state.

The Nucleo's ST-LINK also shows up as `/dev/ttyACM*`, and the numbers can swap after a USB reconnect, so the commands use the adapter's path under `/dev/serial/by-id/`; `ls -l /dev/serial/by-id/` shows which one it is.

## What you should see

- In `candump`, frames with identifier `0x0C000027` (TSC1 from the controller) every 10 ms: first data byte `F0` (override disabled) until the controller takes control, then `F1`.
- In `open-crank-sil`, `speed set by 0x27`.
- The engine speed following the operator's requests.

## Measuring the USB-CAN round trip

[`echo/main_user_code.c`](echo/main_user_code.c) is for a second, separate CubeIDE project: the board answers each request `0x18FF2EFC` with `0x18FF2F27` and the same 8 bytes, from the FDCAN RX FIFO 0 interrupt, and does nothing else. Make it from a copy of the demo project without the demo code and without `portable/`, and enable **FDCAN1 interrupt 0** in the `.ioc` (FDCAN1 → NVIC Settings). With `open-crank-sil` stopped, on the PC:

```sh
tools/can_rtt.py can0 --csv rtt_can0.csv
```

Measured on 2026-11-22: NUCLEO-G431KB with the settings above, CANable over slcan at 250 kbit/s, one run of 5000 requests at 100 Hz, with a `candump` running at the same time. 5000 echoed, 0 lost; on the board `echo_count` 5000 and `echo_dropped` 0. Round trip: min 1.285 ms, p50 1.660 ms, p99 1.949 ms, max 4.170 ms. It is the round trip seen by a program on the PC, both directions, not halved. Roughly 1.1 ms of it is the two frames on the wire at 250 kbit/s (an estimate from the frame length, not a measurement).

## Execution time of `mc_step`

The demo times every `mc_step` call with the DWT cycle counter and keeps the largest in `mc_step_cycles_max`. It is the worst observed execution time, not a proven bound. [`tools/board/bench.sh`](../../tools/board/bench.sh) reads it after every scenario, before the next reset, with OpenOCD and without halting the core (`init`, `mdw`, `shutdown`, through the ST-LINK's AHB access port; checked: the core stays `running` and the cycle counter keeps counting). It writes `<scenario>.mc_step.txt` and a column of `report.md`. In a CubeIDE debug session it can also be watched in Live Expressions.

Measured on 2026-11-26 at 170 MHz by `bench.sh` (open-crank `66e291f`, BENCH OK): the CMake build, `CMAKE_BUILD_TYPE` Debug, which compiles with `-g` and no `-O` option, that is GCC's `-O0` ([`CMakeLists.txt`](CMakeLists.txt)); Arm GNU Toolchain 14.2.rel1; one run per scenario, each after a board reset. The controller has the TSC1 counter and checksum, the engine's DM1 with BAM, and its own DM1.

| Scenario | Cycles | µs |
|---|---|---|
| `cold_start` | 4172 | 24.5 |
| `engine_dtc_amber` | 4200 | 24.7 |
| `engine_dtc_red` | 4172 | 24.5 |
| `engine_dtc_red_and_amber` | 4172 | 24.5 |
| `engine_status_delay` | 4172 | 24.5 |
| `engine_status_jitter` | 4172 | 24.5 |
| `engine_status_loss` | 4172 | 24.5 |
| `hoist_step` | 4172 | 24.5 |
| `mc_bus_off` | 4172 | 24.5 |
| `override_ignored` | 3962 | 23.3 |
| `overspeed` | 4172 | 24.5 |
| `speed_command_corrupt` | 4172 | 24.5 |
| `speed_command_intermittent` | 4172 | 24.5 |
| `speed_command_loss` | 4172 | 24.5 |
| `target_above_high_idle` | 4172 | 24.5 |

Worst observed: 4200 cycles (24.7 µs, `engine_dtc_amber`), about 0.25 % of the 10 ms period. Another optimisation level gives other figures.

History: v0.2 measured 2287 cycles (13.5 µs) on the CubeIDE build at `-O0`, six scenarios, before the TSC1 checksum and DM1.

## Stack usage of the controller

`tools/check_portable.sh` builds `portable/` for the Cortex-M4F (MinSizeRel) with `-fcallgraph-info=su`, and `tools/stack_budget.py` adds up the stack along the worst call path from each public function of the controller. CI fails on recursion, on an indirect call, or on a path above 1024 bytes. As printed by the CI job `portable/ on Cortex-M4F`, with the CI's `arm-none-eabi-gcc` (`15:14.2.rel1-1`):

| Function | Worst-case stack |
|---|---|
| `mc_init` | 16 bytes |
| `mc_init_after_watchdog` | 24 bytes |
| `mc_handle_frame` | 160 bytes |
| `mc_step` | 132 bytes |
| `mc_clear_fault` | 0 bytes |

And the engine ECU's (`portable/engine_ecu`, v0.4 Level 2, in `oc-stm32g4-ecu`), from the same CI job (open-crank#51). The wheel's functions run in the capture interrupt, so their figure adds to the interrupted code's stack:

| Function | Context | Worst-case stack |
|---|---|---|
| `ecu_wheel_tooth` | interrupt | 52 bytes |
| `ecu_wheel_cam` | interrupt | 8 bytes |
| `ecu_wheel_poll` | interrupt | 56 bytes |
| `ecu_wheel_init`, `ecu_wheel_status`, `ecu_wheel_set_width` | | 16, 12, 0 bytes |
| `ecu_init` | loop | 16 bytes |
| `ecu_handle_frame` | loop | 72 bytes |
| `ecu_step` | loop | 80 bytes |
| `ecu_width_ticks` | loop | 0 bytes |

The ECU firmware's own interrupt handler, from the call graph of the firmware's build (Debug, `-O0`; `-fcallgraph-info=su` on `oc-stm32g4-ecu` and `portable/`, `tools/stack_budget.py --roots TIM2_IRQHandler`), as printed by the CI job `firmware` (open-crank#54):

| Function | Context | Worst-case stack |
|---|---|---|
| `TIM2_IRQHandler` | interrupt | 232 bytes (`TIM2_IRQHandler` → `on_tooth` → `ecu_wheel_tooth` → `speed_update`) |

On top of it comes the exception frame: 32 bytes, or 104 with the floating-point context (the main loop uses the FPU). TIM2's interrupt is the only one above SysTick's priority.

`memcpy`, `memmove`, `memset` and `memcmp` are not counted. This is the controller's stack only: the demo's own code, the HAL and the interrupt handlers come on top, and the demo's build (CubeIDE, `-O0`) is not the build measured here. Other GCC versions give other figures (GCC 10.3.1 gives 132 bytes for `mc_step` too). `mc_step` grew from 68 to 76 bytes in v0.3.1 with the TSC1 counter and checksum, and to 132 bytes with the controller's own DM1 (a DM1 to encode on its stack), and `mc_handle_frame` from 96 to 152 bytes with the engine's DM1 (a decoded DM1 on its stack), and to 160 bytes with J1939-81 in v0.5 (a NAME and an address decoded on its stack).

### The watchdog check

The reference firmware runs the independent watchdog (`board/watchdog.c`, IWDG, 100 ms, register level, no HAL module), kicked once per 10 ms control period. At start-up it reads the reset cause and then clears the reset flags (`RCC->CSR |= RCC_CSR_RMVF`), so that a later reset of another kind is not taken for a watchdog one. After a watchdog reset the controller starts in FAULT (`mc_init_after_watchdog`, docs/safety.md SR-11); after any other reset, in WAIT_ENGINE. While a debugger halts the core, the watchdog stops (`DBG_IWDG_STOP`).

`tools/board/watchdog_check.sh [--iface can0] [--out DIR] [--serial SERIAL]` tests it on the bus, in about 30 s:
- it programs `oc-stm32g4-demo-hangtest`. This build exists only for the test: it is the demo compiled with `OC_WDG_HANG_TEST`, which stops the control loop when the bench sends the test frame `0x18FF2DFC` (signal `test.dut_hang`). CI fails if the reference firmware contains the hang (`oc_test_hang`);
- it plays `scenarios/board/watchdog_reset.csv`;
- whatever happens, it programs the reference controller back.

On the reference bench (2026-11-25): PASS. W1 reacts in 120 ms, before the 200 ms after which silence alone would count as a release, so the board did restart and send mode `00` from FAULT. W2 takes control again 530 ms after the fault reset.

The watchdog is in the CMake build only; `demo/main_user_code.c` (CubeIDE) does not have it yet.

## Status

Tested on the board: yes, 2026-11-21, several runs of `hoist_step` against `open-crank-sil` on `can0` with the settings above (sample point 87.5 %, SJW 5), each started after a reset: `speed set by 0x27` from 1.5 s, rpm steady at 1500, pump at 85 % during the step. A run started without a reset showed the latched fault described in "Running the demo".

The comparison against the SIL paced by the wall clock passed on 2026-11-22 (three board runs); see [docs/board-vs-sil.md](../../docs/board-vs-sil.md#results).

## Notes

- On the G4, the HAL's `DataLength` is the number of bytes. On the H7 it is shifted left by 16 bits.
- The absolute include paths are temporary. A reproducible build (CMake) is still to be decided.
