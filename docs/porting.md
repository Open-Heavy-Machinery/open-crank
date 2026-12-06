# Porting the controller to another board

The reference controller is [`portable/machine_ctrl`](../portable/machine_ctrl), with the J1939 codec in [`portable/j1939`](../portable/j1939). It is ISO C11 with no operating system, no heap and no I/O of its own. A platform runs it by doing the four things below. Two platforms in this repository do it: [`platforms/stm32g4/demo`](../platforms/stm32g4/demo/main_user_code.c) on a microcontroller, and [`platforms/linux-socketcan/mc_main.c`](../platforms/linux-socketcan/mc_main.c) on Linux.

## What the platform does

1. **Once, at start:** `mc_init(&mc, &MC_DEFAULT_PARAMS);`. `McCtx` is plain storage, one per controller.
2. **For every CAN frame received:** fill a `J1939Frame` (`id` is the 29-bit identifier with no flag bits, `dlc` is 0 to 8, `data` holds 8 bytes) and call `mc_handle_frame(&mc, &f, now_ms)`. Pass only extended (29-bit) data frames. The controller ignores the frames it does not use.
3. **Every 10 ms:** `n = mc_step(&mc, now_ms, out, cap)`, then send the `n` frames written to `out`. It returns at most `MC_STEP_MAX_FRAMES` (5), in this order: with address claiming the J1939-81 frames due, TSC1 and OC_PUMP_CMD every step, OC_CRANE_VALVES on the crane, and the controller's own DM1 once a second. Give it a `cap` of `MC_STEP_MAX_FRAMES` and nothing is dropped; with less room the step's last frames are not written (a DM1 waits for a step with room). The transmit path must take a whole step: the STM32G4's FDCAN has three transmit buffers, fewer than a crane step's frames, so the reference firmware puts a software queue of 16 frames in front of them and drains it every pass of its main loop. At 250 kbit/s five frames take about 2.5 ms of a 10 ms step.
5. **Which promises it keeps, and which version:** [api.md](api.md) is the contract from 1.0.0; `opencrank/version.h` says which version a build has.
4. **Time:** `now_ms` is a millisecond counter that the platform keeps, as a `uint32_t` that only goes up; the controller copes with its wrap-around. Use the same counter in both calls.

## Rules

- **One context.** Call the controller's functions from the same loop or thread, never at the same time from two (for example, not `mc_handle_frame` from an interrupt while `mc_step` runs in the main loop). If frames arrive in an interrupt, queue them there and feed them from the loop. The STM32G4 demo polls the receive FIFO from its main loop.
- **Never block on send.** If the transmit queue is full, drop the frame and count it. The controller sends fresh frames every period.
- **The bus** is classical CAN, 29-bit identifiers, 250 kbit/s, J1939-21 framing: see [bus-interface.md](bus-interface.md).
- **Resources.** No heap. `float` arithmetic, so a single-precision FPU helps. From the C library it needs only `memcpy`, `memmove`, `memset` and `memcmp`. Its worst-case stack, from the call graph, is in the [STM32G4 README](../platforms/stm32g4/README.md#stack-usage-of-the-controller).
- **Bus-off** is the platform's job: the controller does not see the CAN controller. The STM32G4 demo does not recover from bus-off yet.
- **After a reset** the controller starts waiting for the engine and takes control only once the engine reports it is running.

## The two-board bench (v1.0)

From v1.0 the reference bench runs both levels on boards: a NUCLEO-G431KB as the engine ECU (Level 2, `oc-stm32g4-ecu` or `oc-stm32g4-ecu-claim`, turned by the Tang Nano 20K) and a second NUCLEO-G431KB as the machine controller (Level 1, `oc-stm32g4-demo`, `-demo-claim` or `-demo-crane`), each with its own MCP2562FD on the same CAN bus, with the PC's adapter. Each board's transceiver is wired to its NUCLEO as the [Hardware](../platforms/stm32g4/README.md#hardware) section says, and both join the same CANH and CANL. The bus keeps exactly one 120 Ω terminator at each of its two ends, whichever nodes sit there: about 60 Ω between CANH and CANL with everything unpowered, as with one board.

The two boards are the same part, and only their ST-LINK's serial number tells them apart. Every tool in `tools/board/` takes the board's serial (`--serial`, `OC_STLINK_SERIAL`, or `hilrun.py`'s `--l2-serial` and `--l1-serial`) and refuses to run with two ST-LINKs connected and none named (F-105). `tools/board/hilrun.py --mc-board` runs Level 2's scenarios with the controller on the Level 1 board; the runs are in [docs/measurements](measurements/).

## Checking a port

- **That `portable/` builds for your target** the way the CI checks it for the Cortex-M4F: [`tools/check_portable.sh`](../tools/check_portable.sh).
- **That it behaves the same on the bus:** run `scenarios/hoist_step.csv` with your board in the loop and compare it with the paced SIL as in [board-vs-sil.md](board-vs-sil.md).

## The engine ECU (Level 2)

The reference engine ECU's logic is [`portable/engine_ecu`](../portable/engine_ecu) (`opencrank/ecu.h`), for v0.4's Level 2: the device under test reads the crank and cam and drives six injectors. Unlike the controller, it has **two contexts**, and each function belongs to one:

| Context | Functions | When |
|---|---|---|
| the crank and cam capture interrupt | `ecu_wheel_tooth()`, `ecu_wheel_cam()`, `ecu_wheel_poll()` | every rising crank edge, every rising cam edge, and at least every 100 ms for a stop |
| the main loop | `ecu_handle_frame()`, `ecu_step()` | every received frame, and every 10 ms |

- **Times in the interrupt** are ticks of one free-running 32-bit timer, the same for crank, cam and the poll; `EcuParams.tick_hz` is its frequency (170 MHz on the reference board). Wrap-around is handled.
- **Arming an injector.** When `ecu_wheel_tooth()` returns true, its `EcuArm` says which injector to start on the *next* crank edge, after `delay_ticks`, for `width_ticks`. Do it in hardware: a one-pulse timer started by that edge, so the injection does not depend on interrupt latency.
- **The hand-over** between the two contexts, once per `ecu_step()`:
  1. copy the wheel's status with `ecu_wheel_status()` while the capture interrupt is masked, and pass it to `ecu_step()`;
  2. pass `ecu_width_ticks()` to `ecu_wheel_set_width()`: one aligned 32-bit store, which the interrupt reads whole.

  Nothing else is shared. Never call a wheel function from the loop with the interrupt enabled, nor a governor function from the interrupt.
- **CAN:** TSC1 in (speed control, to this ECU or global; a wrong checksum or a repeated counter is ignored), one EEC1 out per `ecu_step()`. Give it a `cap` of at least 1.
- **Resources:** no heap; worst-case stack by call graph in the [STM32G4 README](../platforms/stm32g4/README.md#stack-usage-of-the-controller), checked by `tools/check_portable.sh` as for the controller.

