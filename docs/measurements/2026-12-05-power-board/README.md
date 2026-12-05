# `power` on the board (2026-12-05)

The machine `power` runs four `aux4s` generator sets on the switchboard `msb`. Here it runs against the reference power management system (`oc-stm32g4-pms`, `portable/pms_ctrl`) on a NUCLEO-G431KB, with the bus load measured. This is Level 1: the board is the PMS, and the sets, their engine ECUs and the switchboard are simulated on the host. It is v0.7's exit criterion 5 (ROADMAP). For how `power` works, see [docs/acceptance.md, "Power management"](../../acceptance.md) and [docs/bus-interface.md, "The power management interface"](../../bus-interface.md).

**Run:** `tools/board/bench.sh --machine power`, then `tools/board/bench.sh` for `single`.

- open-crank commit `d464752` (`main` at `28b2030` plus the firmware and `bench.sh --machine power`); Arm GNU Toolchain 14.2.rel1; the CMake build.
- CAN runs on the CANable 2 at 250 kbit/s (`can0`). Its transmit queue was raised to 64 frames (`sudo ip link set can0 txqueuelen 64`; see "A first run" below).
- The board was reset before each scenario. The desktop was quiet: the browser was closed before the runs.
- The serial numbers of the ST-LINK and the adapter are masked (`<serial>`), and the scenario paths are relative to the repository.

**Verdict: BENCH OK.** Seven of seven scenarios pass, 62 of 62 criteria, with 0 late steps.

| Scenario | Criteria | Late steps | Reactions on the board | In memory |
|---|---|---|---|---|
| `blackout_recovery` | 11 of 11 | 0 | B4 200, B5 200, B6 14900 ms | B4 200, B5 200, B6 14700 ms |
| `close_refused` | 7 of 7 | 0 | R1 100, R2 27530 ms | R1 100, R2 24220 ms |
| `load_step_sharing` | 10 of 10 | 0 | S3 2900, S4 1400 ms | S3 2900, S4 1400 ms |
| `set_lost` | 10 of 10 | 0 | L1 600, L2 3600, L3 17600, L4 1110, L5 4120 ms | L1 600, L2 3600, L3 17600, L4 1010, L5 4010 ms |
| `standby_start_on_load` | 10 of 10 | 0 | T2 20130, T4 23200 ms | T2 25920, T4 23100 ms |
| `switchboard_status_lost` | 7 of 7 | 0 | W2 1100, W3 130 ms | W2 1010, W3 1010 ms |
| `tsc1_lost` | 7 of 7 | 0 | N1 1110, N2 20530 ms | N1 1010, N2 23920 ms |

"In memory" is `open-crank-accept-loop scenarios/power/<name>.csv --machine power` on the same commit.

## Bus load

The PMS sends TSC1 to each set every 20 ms: sets 1 and 2 in one 10 ms step, sets 3 and 4 in the next. The load was measured from a `candump -L` log of each scenario (the first second left out). [`tools/board/busload.py`](../../../tools/board/busload.py) counts each frame bit by bit: start of frame to CRC with the CRC computed, the stuff bits, and the 10-bit tail. The intermission is given separately.

| Scenario | Frames/s | Mean | Largest second | Mean with the intermission |
|---|---|---|---|---|
| `blackout_recovery` | 666.5 | 36.9 % | 37.1 % | 37.7 % |
| `close_refused` | 666.5 | 36.9 % | 37.1 % | 37.7 % |
| `load_step_sharing` | 666.5 | 37.1 % | 37.3 % | 37.9 % |
| `set_lost` | 608.1 | 33.7 % | 37.1 % | 34.4 % |
| `standby_start_on_load` | 645.9 | 35.7 % | 37.1 % | 36.5 % |
| `switchboard_status_lost` | 657.0 | 36.4 % | 37.1 % | 37.2 % |
| `tsc1_lost` | 619.1 | 34.3 % | 37.1 % | 35.0 % |

- **Against the count in [bus-interface.md](../../bus-interface.md):**
  - the count gave 666 frames/s for four sets with every frame they send, and 34.1–40.5 % for 128 to 152 bits a frame;
  - measured with every set running, the bus carries 666.5 frames/s at 36.9–37.1 %, with a mean frame of 138.4–139.1 bits;
  - the extra half frame per second is the PMS's own DM1 (1/s) and its breaker orders, less the board's TSC1 running slow (next point);
  - scenarios in which a set stops or goes silent send fewer frames.
- **The frames per identifier** (`<scenario>.busload.txt`) are as specified:
  - each set's EEC1 100.0/s, ET1 1.0/s, EFL/P1 2.0/s and DM1 1.0/s;
  - the switchboard's status 10.0/s and the four OC_EP_GEN 40.0/s in all;
  - the PMS's DM1 1.0/s.

  Each set's TSC1 comes at 49.9/s instead of 50: the board's tick runs on its HSI oscillator, which ran 0.27 % slow on this board in v0.4's Level 2 measurements (`hsi_bias_ppm=-2658`). That gives 50 × 0.9973 = 49.87/s. These are frames counted, not lost.
- **The board's queues** (read after each scenario, `<scenario>.pms_step.txt`):
  - the transmit queue reached 3 frames at most;
  - no frame was dropped (`tx_dropped` 0);
  - the FDCAN lost no received frame (`rx_fifo_lost` 0).

  A step with two TSC1, an OC_EP_BREAKER and the DM1 is four frames for three transmit buffers. The firmware's queue holds the fourth until a buffer frees.
- **Worst observed `pms_step`:** 14689 cycles (86.4 µs, 0.86 % of the 10 ms period), in `close_refused`. This is an observation, not a bound.

## Board against memory

- **Within 10 ms of memory:** B4, B5, R1, S3, S4, L1, L2 and L3.
- **L4, L5, W2, W3 and N1** read the PMS's DM1 (`dm1_amber`, `dm1_spn`), which it sends once a second. On the board the PMS starts at its reset, before the bench, so its DM1 falls at another point of the second than in memory. This is the same as on the vessel ([2026-12-04-vessel-board](../2026-12-04-vessel-board/README.md)). Each differs from memory by less than 1000 ms.
- **B6, R2, T2, T4 and N2** wait for a set to synchronise and close. They differ from memory by up to 5.8 s, both ways: T2 is 20.1 s on the board against 25.9 s in memory.
  - They vary on `vcan` too: on #76, T2 took 22.4 s, R2 24.3 s and N2 18.1 s.
  - So the board is not the cause. The likely cause is how long synchronising takes from the phase angle at which the set comes up to speed, and that angle depends on the timing of the run. This was not traced further.
- All of them are inside their criteria's windows.

## A first run, and the host's transmit queue

A trial run before this one had `can0` at its default transmit queue of 10 frames. `blackout_recovery` passed 11 of 11 all the same, but the frames per identifier showed losses:
- at every whole second, the bench sends 17 frames in one step: four engines' EEC1, ET1, EFL/P1 and DM1, and the switchboard's status;
- the queue lost 7 of them at the source, before they reached the bus: set 4's ET1 and DM1, and one status a second.

That is a limit of the host, not of the bus or the board. `bench.sh --machine power` now refuses to start with a queue shorter than 32 frames and prints the command. The trial is not part of this evidence.

## `single` with the reference controller

`single` ran with `oc-stm32g4-demo` on the same commit, right after. BENCH OK:
- fifteen of fifteen PASS, 0 late steps, every reaction within one step of the reference bench;
- round trip 0 lost, p99 1.840 ms;
- worst observed `mc_step` 4206 cycles (24.7 µs).

## Files

- `power/`:
  - `report.md` and `meta.txt`, from `bench.sh`;
  - `rtt.txt`, the round trip: 1000 sent, 0 lost, p99 2.039 ms;
  - for each scenario:
    - its report (`.txt`), verdicts (`.verdicts.csv`), worst `pms_step` and counters (`.pms_step.txt`), and bus load (`.busload.txt`, `.busload.json`);
    - its trace (`.csv.xz`) and the bus as candump recorded it (`.candump.log.xz`), both compressed with `xz`. `busload.py` reads the `.xz` log as it is. Decompress the trace (`xz -dk`) to open it in open-rig.
- `single/`: `report.md`, `meta.txt` and `rtt.txt` of the run of `single`.
