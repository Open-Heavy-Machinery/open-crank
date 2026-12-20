# The Level 1 board leaves bus-off by itself (2026-12-19, SR-44)

Up to v1.3.0 the FDCAN of the Level 1 board stayed off the bus after a bus-off, and only a reset brought it back (F-170). SR-44 has the controller's firmware see the bus-off in its main loop, drop every frame waiting to be sent, count the bus-off and clear INIT. The FDCAN then rejoins on its own. These runs force real bus-offs on the board and watch it come back.

**Setup**
- Firmware: open-crank `0136548` (branch `board-bus-off-recovery`), `tools/board/flash.sh demo-crane` (the CMake build) on the Level 1 NUCLEO-G431KB. The CubeIDE variant (`demo/main_user_code.c`) was not run on the board.
- Bus: the CANable 2 (slcan) at 250 kbit/s on `can0`, plugged directly into a PC port. The Level 2 board was halted on the bus, so the CANable was the only other node, and the only one to acknowledge the board's frames. No engine was on the bus, so the controller waited for one (`state` 0, `fault` 0) and sent its own frames every 10 ms (`0CFF2127`, `0CFF5127`).
- Capture: the board's serial line (`vcp.txt`, one row a second, columns as in `platforms/stm32g4/README.md`), `candump -t a can0` (`candump_excerpt.txt`, epoch seconds, trimmed to the windows below), and `../sender.sh` sending `18FEF1FC` every 10 ms. Serial numbers are masked.

## `bitrate/`: the adapter at the wrong bit rate (the proof)

`bitrate_flip.sh` (run with sudo) moved the CANable to 500 kbit/s for 2 s, three times, 15 s apart, while the board kept sending at 250 kbit/s. At the wrong rate the adapter's error flags and its frames destroy the board's frames. The board's transmit error counter climbs by 8 on each one, and the FDCAN goes bus-off. `flips.log` holds the times (epoch ms). Each switch restarts `slcand`, which takes about 1 s, so the adapter is off the bus for about 1 s before and after each 500 kbit/s window.

| Switch | `bus_off` | `tx_flushed` | Last board frame before the switch | Board frames again |
|---|---|---|---|---|
| 1 | 0 → 71 | 0 → 605 | at the switch (under 1 ms) | with the adapter's first frames, 1.08 s after the switch back (`slcand`'s restart) |
| 2 | 71 → 145 | 605 → 1210 | 6 ms before | 1.07 s after the switch back, the first frame `candump` saw |
| 3 | 145 → 221 | 1210 → 1820 | 3 ms before | 1.08 s after the switch back, the first frame `candump` saw |

- **The board left every bus-off by itself.** In each 500 kbit/s window it went bus-off and came back over and over (71, 74 and 76 times), and stopped counting once the adapter returned to 250 kbit/s. It was never reset: `ms` runs on without a new header.
- **It was already on the bus when the adapter came back.** Its frames are among the first ones `candump` received after each `slcand` restart.
- **Queued frames were dropped, not sent late.** `tx_flushed` grew by 605, 605 and 610: the software queue plus the FDCAN's pending buffers at each bus-off.
- **After the run, read over SWD with the board running:** `CCCR` `0x00001000` (INIT 0), `ECR` `0x00ff0000` (TEC 0, REC 0, the error log saturated), `PSR` `0x0000070f` (not bus-off, not error passive), `TXBRP` 0.

**A gap that is not a bus-off.** Between switches 2 and 3, with no switch running, the board's frames stopped for 1.1 s and then for 3.2 s (`candump_excerpt.txt`, epoch 1797684227.8 to 1797684233.7). In the same seconds the board received nothing (`rx_frames` still), could not send, and dropped 835 frames (`tx_dropped` 1639 → 2474), but `bus_off` did not move. This is the adapter leaving the bus (F-177): with nobody to acknowledge, the board's frames get acknowledgement errors, which stop at error passive and never reach bus-off. The board came back as soon as the adapter did, with nothing restarted.

## `cable/`: the cable pulled and plugged in (no bus-off)

Before the bit-rate run, the board's CAN wires were pulled from the breadboard and plugged back in three times while frames flowed, as on 2026-12-15. The board's frames stopped for 1.87 s, 0.62 s and 5.97 s, and it dropped 1639 frames from its full queue. `bus_off` stayed at 0, and the board came back by itself each time. Over SWD afterwards, `ECR` showed 51 protocol errors in all for the three pulls, and TEC 0. With the cable out, nobody acknowledges the board's frames. Acknowledgement errors stop at error passive and never reach bus-off, so pulling the cable does not force a bus-off on this bench. Shorting CANH to CANL was not tried.
