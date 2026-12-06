# The ECU's address claim on the board (2026-12-06)

v0.9 gives the reference engine ECU (`portable/engine_ecu`) a J1939-81 address claim. It is off by default; the board target `oc-stm32g4-ecu-claim` builds it on. This check runs the claiming ECU on a NUCLEO-G431KB alone on the bus, with frames sent by hand, to see the three things the claim must do on real hardware: claim at power-on and wait before sending, answer a Request for Address Claimed, and give up the address to a lower NAME. For how the claim works, see [docs/bus-interface.md](../../bus-interface.md).

- open-crank commit `a46a56c` plus the step-5 changes of the v0.9 branch (none of them touches the ECU); Arm GNU Toolchain 10.3.1; the CMake build. `ecu-claim.bin` MD5 `a6bf9799e8382e150b53a083ca2373df`.
- Flashed with `tools/board/flash.sh ecu-claim`; reset with `tools/board/reset.sh`.
- CAN runs on the CANable 2 at 250 kbit/s (`can0`). Logs are `candump -L can0`.

The board's NAME is `0x30000000FFE00001` (`MC_ENGINE_NAME_DEFAULT`), sent as `0100E0FF00000030`. It claims source address `0x00`.

## Power-on: [`power_on.candump.log`](power_on.candump.log)

The board was reset while `candump` ran. The first four EEC1 frames come from the image before the reset.

| Event | Time |
|---|---|
| Address Claimed `18EEFF00#0100E0FF00000030` | t₀ |
| First EEC1 `0CF00400` | t₀ + 250.7 ms |

J1939-81 asks for 250 ms between the claim and the first other message. EEC1 then runs every 10 ms.

## Request and conflict: [`request_and_conflict.candump.log`](request_and_conflict.candump.log)

```
cansend can0 18EAFFFC#00EE00                # Request for Address Claimed, global, from 0xFC
sleep 0.5
cansend can0 18EEFF00#0000E0FF00000030      # a claim of 0x00 with NAME 0x30000000FFE00000, lower by one
sleep 1.5
tools/board/reset.sh
```

| Event | Time | Board's answer |
|---|---|---|
| Request `18EAFFFC#00EE00` | 121.1827 s | Address Claimed `18EEFF00` at 121.1909 s: **8.2 ms** |
| Lower NAME claims `0x00` | 121.6891 s | Cannot Claim `18EEFFFE` (same NAME, null address) at 121.6921 s: **3.0 ms** |
| After the Cannot Claim | 121.692 to 123.365 s | **0 EEC1**: the board is silent |
| Reset | 123.3649 s | claims again; first EEC1 250.5 ms later |

The ECU keeps sending EEC1 between the Request and the conflict, as it should: answering a Request does not restart the wait.
