#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""A scripted cab for free operation's tests (v1.2): a node of its own on a SocketCAN bus.

With --cab it plays a short, fixed script, as a person in a cab would, from its own source address:
OC_CRANE_LEVERS and OC_OPERATOR every 20 ms (docs/bus-interface.md). It listens meanwhile and checks
what the free operation promises:

  - the controller's spools follow the cab's levers (OC_CRANE_VALVES from the device under test);
  - once the cab falls silent with a lever held, every spool is back at 0 within 300 ms
    (the controller's 200 ms lever timeout, then at once: SR-42);
  - the bench (0xFC) sends no OC_CRANE_LEVERS and no OC_OPERATOR, and still sends OC_CRANE_SENSORS.

Without --cab it only listens, as on a bus with no cab: every spool must stay at 0.

    scripted_cab.py <can-interface> --seconds 18 [--cab 0x80] [--dut 0x27]

Python's standard library only (socket.AF_CAN, Linux). Exit 0 if every check passed, 1 if one failed.
Not a cab for people: open-crane's is (its v0.4).
"""

import argparse
import select
import socket
import struct
import sys
import time

CAN_EFF_FLAG = 0x80000000
CAN_EFF_MASK = 0x1FFFFFFF
FRAME = struct.Struct("=IB3x8s")

BENCH = 0xFC
PGN_OPERATOR = 0xFF20
PGN_LEVERS = 0xFF50
PGN_VALVES = 0xFF51
PGN_SENSORS = 0xFF52
PERIOD_S = 0.020

# The script: (from s, levers hoist, luff, tele, slew in %, hand throttle rpm or None, fault reset), or
# None from that time on for silence. The engines start from the scenario at 0.5 s; the criteria open at 4.5 s.
SCRIPT = [
    (0.0, (0.0, 0.0, 0.0, 0.0), None, False),
    (4.0, (0.0, 0.0, 0.0, 0.0), 1200.0, False),  # the hand throttle
    (5.0, (0.0, 0.0, 0.0, 0.0), 1200.0, True),  # the fault reset pressed, with no fault: nothing happens
    (5.2, (0.0, 0.0, 0.0, 0.0), 1200.0, False),
    (6.0, (0.0, 50.0, 0.0, 40.0), 1200.0, False),  # luffing up and slewing together
    (10.0, (0.0, 0.0, 0.0, 0.0), 1200.0, False),
    (11.0, (-30.0, 0.0, 0.0, 0.0), 1200.0, False),  # hoisting down, held when the cab falls silent
    (13.0, None, None, False),  # silence
    (15.0, (0.0, 0.0, 0.0, 0.0), None, False),  # back, neutral
]
FOLLOW = (8.0, 10.0)  # the spools must follow the levers here, after the flow's ramp
SILENT = (13.3, 15.0)  # every spool at 0 here


def pgn_of(can_id):
    return (can_id >> 8) & 0x3FFFF


def levers_frame(src, levers):
    data = b"".join(struct.pack("<H", round((v + 320.0) / 0.01)) for v in levers)
    return 0x18000000 | (PGN_LEVERS << 8) | src, data


def operator_frame(src, rpm, reset):
    raw = 0xFFFF if rpm is None else round(rpm / 0.125)
    return 0x18000000 | (PGN_OPERATOR << 8) | src, struct.pack("<HBB", raw, 0xFF, 0xFC | (1 if reset else 0)) + b"\xff" * 4


def spools(data):
    bits = int.from_bytes(data, "little")
    out = []
    for i in range(4):
        raw = (bits >> (12 * i)) & 0xFFF
        out.append(None if raw > 0xFAF else raw * 0.05 - 100.0)
    return out


def step_at(t):
    current = SCRIPT[0]
    for row in SCRIPT:
        if t >= row[0]:
            current = row
    return current


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("interface")
    ap.add_argument("--seconds", type=float, required=True)
    ap.add_argument("--cab", type=lambda s: int(s, 0), help="play the script from this address; without it, only listen")
    ap.add_argument("--dut", type=lambda s: int(s, 0), default=0x27)
    args = ap.parse_args()

    sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    sock.bind((args.interface,))
    sock.setblocking(False)

    bench_levers = bench_operator = bench_sensors = valves = 0
    follow = []  # (luff spool, slew spool, others' largest) while FOLLOW
    silent_max = 0.0
    any_max = 0.0
    t0 = time.monotonic()
    next_tx = t0
    while True:
        now = time.monotonic()
        t = now - t0
        if t >= args.seconds:
            break
        if args.cab is not None and now >= next_tx:
            _, levers, rpm, reset = step_at(t)
            if levers is not None:
                for can_id, data in (levers_frame(args.cab, levers), operator_frame(args.cab, rpm, reset)):
                    sock.send(FRAME.pack(can_id | CAN_EFF_FLAG, 8, data))
            next_tx += PERIOD_S
        ready, _, _ = select.select([sock], [], [], max(0.0, min(next_tx - time.monotonic(), 0.005)))
        while ready:
            try:
                raw = sock.recv(FRAME.size)
            except BlockingIOError:
                break
            can_id, dlc, data = FRAME.unpack(raw)
            can_id &= CAN_EFF_MASK
            src = can_id & 0xFF
            pgn = pgn_of(can_id)
            if src == BENCH:
                bench_levers += pgn == PGN_LEVERS
                bench_operator += pgn == PGN_OPERATOR
                bench_sensors += pgn == PGN_SENSORS
            elif src == args.dut and pgn == PGN_VALVES and dlc == 8:
                valves += 1
                s = [abs(v) if v is not None else 0.0 for v in spools(data)]
                tr = time.monotonic() - t0
                any_max = max(any_max, *s)
                if FOLLOW[0] <= tr <= FOLLOW[1]:
                    follow.append((s[1], s[3], max(s[0], s[2])))
                if SILENT[0] <= tr <= SILENT[1]:
                    silent_max = max(silent_max, *s)

    checks = []

    def check(ok, text):
        checks.append(ok)
        print(("PASS  " if ok else "FAIL  ") + text)

    check(valves > 0, f"the device under test sent OC_CRANE_VALVES ({valves} frames)")
    check(bench_levers == 0 and bench_operator == 0,
          f"the bench sent no OC_CRANE_LEVERS ({bench_levers}) and no OC_OPERATOR ({bench_operator})")
    check(bench_sensors > 0, f"the bench still sent OC_CRANE_SENSORS ({bench_sensors})")
    if args.cab is None:
        check(any_max == 0.0, f"without a cab every spool stayed at 0 (largest {any_max:.2f} %)")
    else:
        luff = [f[0] for f in follow]
        slew = [f[1] for f in follow]
        others = max((f[2] for f in follow), default=0.0)
        ratios = [lu / sl for lu, sl in zip(luff, slew) if sl > 1.0]
        check(bool(follow) and min(luff) > 1.0 and min(slew) > 1.0 and others == 0.0,
              f"the spools followed the cab's luff and slew levers from {FOLLOW[0]} to {FOLLOW[1]} s "
              f"(luff {min(luff, default=0):.2f}..{max(luff, default=0):.2f} %, slew {min(slew, default=0):.2f}.."
              f"{max(slew, default=0):.2f} %, the others at most {others:.2f} %)")
        check(bool(ratios) and all(abs(r - 50.0 / 40.0) <= 0.05 for r in ratios),
              f"each spool the same share of its lever (luff/slew {min(ratios, default=0):.3f}..{max(ratios, default=0):.3f}, "
              f"levers 50/40 = 1.25)")
        check(silent_max == 0.0, f"silent from 13 s with the hoist held: every spool at 0 from {SILENT[0]} s "
              f"(largest {silent_max:.2f} %)")
    return 0 if all(checks) else 1


if __name__ == "__main__":
    sys.exit(main())
