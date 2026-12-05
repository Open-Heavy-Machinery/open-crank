#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Bus load from a candump log (candump -L), counted frame by frame.

Each frame's length on the wire is computed exactly, not estimated: the bits
from the start of frame to the end of the CRC (with the CRC-15 computed over
them), plus the stuff bits CAN inserts after five equal bits in that range,
plus the fixed tail (CRC delimiter, ACK slot and delimiter, end of frame:
10 bits) and the 3-bit intermission before the next frame. A frame that
loses arbitration and is sent again, an error frame or an overload frame is
not in a candump log, so it is not counted: on a bench without errors there
are none.

The load is bits per second over the bit rate. The log's timestamps are when
the host saw each frame (on reception for other nodes' frames, at the echo of
its own), so the load is given over whole windows of one second, where that
jitter does not matter, and as the mean over the run.

Usage: busload.py LOG[.xz] [--bitrate 250000] [--skip-s 0] [--json OUT]
Prints the mean and the largest one-second load, with and without the
intermission, the frames per second, and the frames per identifier.
"""

import argparse
import collections
import json
import lzma
import re
import sys

LINE = re.compile(r"^\((\d+\.\d+)\)\s+\S+\s+([0-9A-Fa-f]{3}|[0-9A-Fa-f]{8})#([0-9A-Fa-f]*)\s*$")
TAIL_BITS = 10  # CRC delimiter 1, ACK slot 1, ACK delimiter 1, end of frame 7
INTERMISSION_BITS = 3


def crc15(bits):
    """CAN's CRC-15 (polynomial 0x4599) over a list of bits."""
    crc = 0
    for b in bits:
        top = ((crc >> 14) & 1) ^ b
        crc = (crc << 1) & 0x7FFF
        if top:
            crc ^= 0x4599
    return crc


def to_bits(value, width):
    return [(value >> (width - 1 - i)) & 1 for i in range(width)]


def frame_bits(can_id, extended, data):
    """Bits a classic data frame takes on the wire, stuffing included, without the intermission."""
    dlc = len(data)
    if extended:
        head = [0] + to_bits(can_id >> 18, 11) + [1, 1] + to_bits(can_id & 0x3FFFF, 18) + [0, 0, 0]
    else:
        head = [0] + to_bits(can_id, 11) + [0, 0, 0]
    bits = head + to_bits(dlc, 4)
    for byte in data:
        bits += to_bits(byte, 8)
    bits += to_bits(crc15(bits), 15)
    stuff = 0
    run_bit, run_len = bits[0], 1
    for b in bits[1:]:
        if b == run_bit:
            run_len += 1
            if run_len == 5:
                stuff += 1
                run_bit, run_len = 1 - b, 1  # the stuff bit starts the next run
                continue
        else:
            run_bit, run_len = b, 1
    return len(bits) + stuff + TAIL_BITS


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("log")
    ap.add_argument("--bitrate", type=int, default=250000)
    ap.add_argument("--skip-s", type=float, default=0.0, help="leave out the first seconds of the log")
    ap.add_argument("--json", help="also write the figures to this file")
    args = ap.parse_args()

    frames = []
    opener = lzma.open if args.log.endswith(".xz") else open
    for line in opener(args.log, "rt"):
        m = LINE.match(line.strip())
        if not m:
            continue
        ident, payload = m.group(2), m.group(3)
        data = bytes.fromhex(payload)
        if len(data) > 8:
            continue  # CAN FD: not on this bus
        frames.append((float(m.group(1)), int(ident, 16), len(ident) == 8, data))
    if not frames:
        print(f"busload: no frames in {args.log}", file=sys.stderr)
        return 2
    t0 = frames[0][0] + args.skip_s
    frames = [f for f in frames if f[0] >= t0]
    if not frames:
        print(f"busload: no frames after {args.skip_s} s", file=sys.stderr)
        return 2

    windows = collections.defaultdict(lambda: [0, 0, 0])  # second -> frames, bits, bits with intermission
    last = int(frames[-1][0] - t0)  # the last, partial second is left out
    per_id = collections.Counter()
    for t, ident, ext, data in frames:
        bits = frame_bits(ident, ext, data)
        k = int(t - t0)
        w = windows[k]
        w[0] += 1
        w[1] += bits
        w[2] += bits + INTERMISSION_BITS
        if k < last:
            per_id[(ident, ext)] += 1
    whole = sorted(k for k in windows if k < last)
    if not whole:
        print("busload: less than one whole second of frames", file=sys.stderr)
        return 2
    n_frames = sum(windows[k][0] for k in whole)
    bits = sum(windows[k][1] for k in whole)
    bits_ifs = sum(windows[k][2] for k in whole)
    secs = len(whole)
    peak = max(whole, key=lambda k: windows[k][2])
    out = {
        "log": args.log,
        "bitrate": args.bitrate,
        "seconds": secs,
        "frames": n_frames,
        "frames_per_s": n_frames / secs,
        "bits_per_frame_mean": bits / n_frames,
        "load_pct_mean": 100.0 * bits / secs / args.bitrate,
        "load_pct_mean_with_intermission": 100.0 * bits_ifs / secs / args.bitrate,
        "load_pct_max_1s": 100.0 * windows[peak][1] / args.bitrate,
        "load_pct_max_1s_with_intermission": 100.0 * windows[peak][2] / args.bitrate,
        "frames_max_1s": windows[peak][0],
        "per_id": {f"{i:08X}" if e else f"{i:03X}": c for (i, e), c in sorted(per_id.items())},
    }
    print(f"{secs} whole seconds, {n_frames} frames, {out['frames_per_s']:.1f} frames/s, "
          f"{out['bits_per_frame_mean']:.1f} bits per frame (stuffing included)")
    print(f"bus load at {args.bitrate} bit/s: mean {out['load_pct_mean']:.1f} % "
          f"({out['load_pct_mean_with_intermission']:.1f} % with the intermission); "
          f"largest second {out['load_pct_max_1s']:.1f} % "
          f"({out['load_pct_max_1s_with_intermission']:.1f} %, {out['frames_max_1s']} frames)")
    for ident, count in out["per_id"].items():
        print(f"  {ident}  {count:7d}  {count / secs:7.1f}/s")
    if args.json:
        with open(args.json, "w") as f:
            json.dump(out, f, indent=1)
    return 0


if __name__ == "__main__":
    sys.exit(main())
