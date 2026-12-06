#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Check a viewer layout against a trace of its machine.

    tools/check_viewer.py viewer-crane.json crane.trace.csv

The layout (open-rig's format: panels, states, cluster, kinematics) names
trace columns. This script requires every column it names to be in the
trace and, when it has a "kinematics" block with a "check", the chain's end
computed from the joint columns to agree with the check columns (the radius
and the hook's height the plant wrote) within 0.01 m at every row. So the
layout's fixed offsets cannot drift from the crane's profile unnoticed.
Python standard library only. Exit 0 ok, 1 a problem.
"""
import csv
import json
import math
import sys

TOL_M = 0.01


def chain_end(links, get):
    x = y = z = heading = elev = 0.0
    for link in links:
        v = get(link["column"])
        unit = link.get("unit", "deg" if link["kind"] == "revolute" else "m")
        scale = {"deg": math.pi / 180.0, "rad": 1.0, "m": 1.0, "mm": 0.001}[unit]
        along, up = link.get("offset_m", [0.0, 0.0])
        x += along * math.cos(heading)
        y += along * math.sin(heading)
        z += up
        if link["kind"] == "revolute":
            if link["axis"] == "vertical":
                heading += v * scale
            else:
                elev += v * scale
        elif link["kind"] == "prismatic":
            d = v * scale
            x += d * math.cos(elev) * math.cos(heading)
            y += d * math.cos(elev) * math.sin(heading)
            z += d * math.sin(elev)
        else:
            falls = link.get("falls", 1)
            n = get(falls) if isinstance(falls, str) else float(falls)
            z -= v * scale / n
    return x * math.cos(heading) + y * math.sin(heading), z


def main():
    if len(sys.argv) != 3:
        print(__doc__, file=sys.stderr)
        return 1
    with open(sys.argv[1], encoding="utf-8") as f:
        layout = json.load(f)
    with open(sys.argv[2], newline="", encoding="utf-8") as f:
        rows = list(csv.reader(f))
    header, data = rows[0], rows[1:]
    idx = {n: i for i, n in enumerate(header)}
    named = [layout.get("time", "t_s")] + layout.get("states", [])
    for p in layout.get("panels", []):
        named += p["columns"]
    kin = layout.get("kinematics")
    if kin:
        for link in kin["links"]:
            named.append(link["column"])
            if isinstance(link.get("falls"), str):
                named.append(link["falls"])
            if "marker" in link:
                named.append(link["marker"]["column"])
        if "check" in kin:
            named += [kin["check"]["radius"], kin["check"]["height"]]
    missing = sorted({n for n in named if n not in idx})
    if missing:
        print(f"check_viewer: the trace has no column {', '.join(missing)}")
        return 1
    worst = 0.0
    if kin and "check" in kin:
        for k, row in enumerate(data):
            get = lambda n: float(row[idx[n]])  # noqa: E731
            r, z = chain_end(kin["links"], get)
            err = max(abs(r - get(kin["check"]["radius"])), abs(z - get(kin["check"]["height"])))
            worst = max(worst, err)
            if err > TOL_M:
                print(f"check_viewer: row {k + 2}: the chain's end ({r:.3f}, {z:.3f}) is {err:.3f} m from the trace's")
                return 1
    print(f"check_viewer: {len(set(named))} columns present; {len(data)} rows, the chain's end within {worst:.4f} m")
    return 0


if __name__ == "__main__":
    sys.exit(main())
