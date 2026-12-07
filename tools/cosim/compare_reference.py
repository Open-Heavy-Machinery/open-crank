#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Compare a run of a crane_mj scenario with its reference (v1.1, criterion 3).

    tools/cosim/compare_reference.py <reference dir> <scenario name> <trace.csv> <verdicts.csv>

The reference directory (scenarios/crane_mj/reference/) holds, per scenario,
<name>.trace.csv.gz and <name>.verdicts.csv, from a run on the maintainer's
machine with open-crane's peer at the commit CI pins, and tolerance.csv,
written before any of them was measured. The run passes when:

- its verdicts are the reference's: the same ids, each PASS or FAIL alike;
- its trace has the same columns and rows, and each column listed in
  tolerance.csv is within its absolute tolerance at every row; every other
  column is equal as text.

It says whether the two traces are identical byte for byte (determinism across
machines is measured and recorded, not required) and, per column, the largest
difference. Exit 0 if it passes, 1 if not, 2 for a file it cannot read.
Standard library only.
"""

import csv
import gzip
import os
import sys


def read_csv(path):
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rt", newline="") as fh:
        return list(csv.reader(fh))


def read_tolerance(path):
    rows = [r for r in csv.reader(open(path, newline="")) if r and not r[0].startswith("#")]
    if rows[0][:2] != ["column", "abs_tolerance"]:
        raise ValueError(f"{path}: the header is not column,abs_tolerance,why")
    return {r[0]: float(r[1]) for r in rows[1:]}


def verdicts(path):
    return {r["id"]: r["verdict"] for r in csv.DictReader(open(path, newline=""))}


def main(argv):
    if len(argv) != 4:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    ref_dir, name, trace_path, verdicts_path = argv
    try:
        tol = read_tolerance(os.path.join(ref_dir, "tolerance.csv"))
        ref = read_csv(os.path.join(ref_dir, f"{name}.trace.csv.gz"))
        run = read_csv(trace_path)
        ref_v = verdicts(os.path.join(ref_dir, f"{name}.verdicts.csv"))
        run_v = verdicts(verdicts_path)
    except (OSError, ValueError, KeyError) as e:
        print(f"compare_reference: {e}", file=sys.stderr)
        return 2
    fails = []
    if ref_v != run_v:
        diff = sorted(k for k in set(ref_v) | set(run_v) if ref_v.get(k) != run_v.get(k))
        fails.append("verdicts differ: " + ", ".join(f"{k} {ref_v.get(k)} -> {run_v.get(k)}" for k in diff))
    if ref[0] != run[0]:
        fails.append(f"columns differ: {len(ref[0])} in the reference, {len(run[0])} in the run")
    elif len(ref) != len(run):
        fails.append(f"rows differ: {len(ref) - 1} in the reference, {len(run) - 1} in the run")
    identical = ref == run
    worst = {}
    if not fails:
        cols = ref[0]
        for c, name_c in enumerate(cols):
            limit = tol.get(name_c)
            for i in range(1, len(ref)):
                a, b = ref[i][c], run[i][c]
                if a == b:
                    continue
                if limit is None or a == "" or b == "":
                    fails.append(f"{name_c} at row {i}: {a!r} in the reference, {b!r} in the run (must be equal)")
                    break
                d = abs(float(a) - float(b))
                if d > worst.get(name_c, (0.0, 0))[0]:
                    worst[name_c] = (d, i)
            if name_c in worst and worst[name_c][0] > limit + 1e-12:
                d, i = worst[name_c]
                fails.append(f"{name_c}: {d:g} at row {i} ({ref[i][0]} s), beyond {limit:g}")
    print(f"compare_reference {name}: verdicts {'same' if ref_v == run_v else 'DIFFERENT'} "
          f"({sum(v == 'PASS' for v in run_v.values())} of {len(run_v)} PASS); trace "
          f"{'identical byte for byte' if identical else 'not identical'}")
    for name_c, (d, i) in sorted(worst.items(), key=lambda kv: -kv[1][0] / max(tol.get(kv[0], 1.0), 1e-12)):
        print(f"  {name_c}: largest difference {d:g} at {ref[i][0]} s (tolerance {tol[name_c]:g})")
    for f in fails:
        print(f"  FAIL {f}")
    return 1 if fails else 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
