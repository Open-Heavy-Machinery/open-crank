#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""tools/cosim/compare_reference.py can fail (v1.1, criterion 3): on a made-up reference, a run within
tolerance passes; a column beyond it, a column without a tolerance that differs, a verdict that changes,
or a row missing fails. Standard library only; needs no peer."""

import csv
import gzip
import os
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "..", "tools", "cosim", "compare_reference.py")
FAILS = []

COLS = ["t_s", "crane.luff_deg", "ecu_state"]
ROWS = [["0.010", "60.000", "RUNNING"], ["0.020", "60.010", "RUNNING"], ["0.030", "60.020", "RUNNING"]]
VERDICTS = [["id", "verdict"], ["Z1", "PASS"], ["L1", "PASS"]]


def write(path, rows, gz=False):
    with (gzip.open(path, "wt", newline="") if gz else open(path, "w", newline="")) as fh:
        csv.writer(fh).writerows(rows)


def run(tmp, rows, verdicts):
    trace, ver = os.path.join(tmp, "run.trace.csv"), os.path.join(tmp, "run.verdicts.csv")
    write(trace, [COLS] + rows)
    write(ver, verdicts)
    r = subprocess.run([sys.executable, "-I", TOOL, tmp, "s", trace, ver], capture_output=True, text=True)
    return r.returncode, r.stdout + r.stderr


def expect(what, code, want, out):
    ok = code == want
    print(f"  {'ok  ' if ok else 'FAIL'} {what}: exit {code}")
    if not ok:
        FAILS.append(what)
        print(out)


def main():
    with tempfile.TemporaryDirectory() as tmp:
        with open(os.path.join(tmp, "tolerance.csv"), "w") as fh:
            fh.write("# made up\ncolumn,abs_tolerance,why\ncrane.luff_deg,0.05,two bits\n")
        write(os.path.join(tmp, "s.trace.csv.gz"), [COLS] + ROWS, gz=True)
        write(os.path.join(tmp, "s.verdicts.csv"), VERDICTS)
        expect("the reference itself", *run(tmp, ROWS, VERDICTS)[:1], 0, "")
        near = [r[:] for r in ROWS]
        near[1][1] = "60.050"
        expect("luff 0.04 off, within 0.05", *run(tmp, near, VERDICTS)[:1], 0, "")
        far = [r[:] for r in ROWS]
        far[2][1] = "60.080"
        code, out = run(tmp, far, VERDICTS)
        expect("luff 0.06 off, beyond 0.05", code, 1, out)
        other = [r[:] for r in ROWS]
        other[0][2] = "CRANKING"
        code, out = run(tmp, other, VERDICTS)
        expect("a column without a tolerance differs", code, 1, out)
        code, out = run(tmp, ROWS, [["id", "verdict"], ["Z1", "PASS"], ["L1", "FAIL"]])
        expect("a verdict changes", code, 1, out)
        code, out = run(tmp, ROWS[:2], VERDICTS)
        expect("a row missing", code, 1, out)
    print("ALL OK" if not FAILS else f"{len(FAILS)} FAILED")
    return 1 if FAILS else 0


if __name__ == "__main__":
    raise SystemExit(main())
