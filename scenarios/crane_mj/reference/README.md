# crane_mj's reference runs (v1.1, criterion 3)

One trace (`<scenario>.trace.csv.gz`, gzip of `open-crank-run --trace`) and one set of verdicts
(`<scenario>.verdicts.csv`, `open-crank-accept-loop --verdicts`) per scenario of `scenarios/crane_mj/`,
recorded on 2026-12-07 on the maintainer's machine (`david-asus`, x86_64, Ubuntu 22.04, CPython 3.10,
MuJoCo 3.17.0 and NumPy 1.26.4 from open-crane's `tools/install.sh`), with open-crank built Release by gcc
and open-crane at commit `69b5c8c99a29f3c4e92ef167c8b3399b244101cc`.

`tolerance.csv` was committed before any of them was measured. `tools/cosim/compare_reference.py` compares a
run with them (ctest `reference_crane_mj_*`): the verdicts must be the same, and each column within its
tolerance at every row. Whether a run on another machine is identical byte for byte is recorded, not
required (docs/acceptance.md, "The crane with MuJoCo").

To record them again (a new open-crane commit, a change of the crane's behaviour on purpose): configure with
`-DOC_CRANE_MJ_PEER=...` at the new commit, run `ctest -L crane_mj`, then copy each
`build/tests/crane_mj_<scenario>_a.trace.csv` (gzip -9 -n) and `crane_mj_<scenario>.verdicts.csv` here, in
a commit of its own that says why.

**Recorded again on 2026-12-08** (SR-43, the LMB's cut held until the lever returns to neutral, F-144), on the
same machine and set-up, with open-crane at the same pinned commit: `luff_down_overload`, `hoist_over_chart`
and `tele_out_overload`, whose held levers no longer resume after the utilisation falls back under 100 %
(the speed request and the pump command change after the cut; their verdicts do not), and the new
`luff_down_held`.

**CI's pin moved on 2026-12-25** to open-crane `8b85445`, whose Python packages install from a
`requirements.txt`. Nothing was recorded again: the crane's model, its physics and the link are the same files.
