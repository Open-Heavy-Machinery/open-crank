# SPDX-License-Identifier: Apache-2.0
"""A minimal crane peer for open-crank's CI (v1.1): kinematics, no MuJoCo.

    open-crank-run --machine crane_mj scenarios/crane_mj/movements_light.csv \
        --peer "python3 -I tools/cosim/crane_kinematic_peer.py"

It answers the external crane's link (OC_LOAD_EXTERNAL,
sim/runtime/include/opencrank/runtime/load.h) with the smallest mechanics that
keeps the link honest: each joint moves at the speed the bench asks for, within
its end stops, unless the static force it needs to raise its load is above the
limit the bench gives (a stall); the forces are the static ones of a boom
shaped as open-crank's boom60. There is no sway and no dynamics.

It exists for the tests of the link and of a peer that is missing, slow or
gone (v1.1 criterion 5), which must not need MuJoCo. It is not the crane of
criteria 2 and 3: that is open-crane's ohm_cosim.py, MuJoCo's crane.

--stall-after N  answers N steps, then stops answering (a slow peer)
--exit-after N   answers N steps, then exits without a word (a peer that dies)

Standard library only, CPython 3.10 or later, as open-tick's reference peer.
"""

import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "..", "external", "open-tick", "tools", "cosim"))
import otk_cosim  # noqa: E402  (found through the line above, also under python3 -I)

STEP_NS = 10_000_000
DT = STEP_NS / 1e9
G = 9.81

# boom60's shape (profiles/cranes/boom60.yml), for the static forces only.
PIVOT_HEIGHT_M = 3.0
LUFF_MIN, LUFF_MAX = math.radians(1.2), math.radians(82.0)
BOOM_MIN, BOOM_MAX = 12.7, 60.0
BOOM_T, BOOM_CG = 25.0, 0.4
HOOK_MIN_HANG_M = 2.0
TELE_FRICTION_N = 20e3

TO_PEER = ["hoist.speed_m_s", "hoist.fmax_n", "luff.speed_rad_s", "luff.fmax_nm", "tele.speed_m_s",
           "tele.fmax_n", "slew.speed_rad_s", "slew.fmax_nm", "hook_t", "reeving",
           "pose.rope_m", "pose.luff_deg", "pose.boom_m", "pose.slew_deg"]
TO_BENCH = ["rope_m", "luff_rad", "boom_m", "slew_rad", "hoist.speed_m_s",
            "luff.speed_rad_s", "tele.speed_m_s", "slew.speed_rad_s", "hoist.force_n", "luff.torque_nm",
            "tele.force_n", "slew.torque_nm", "hook.dx_m", "hook.dy_m", "hook.z_m"]


class Crane:
    def __init__(self, stall_after, exit_after):
        self.pose = None
        self.rope = self.luff = self.boom = self.slew = 0.0
        self.stall_after = stall_after
        self.exit_after = exit_after

    def set_pose(self, pose):
        rope, luff_deg, boom, slew_deg = pose
        self.luff = min(max(math.radians(luff_deg), LUFF_MIN), LUFF_MAX)
        self.boom = min(max(boom, BOOM_MIN), BOOM_MAX)
        self.rope = max(rope, 0.0)
        self.slew = math.radians(slew_deg)
        self.pose = pose

    def step(self, k, v):
        if self.exit_after is not None and k >= self.exit_after:
            os._exit(0)
        if self.stall_after is not None and k >= self.stall_after:
            while True:
                time.sleep(3600)
        (hoist_v, hoist_fmax, luff_v, luff_fmax, tele_v, tele_fmax, slew_v, _slew_fmax,
         hook_t, reeving) = v[:10]
        pose = tuple(v[10:14])
        if pose != self.pose:
            self.set_pose(pose)
        falls = max(reeving, 1.0)
        head_z = PIVOT_HEIGHT_M + self.boom * math.sin(self.luff)
        hang = self.rope / falls
        on_ground = head_z - hang <= 0.0
        load_n = 0.0 if on_ground else hook_t * 1000.0 * G
        pull = load_n / falls
        arm = self.boom * math.cos(self.luff)
        luff_nm = (load_n + BOOM_T * 1000.0 * G * BOOM_CG) * arm
        tele_n = (load_n + 0.5 * BOOM_T * 1000.0 * G) * math.sin(self.luff) + TELE_FRICTION_N
        # A movement that raises its load moves only if its force is within the bench's limit.
        if not (hoist_v > 0.0 and pull > hoist_fmax):
            self.rope -= hoist_v * DT
        if not (luff_v > 0.0 and luff_nm > luff_fmax):
            self.luff = min(max(self.luff + luff_v * DT, LUFF_MIN), LUFF_MAX)
        if not (tele_v > 0.0 and tele_n > tele_fmax):
            self.boom = min(max(self.boom + tele_v * DT, BOOM_MIN), BOOM_MAX)
        self.slew += slew_v * DT
        head_z = PIVOT_HEIGHT_M + self.boom * math.sin(self.luff)
        self.rope = min(max(self.rope, falls * HOOK_MIN_HANG_M), falls * max(head_z, HOOK_MIN_HANG_M))
        hook_z = max(head_z - self.rope / falls, 0.0)
        return [self.rope, self.luff, self.boom, self.slew, hoist_v, luff_v, tele_v, slew_v,
                pull, luff_nm, tele_n, 0.0, 0.0, 0.0, hook_z]


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--stall-after", type=int, default=None, metavar="N")
    ap.add_argument("--exit-after", type=int, default=None, metavar="N")
    args = ap.parse_args(argv)
    crane = Crane(args.stall_after, args.exit_after)
    peer = otk_cosim.Peer(step_ns=STEP_NS, to_peer=TO_PEER, to_bench=TO_BENCH)
    return peer.run(crane.step)


if __name__ == "__main__":
    raise SystemExit(main(sys.argv[1:]))
