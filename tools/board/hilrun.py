#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Level 2 in a closed loop on the bench: the plant against the board's engine ECU (v0.4).

The NUCLEO-G431KB runs the reference engine ECU (oc-stm32g4-ecu); the Tang
Nano 20K runs open-tick's bridge; the host runs open-crank-hil: the Level 2
plant, the hoist pump and the reference machine controller, one step per
1 ms through open-tick's hard loop. The bridge turns the crank and cam from
the plant's angle and captures the six injectors; TSC1 and EEC1 go over the
CAN interface.

For each scenario (default: every scenario of scenarios/l2 the board can
play), this script:
  - loads the bridge into the Tang's SRAM, fresh: its phase accumulator is the
    plant's angle only from a freshly loaded bitstream;
  - resets the NUCLEO, so the ECU starts from rest (no latched trip);
  - runs open-crank-hil with the scenario's criteria, the fidelity check
    (sim/l2/fidelity.csv against the bridge's), and writes the trace, the
    frame log, the verdicts, the jitter budget and open-tick's budget of the
    hard run;
  - keeps the ECU's USART2 lines received during the run next to them.
A hard run that is not ok (exit 3) is retried once; both outputs are kept.

With --mc (v0.8), the machine controller is not the loop's: open-crank-mc
runs as its own process on the CAN interface for each run, open-crank-hil
gets --external-mc, and candump logs the bus with the kernel's timestamps.
The period of the controller's TSC1 to the ECU is measured from that log
(the controller's own 10 ms period, as the bus saw it).
The BL616 on the Tang resets its USB now and then (about every 15 min of
running on the reference bench, 2026-11-28): such a run ends aborted with
abort=io in its budget, and the next load of the bridge is retried.

With --machine (v0.9), a machine whose engine A is the d936la6 runs at Level 2:
its second engine and the crane's plant run on the host beside the board's
engine A (open-crank-hil --machine). The NUCLEO gets oc-stm32g4-ecu-claim:
with two engines on the segment the ECU claims its address (J1939-81), and
with --mc the controller runs with --claim (and --crane for crane).

With --mc-board (v1.0), the machine controller is the Level 1 board, a second
NUCLEO-G431KB on the bus running oc-stm32g4-demo (oc-stm32g4-demo-claim with
--machine, oc-stm32g4-demo-crane for crane): no open-crank-mc is started,
open-crank-hil gets --external-mc as with --mc, candump logs the bus, and the
Level 1 board is reset before each run and its USART2 lines kept as well. The two boards are the same part and
only their ST-LINK serial tells them apart (F-105): with two ST-LINKs
connected, --l2-serial (the ECU's board) is required, and --l1-serial with
--mc-board.

scenarios/l2/crank_tooth_lost is left out: it removes crank teeth in the
in-memory edge model, and the bridge has no such fault.

Usage:
  tools/board/hilrun.py --hil build/open-crank-hil \\
      --bitstream <open-tick>/build-gateware/bridge.fs [--scenarios a,b,...]
      [--bridge-fidelity external/open-tick/gateware/tang_nano_20k/fidelity.csv]
      [--iface can0] [--no-flash] [--mc build/open-crank-mc | --mc-board] [--machine crane]
      [--l2-serial SERIAL] [--l1-serial SERIAL] [--out DIR]

Needs openFPGALoader on PATH (open-tick: eval "$(tools/fpga_toolchain.sh)"),
the CAN interface up, and the tools of tools/board/setup.sh. Python standard
library only. Exit 0 every scenario passed, 1 one did not, 2 the bench is not
ready. The NUCLEO is left running oc-stm32g4-ecu (oc-stm32g4-ecu-claim with --machine),
and with --mc-board the Level 1 board its controller build.
"""
import argparse
import glob
import hashlib
import os
import re
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(os.path.dirname(HERE))
sys.dont_write_bytecode = True  # no __pycache__ next to the tools
sys.path.insert(0, HERE)
from wirecheck import SerialLines, one, run  # noqa: E402
import stlink  # noqa: E402

NOT_ON_THE_BOARD = {"crank_tooth_lost"}  # a fault of the in-memory edge model only


def md5(path):
    with open(path, "rb") as f:
        return hashlib.md5(f.read()).hexdigest()


def field(pattern, text, cast=str, default=None):
    m = re.search(pattern, text)
    return cast(m.group(1)) if m else default


def budget_row(path, quantity):
    """The measured value of one row of a budget file (open-tick's or open-crank's jitter), or None."""
    if not os.path.exists(path):
        return None
    with open(path) as f:
        for line in f:
            p = line.strip().split(",")
            if p[0] == quantity and len(p) >= 3 and p[2] != "":
                return float(p[2])
    return None


def usb_topology(tty):
    """The sysfs path of the Tang's USB device, its port path (as 3-2) and the hubs between the root and it (F-23)."""
    dev = os.path.realpath(f"/sys/class/tty/{os.path.basename(os.path.realpath(tty))}/device")
    port = os.path.basename(os.path.dirname(dev)).split(":")[0]  # 3-2 or 1-5.3.4
    return dev, port, port.count(".")


def tsc1_periods(path, mc_address, ecu_address):
    """The periods (s) between the controller's TSC1 frames to the ECU in a candump -L log."""
    t_prev, out = None, []
    if not os.path.exists(path):
        return out
    with open(path) as f:
        for line in f:
            m = re.match(r"\((\d+\.\d+)\) \S+ ([0-9A-Fa-f]{8})#", line)
            if not m:
                continue
            ident = int(m.group(2), 16)
            pf, da, sa = (ident >> 16) & 0xFF, (ident >> 8) & 0xFF, ident & 0xFF
            if pf != 0 or da != ecu_address or sa != mc_address:  # TSC1 is PGN 0, peer to peer
                continue
            t = float(m.group(1))
            if t_prev is not None:
                out.append(t - t_prev)
            t_prev = t
    return out


def pct(sorted_values, q):
    return sorted_values[max(0, int(-(-q * len(sorted_values) // 1)) - 1)]


def load_bridge(bitstream):
    """Loads the bridge fresh. The BL616 sometimes resets its USB (it is gone for about a second), so a
    failed load is tried again, up to three times."""
    for attempt in range(3):
        print("== load the bridge into the Tang's SRAM (fresh)", flush=True)
        r = subprocess.run(["openFPGALoader", "-b", "tangnano20k", bitstream], stdout=subprocess.PIPE,
                           stderr=subprocess.STDOUT, text=True)
        if r.returncode == 0:
            return
        print(f"   openFPGALoader failed (exit {r.returncode}); the BL616 may be re-enumerating", flush=True)
        time.sleep(3.0)
    print(r.stdout)
    sys.exit("hilrun: cannot load the bridge")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--hil", required=True, help="open-crank-hil")
    ap.add_argument("--bitstream", required=True, help="open-tick's bridge.fs, loaded into the Tang's SRAM")
    ap.add_argument("--bridge-fidelity", default=os.path.join(ROOT, "external/open-tick/gateware/tang_nano_20k/fidelity.csv"))
    ap.add_argument("--scenarios", help="comma-separated names in scenarios/l2, or paths under scenarios/ such as "
                    "crane_l2/hoist_step_heavy (default every one of scenarios/l2 the board can play)")
    ap.add_argument("--iface", default="can0")
    ap.add_argument("--no-flash", action="store_true", help="the NUCLEO already runs oc-stm32g4-ecu")
    ap.add_argument("--mc", help="open-crank-mc: the machine controller as its own process on the interface (v0.8)")
    ap.add_argument("--mc-address", type=lambda x: int(x, 0), default=0x27, help="its source address (default 0x27)")
    ap.add_argument("--mc-board", action="store_true", help="the machine controller is the Level 1 board on the bus (v1.0)")
    ap.add_argument("--l2-serial", help="the ST-LINK serial of the Level 2 board (the ECU); needed with two connected (F-105)")
    ap.add_argument("--l1-serial", help="the ST-LINK serial of the Level 1 board (the controller), with --mc-board")
    ap.add_argument("--machine", help="a machine with a second engine (twin, mixed, crane; v0.9): the board runs oc-stm32g4-ecu-claim")
    ap.add_argument("--out", default="hilrun-out")
    a = ap.parse_args()
    firmware = "ecu-claim" if a.machine else "ecu"
    mc_args = (["--claim"] + (["--crane"] if a.machine == "crane" else [])) if a.machine else []
    if not os.access(a.hil, os.X_OK) or not os.path.isfile(a.bitstream) or not os.path.isfile(a.bridge_fidelity):
        print("hilrun: --hil must be an executable, --bitstream and --bridge-fidelity files", file=sys.stderr)
        return 2
    if a.mc and a.mc_board:
        print("hilrun: --mc and --mc-board are two different controllers: give one", file=sys.stderr)
        return 2
    if a.mc and not os.access(a.mc, os.X_OK):
        print("hilrun: --mc must be an executable", file=sys.stderr)
        return 2
    if not os.path.exists(f"/sys/class/net/{a.iface}"):
        print(f"hilrun: no {a.iface}; bring it up first", file=sys.stderr)
        return 2
    l2 = os.path.join(ROOT, "scenarios", "l2")

    def rel(n):  # a name with a "/" is relative to scenarios/ (crane_l2/hoist_step_heavy), else to scenarios/l2
        return os.path.join("scenarios", n + ".csv") if "/" in n else os.path.join("scenarios", "l2", n + ".csv")
    if a.scenarios:
        names = [x.strip() for x in a.scenarios.split(",") if x.strip()]
    else:
        names = sorted(os.path.basename(p)[:-4] for p in glob.glob(os.path.join(l2, "*.csv"))
                       if not p.endswith(".accept.csv") and os.path.basename(p)[:-4] not in NOT_ON_THE_BOARD)
    for n in names:
        if not os.path.isfile(os.path.join(ROOT, rel(n))):
            print(f"hilrun: no scenario {rel(n)}", file=sys.stderr)
            return 2
    os.makedirs(a.out, exist_ok=True)
    try:
        l2_serial = stlink.select(a.l2_serial or os.environ.get("OC_STLINK_SERIAL"), "the Level 2 board (--l2-serial)")
        l1_serial = stlink.select(a.l1_serial, "the Level 1 board (--l1-serial)") if a.mc_board else None
        if l1_serial == l2_serial:
            raise SystemExit("--l1-serial and --l2-serial name the same board")
        vcp = stlink.vcp(l2_serial)
        l1_vcp = stlink.vcp(l1_serial) if l1_serial else None
    except SystemExit as e:
        print(f"hilrun: {e}", file=sys.stderr)
        return 2
    # the controller claims its address when the ECU does (--machine), and runs crane mode on crane
    mc_firmware = {"crane": "demo-crane", None: "demo"}.get(a.machine, "demo-claim")
    external = a.mc or a.mc_board
    tang = one("/dev/serial/by-id/usb-SIPEED_USB_Debugger_*-if01-port0", "Tang Nano 20K UART")
    commit = subprocess.run(["git", "-C", ROOT, "rev-parse", "HEAD"], stdout=subprocess.PIPE, text=True).stdout.strip()
    bmd5 = md5(a.bitstream)
    usb, port, hubs = usb_topology(tang)
    if hubs:
        print(f"hilrun: warning: the Tang is behind {hubs} hub(s) (usb_path={port}), not on a root port (F-23)", flush=True)
    with open(os.path.join(a.out, "meta.txt"), "w") as f:
        f.write(f"commit={commit}\nbitstream_md5={bmd5}\nbridge_fidelity_md5={md5(a.bridge_fidelity)}\n"
                f"tang_usb={usb}\nusb_path={port} hubs_between_root_and_bl616={hubs}\n"
                f"host={os.uname().nodename}\niface={a.iface}\nscenarios={','.join(names)}\n"
                f"controller={'open-crank-mc on ' + a.iface + ' (external)' if a.mc else ('the Level 1 board, oc-stm32g4-' + mc_firmware + ', on ' + a.iface) if a.mc_board else 'in the loop'}\n"
                f"machine={a.machine or 'single'}\nfirmware=oc-stm32g4-{firmware}\n"
                f"l2_stlink={l2_serial}\n" + (f"l1_stlink={l1_serial}\n" if l1_serial else ""))

    if not a.no_flash:
        run([os.path.join(HERE, "flash.sh"), firmware], "build and program oc-stm32g4-" + firmware, env=stlink.env(l2_serial))
        if a.mc_board:
            run([os.path.join(HERE, "flash.sh"), mc_firmware],
                "program oc-stm32g4-" + mc_firmware + " into the Level 1 board", env=stlink.env(l1_serial))
    reader = SerialLines(vcp)
    reader.start()
    l1_reader = SerialLines(l1_vcp) if l1_vcp else None
    if l1_reader:
        l1_reader.start()
    results = []
    for name in names:
        for attempt in (1, 2):
            tag = name.replace("/", "_") if attempt == 1 else name.replace("/", "_") + ".attempt2"
            load_bridge(a.bitstream)
            run([os.path.join(HERE, "reset.sh")], "reset the NUCLEO: the ECU starts from rest", env=stlink.env(l2_serial))
            if a.mc_board:
                run([os.path.join(HERE, "reset.sh")], "reset the Level 1 board: the controller starts from INIT",
                    env=stlink.env(l1_serial))
            time.sleep(1.0)
            print(f"== {name} (attempt {attempt})", flush=True)
            o = os.path.join(os.path.abspath(a.out), tag)
            # paths relative to the repository (run from its root): no home directory in the outputs
            cmd = [os.path.abspath(a.hil), rel(name), "--dev", tang, "--can",
                   a.iface, "--quiet", "--fidelity", os.path.join("sim", "l2", "fidelity.csv"),
                   "--bridge-fidelity", os.path.relpath(os.path.abspath(a.bridge_fidelity), ROOT),
                   "--trace", o + ".trace.csv", "--frames", o + ".frames.csv", "--verdicts", o + ".verdicts.csv",
                   "--jitter", o + ".jitter.csv", "--budget", o + ".budget.csv",
                   "--bitstream-md5", bmd5, "--commit", commit]
            if a.machine:
                cmd += ["--machine", a.machine]
            side = []
            if external:
                cmd.append("--external-mc")
                dump = open(o + ".candump.log", "w")
                side = [subprocess.Popen(["candump", "-L", a.iface], stdout=dump, stderr=subprocess.STDOUT)]
            if a.mc:
                mclog = open(o + ".mc.log", "w")
                side.append(subprocess.Popen([os.path.abspath(a.mc), a.iface] + mc_args, stdout=mclog,
                                             stderr=subprocess.STDOUT))
            if external:
                time.sleep(0.5)  # the controller is up and sending before the plant starts
            t0 = time.monotonic()
            r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, cwd=ROOT)
            t1 = time.monotonic()
            time.sleep(0.3)
            for p in reversed(side):
                p.terminate()
                p.wait()
            if external:
                dump.close()
            if a.mc:
                mclog.close()
            with open(o + ".txt", "w") as f:
                f.write(r.stdout)
            with open(o + ".usart2.log", "w") as f:
                for t, x in reader.lines:
                    if t0 <= t <= t1 + 0.3:
                        f.write(f"{t - t0:.3f} {x}\n")
            if l1_reader:
                with open(o + ".l1.usart2.log", "w") as f:
                    for t, x in l1_reader.lines:
                        if t0 - 1.5 <= t <= t1 + 0.3:  # from its reset, before the plant starts
                            f.write(f"{t - t0:.3f} {x}\n")
            print(r.stdout, end="", flush=True)
            if r.returncode != 3:
                break
            print("   the hard run was not ok (exit 3); " + ("retrying once" if attempt == 1 else "giving up"), flush=True)
        crit = re.findall(r"^(PASS|FAIL)  ", r.stdout, re.M)
        per = sorted(tsc1_periods(o + ".candump.log", a.mc_address, 0x00)) if external else []
        results.append({
            "name": name, "rc": r.returncode, "attempt": attempt,
            "hard": field(r"hard run (\w+):", r.stdout, str, "?"),
            "pass": crit.count("PASS"), "n": len(crit),
            "inj": field(r", (\d+) injections,", r.stdout, int, 0),
            "misplaced": field(r"(\d+) misplaced", r.stdout, int, -1),
            "first_rev": field(r"first injection after ([\d.]+) rev", r.stdout, float, -1.0),
            "lag": field(r"capture lag max (\d+) steps", r.stdout, int, -1),
            "p99": budget_row(o + ".jitter.csv", "soi_err_p99_deg"),
            "max": budget_row(o + ".jitter.csv", "soi_err_max_deg"),
            "rtt": budget_row(o + ".budget.csv", "rtt_p99_ns"),
            "tsc1": (len(per), pct(per, 0.50), pct(per, 0.99), per[-1]) if per else None,
        })
    for rd in (reader, l1_reader):
        if rd:
            rd.stop = True
            rd.join()

    lines = ["scenario | criteria | hard run | injections | misplaced | first injection | capture lag max | "
             "start of injection p99 / max | round trip p99" + (" | TSC1 period p50 / p99 / max (n)" if external else "")]
    for x in results:
        p99 = f"{x['p99']:.4f}" if x["p99"] is not None else "-"
        mx = f"{x['max']:.4f}" if x["max"] is not None else "-"
        rtt = f"{x['rtt'] / 1e6:.2f} ms" if x["rtt"] is not None else "-"
        retry = " (retried)" if x["attempt"] == 2 else ""
        lines.append(f"{x['name']} | {x['pass']} of {x['n']} | {x['hard']}{retry} | {x['inj']} | {x['misplaced']} | "
                     f"{x['first_rev']:.2f} rev | {x['lag']} steps | {p99} / {mx} deg | {rtt}"
                     + ((f" | {x['tsc1'][1] * 1e3:.2f} / {x['tsc1'][2] * 1e3:.2f} / {x['tsc1'][3] * 1e3:.2f} ms"
                         f" ({x['tsc1'][0]})" if x["tsc1"] else " | -") if external else ""))
    failed = [x["name"] for x in results if x["rc"] != 0]
    lines.append("hilrun: " + ("every scenario passed" if not failed else f"FAILED: {', '.join(failed)}"))
    lines.append("the NUCLEO runs oc-stm32g4-" + firmware
                 + (f"; the Level 1 board oc-stm32g4-{mc_firmware}" if a.mc_board else ""))
    with open(os.path.join(a.out, "summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print()
    print("\n".join(lines))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
