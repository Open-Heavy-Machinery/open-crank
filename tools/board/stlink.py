# SPDX-License-Identifier: Apache-2.0
"""Which board (v1.0, F-105): the bench may hold two NUCLEO-G431KBs, the same
part, that only their ST-LINK's serial number tells apart. The same rule as
tools/board/common.sh's oc_select_stlink: a board named by its serial (an
argument, or OC_STLINK_SERIAL) must be connected; with one ST-LINK it is that
one; with two and none named, the tool refuses to run.
"""

import glob
import os

ST_VENDOR = "0483"
ST_LINK_PRODUCTS = {"3748", "374b", "374d", "374e", "374f", "3752", "3753", "3754", "3757"}


def serials():
    """The serial of every ST-LINK connected, sorted."""
    root = os.environ.get("OC_SYSFS_USB", "/sys/bus/usb/devices")
    found = set()
    for d in glob.glob(os.path.join(root, "*")):
        try:
            with open(os.path.join(d, "idVendor")) as f:
                vendor = f.read().strip()
            with open(os.path.join(d, "idProduct")) as f:
                product = f.read().strip()
            with open(os.path.join(d, "serial")) as f:
                serial = f.read().strip()
        except OSError:
            continue
        if vendor == ST_VENDOR and product in ST_LINK_PRODUCTS:
            found.add(serial)
    return sorted(found)


def select(serial, what="the board"):
    """The serial to use for @p what, or SystemExit(2) with the reason."""
    present = serials()
    if serial:
        if serial not in present:
            raise SystemExit(f"no ST-LINK with serial {serial} for {what}; connected: {', '.join(present) or 'none'}")
        return serial
    if not present:
        raise SystemExit(f"no ST-LINK connected for {what}")
    if len(present) > 1:
        raise SystemExit(f"{len(present)} ST-LINKs connected ({', '.join(present)}): name {what} by its serial (F-105)")
    return present[0]


def vcp(serial):
    """The virtual COM port of the ST-LINK with @p serial, or SystemExit(2)."""
    found = sorted(glob.glob(f"/dev/serial/by-id/*STLINK*_{serial}-if02"))
    if len(found) != 1:
        raise SystemExit(f"the virtual COM port of ST-LINK {serial}: found {len(found)}")
    return found[0]


def env(serial):
    """The environment for flash.sh and reset.sh, naming that board."""
    e = dict(os.environ)
    e["OC_STLINK_SERIAL"] = serial
    return e
