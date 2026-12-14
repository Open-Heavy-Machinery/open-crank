#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""The API check (docs/api.md): open-crank's contract against its snapshot.

From 1.0.0, open-crank follows Semantic Versioning 2.0.0 over the API that
docs/api.md declares: the codec headers and the call pattern of the four
reference units. This script extracts that API from the headers and compares
it with the snapshot of the current major version (api/v<major>.<minor>.<patch>.txt,
the newest one with the same major as opencrank/version.h):

- every public prototype (types only: a parameter's name is not part of it);
- every #define, with its value, and every enumeration constant, with its value;
- every typedef struct and its fields (type and name), except the contexts
  (*Ctx and the storage inside them), whose fields are not contract: only
  their names are;
- every extern constant (the *_DEFAULT_PARAMS).

Anything in the snapshot that is gone or different fails: that is a major
version. Anything new passes and is listed: a minor version.

It also checks that three lists of the contract's headers agree: the ones
docs/api.md declares ("What the contract is"), the ones this script reads
(HEADERS), and the INPUT of docs/api-reference/Doxyfile, the reference.
A header in one and not in another fails, named.

It also checks opencrank/version.h against CHANGELOG.md: the first "## "
heading names a version (vX.Y.Z) that must equal version.h's, or it is
"## Unreleased", and then version.h must be above the newest version below it.

Usage: tools/check_api.py [--include DIR] [--write]
  --include DIR  read the headers from DIR/opencrank (an installed prefix's
                 include directory) instead of the source tree's portable/
  --write        write the snapshot for version.h's version, then check
Exit:  0 the API keeps the snapshot and the version agrees; 1 otherwise.
"""

import argparse
import pathlib
import re
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent

# The contract's headers (docs/api.md), each under portable/<dir>/include/opencrank/.
HEADERS = {
    "version.h": "j1939",
    "j1939.h": "j1939",
    "j1939_81.h": "j1939",
    "j1939_diag.h": "j1939",
    "oc_msgs.h": "j1939",
    "oc_crane_msgs.h": "j1939",
    "oc_ep_msgs.h": "j1939",
    "oc_me_msgs.h": "j1939",
    "machine_ctrl.h": "machine_ctrl",
    "ecu.h": "engine_ecu",
    "pms_ctrl.h": "pms_ctrl",
    "propulsion_ctrl.h": "propulsion_ctrl",
}
# Storage, not contract: their names are part of the API, their fields are not.
OPAQUE_EXTRA = {"EcuWheel", "EcuArmPoint", "PmsSet"}
# Their names are contract, their values change with every release.
VERSION_MACROS = {"OC_VERSION_MAJOR", "OC_VERSION_MINOR", "OC_VERSION_PATCH", "OC_VERSION_STRING"}

IDENT = re.compile(r"[A-Za-z_]\w*")


def strip_comments(text):
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def norm(text):
    text = re.sub(r"\s+", " ", text).strip()
    text = re.sub(r"\s*\*\s*", " *", text)  # "T *x", "T* x", "T * x" -> "T *x"
    text = re.sub(r"\s*([(),\[\]])\s*", r"\1", text)
    return text.replace(",", ", ")


def param_type(param):
    """A parameter without its name: 'const McParams *p' -> 'const McParams *'."""
    param = norm(param)
    if param in ("void", "...") or not param:
        return param
    m = re.match(r"^(.*?)([A-Za-z_]\w*)((?:\[[^\]]*\])*)$", param)
    if not m or not m.group(1).strip() and not m.group(1).endswith("*"):
        return param  # a type with no name
    head = m.group(1)
    if head.strip() == "" or head.strip() in ("const", "volatile", "struct", "enum", "unsigned", "signed"):
        return param
    return (head.rstrip() + m.group(3)).strip()


def statements(text):
    """Top-level declarations, split at ';' outside braces, preprocessor lines apart."""
    defines = []
    body = []
    for line in text.splitlines():
        s = line.strip()
        if s.startswith("#"):
            m = re.match(r"#\s*define\s+([A-Za-z_]\w*)(\([^)]*\))?\s*(.*)$", s)
            if m and not m.group(2):
                defines.append((m.group(1), norm(m.group(3))))
        else:
            body.append(line)
    out, cur, depth = [], [], 0
    for ch in "\n".join(body):
        if ch == "{":
            depth += 1
        elif ch == "}":
            depth -= 1
        if ch == ";" and depth == 0:
            out.append("".join(cur).strip())
            cur = []
        else:
            cur.append(ch)
    return defines, [s for s in out if s]


def enum_values(body, consts):
    values = []
    nxt = 0
    for item in [i.strip() for i in body.split(",") if i.strip()]:
        if "=" in item:
            name, expr = [x.strip() for x in item.split("=", 1)]
            try:
                v = int(eval(re.sub(r"(?<=\d)[uUlL]+\b", "", expr), {}, dict(consts)))
                nxt = v + 1
                values.append((name, str(v)))
            except Exception:
                values.append((name, norm(expr)))
                nxt = None
        else:
            values.append((name := item, str(nxt) if nxt is not None else "?"))
            nxt = nxt + 1 if nxt is not None else None
        consts[values[-1][0]] = int(values[-1][1]) if values[-1][1].lstrip("-").isdigit() else 0
    return values


def extract(header_path, header):
    entries = {}
    defines, stmts = statements(strip_comments(header_path.read_text()))
    guard = "OPEN_CRANK_" + header[:-2].upper() + "_H"
    consts = {}
    for name, value in defines:
        if name == guard:
            continue
        entries[f"{header}\tdefine {name}"] = "" if name in VERSION_MACROS else value
    for st in stmts:
        s = norm(st)
        m = re.match(r"^typedef struct(?: \w+)? ?\{(.*)\} ?(\w+)$", s)
        if m:
            name = m.group(2)
            opaque = name.endswith("Ctx") or name in OPAQUE_EXTRA
            entries[f"{header}\tstruct {name}"] = "opaque" if opaque else "public"
            if not opaque:
                for field in [f.strip() for f in m.group(1).split(";") if f.strip()]:
                    fm = re.match(r"^(.*?)([A-Za-z_]\w*)((?:\[[^\]]*\])*)$", field)
                    entries[f"{header}\tfield {name}.{fm.group(2)}"] = (fm.group(1).strip() + fm.group(3)).strip()
            continue
        m = re.match(r"^typedef enum(?: \w+)? ?\{(.*)\} ?(\w+)$", s)
        if m:
            entries[f"{header}\tenum {m.group(2)}"] = "public"
            for name, value in enum_values(m.group(1), consts):
                entries[f"{header}\tconst {name}"] = value
            continue
        m = re.match(r"^enum ?\{(.*)\}$", s)
        if m:
            for name, value in enum_values(m.group(1), consts):
                entries[f"{header}\tconst {name}"] = value
            continue
        m = re.match(r"^extern (.*?)(\w+)$", s)
        if m:
            entries[f"{header}\textern {m.group(2)}"] = m.group(1).strip()
            continue
        m = re.match(r"^(.*?)(\w+)\((.*)\)$", s)
        if m and not s.startswith("typedef"):
            params = ", ".join(param_type(p) for p in m.group(3).split(","))
            entries[f"{header}\tfunc {m.group(2)}"] = f"{m.group(1).strip()} ({params})"
            continue
        entries[f"{header}\tother {s[:60]}"] = s
    return entries


def api(include_dir):
    entries = {}
    for header, unit in HEADERS.items():
        path = (include_dir / "opencrank" / header) if include_dir else ROOT / "portable" / unit / "include/opencrank" / header
        if not path.exists():
            print(f"FAIL  {header}: not found at {path}")
            sys.exit(1)
        entries.update(extract(path, header))
    return entries


def declared_headers():
    """The contract's headers in docs/api.md: the backquoted .h cells of the
    tables in "What the contract is"."""
    text = (ROOT / "docs/api.md").read_text()
    m = re.search(r"^## What the contract is\n(.*?)(?=^## )", text, flags=re.S | re.M)
    if not m:
        return None
    found = set()
    for line in m.group(1).splitlines():
        if line.startswith("|"):
            found.update(re.findall(r"\|\s*`([A-Za-z0-9_]+\.h)`\s*(?=\|)", line))
    return found


def doxyfile_headers():
    """The .h files of the Doxyfile's INPUT, as paths from the root."""
    text = (ROOT / "docs/api-reference/Doxyfile").read_text()
    m = re.search(r"^INPUT\s*=((?:[^\n]*\\\n)*[^\n]*)", text, flags=re.M)
    if not m:
        return None
    return {f for f in m.group(1).replace("\\\n", " ").split() if f.endswith(".h")}


def check_header_lists():
    """docs/api.md, HEADERS and the Doxyfile's INPUT name the same headers."""
    problems = []
    script = {f"portable/{unit}/include/opencrank/{h}" for h, unit in HEADERS.items()}
    doc = declared_headers()
    doxy = doxyfile_headers()
    if doc is None:
        return ['docs/api.md: no section "## What the contract is" to read the headers from']
    if doxy is None:
        return ["docs/api-reference/Doxyfile: no INPUT"]
    for h in sorted(doc - set(HEADERS)):
        problems.append(f"headers: {h} is in docs/api.md, not in tools/check_api.py's HEADERS")
    for h in sorted(set(HEADERS) - doc):
        problems.append(f"headers: {h} is in tools/check_api.py's HEADERS, not in docs/api.md")
    for path in sorted(script - doxy):
        problems.append(f"headers: {path} is in the contract, missing from the Doxyfile's INPUT")
    for path in sorted(doxy - script):
        problems.append(f"headers: {path} is in the Doxyfile's INPUT, not in the contract (docs/api.md)")
    if not problems:
        print(f"headers: docs/api.md, HEADERS and the Doxyfile's INPUT name the same {len(doc)}")
    return problems


def version():
    text = (ROOT / "portable/j1939/include/opencrank/version.h").read_text()
    parts = [int(re.search(rf"#define OC_VERSION_{k} (\d+)U", text).group(1)) for k in ("MAJOR", "MINOR", "PATCH")]
    string = re.search(r'#define OC_VERSION_STRING "([^"]+)"', text).group(1)
    return tuple(parts), string


def check_version(v, string):
    problems = []
    if string != "%d.%d.%d" % v:
        problems.append(f"version.h: OC_VERSION_STRING \"{string}\" is not {v[0]}.{v[1]}.{v[2]}")
    headings = [l for l in (ROOT / "CHANGELOG.md").read_text().splitlines() if l.startswith("## ")]
    released = [tuple(int(x) for x in m.groups()) for h in headings if (m := re.match(r"## v(\d+)\.(\d+)\.(\d+)\b", h))]
    if headings and headings[0].startswith("## Unreleased"):
        if released and v <= released[0]:
            problems.append(f"version.h is {string}, not above the CHANGELOG's newest release v%d.%d.%d" % released[0])
    elif not released or released[0] != v:
        problems.append(f"version.h is {string}, the CHANGELOG's first section is {headings[0] if headings else 'missing'}")
    return problems


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--include", type=pathlib.Path)
    ap.add_argument("--write", action="store_true")
    args = ap.parse_args()

    v, string = version()
    current = api(args.include)
    snap_dir = ROOT / "api"
    if args.write:
        snap_dir.mkdir(exist_ok=True)
        out = snap_dir / f"v{string}.txt"
        lines = [f"{k}\t{current[k]}" for k in sorted(current)]
        out.write_text("# open-crank's API at v%s (tools/check_api.py --write). Do not edit by hand.\n" % string
                       + "\n".join(lines) + "\n")
        print(f"wrote {out.relative_to(ROOT)}: {len(lines)} entries")

    problems = check_version(v, string) + check_header_lists()
    snaps = []
    for p in snap_dir.glob("v*.txt"):
        m = re.match(r"v(\d+)\.(\d+)\.(\d+)\.txt$", p.name)
        if m and int(m.group(1)) == v[0] and tuple(int(x) for x in m.groups()) <= v:
            snaps.append((tuple(int(x) for x in m.groups()), p))
    if not snaps:
        problems.append(f"no snapshot api/v{v[0]}.*.txt at or below {string}")
    else:
        snap_v, snap = max(snaps)
        old = {}
        for line in snap.read_text().splitlines():
            if line and not line.startswith("#"):
                header, key, value = line.split("\t", 2)
                old[f"{header}\t{key}"] = value
        removed = sorted(k for k in old if k not in current)
        changed = sorted(k for k in old if k in current and current[k] != old[k])
        added = sorted(k for k in current if k not in old)
        print(f"API against {snap.relative_to(ROOT)}: {len(old)} entries, "
              f"{len(removed)} removed, {len(changed)} changed, {len(added)} added")
        for k in removed:
            problems.append("removed  " + k.replace("\t", "  ") + "  (was: " + old[k] + ")")
        for k in changed:
            problems.append("changed  " + k.replace("\t", "  ") + f"  {old[k]!r} -> {current[k]!r}")
        for k in added:
            print("added    " + k.replace("\t", "  ") + "  " + current[k])
        others = [k for k in current if "\tother " in k]
        for k in others:
            problems.append("not understood  " + k.replace("\t", "  ") + ": teach tools/check_api.py this declaration")
    for p in problems:
        print("FAIL  " + p)
    if not problems:
        print(f"version {string} agrees with the CHANGELOG; the API keeps its snapshot")
    return 1 if problems else 0


if __name__ == "__main__":
    sys.exit(main())
