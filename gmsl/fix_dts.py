#!/usr/bin/env python3
"""Fix a decompiled J501 GMSL device tree (the gm8 tree) in place, so its cameras stream without a panic.

    python3 gmsl/fix_dts.py recomputer-robo-vls-gm8.fixed.dts           # fix and report
    python3 gmsl/fix_dts.py --check recomputer-robo-vls-gm8.fixed.dts   # only report

The two fixes, both found on snorlax on 2026-12-02 (gmsl/README.md, "What broke"):
1. tegra_sinterface of the cameras on deserializer 0 (i2c@3190000), which feeds CSI port C: serial_c,
   not serial_g. Deserializer 1 (i2c@c250000) feeds port G and keeps serial_g.
2. Four sensor modes per TEVS node, one per AR0234 format in the TEVS driver's order. camera_common.c
   picks sensor_modes[i] by the format's index in the driver's list, and csi.c turns deskew on from what
   it reads there. With one mode, a 1920x1200 stream (index 3) reads garbage, deskew comes on, and
   nvcsi_deskew_setup dereferences a NULL device: a kernel panic at stream start.

Running it again changes nothing. Compile the result with dtc (gmsl/README.md has the full steps).
"""
import argparse
import collections
import re
import sys

# TEVS AR0234 formats, in the driver's order (tevs_tbls.h ar0234_frmfmt): width, height, top fps
MODES = [(640, 480, 120), (1280, 720, 120), (1920, 1080, 60), (1920, 1200, 60)]
SINTERFACE = {"i2c@3190000": "serial_c", "i2c@c250000": "serial_g"}  # deserializer 0 -> port C, 1 -> port G


def strip_strings(line):
    return re.sub(r'"(\\.|[^"\\])*"', '""', line)


def fix(lines):
    """(fixed lines, report): both fixes applied to every TEVS node."""
    out, stack, i = [], [], 0
    report = collections.Counter()
    while i < len(lines):
        line = lines[i]
        s = strip_strings(line).strip()
        m = re.match(r"([^\s{]+)\s*\{$", s)
        in_tevs = bool(stack) and stack[-1].startswith("tevs@")
        if m and in_tevs and re.fullmatch(r"mode\d+", m.group(1)):
            # this mode block, whole
            j, depth, block = i, 0, []
            while True:
                t = strip_strings(lines[j])
                depth += t.count("{") - t.count("}")
                block.append(lines[j])
                j += 1
                if depth <= 0:
                    break
            bus = stack[-2] if len(stack) > 1 else "?"
            if m.group(1) == "mode0":  # mode0..3 from mode0; any other mode nodes are dropped
                want = SINTERFACE.get(bus)
                for k, (w, h, fps) in enumerate(MODES):
                    for b in block:
                        b = re.sub(r"mode0 \{", f"mode{k} {{", b)
                        b = re.sub(r'(active_w = )"\d+"', rf'\1"{w}"', b)
                        b = re.sub(r'(active_h = )"\d+"', rf'\1"{h}"', b)
                        b = re.sub(r'((?:max|default)_framerate = )"\d+"', rf'\g<1>"{fps * 1000000}"', b)
                        if want:
                            b = re.sub(r'(tegra_sinterface = )"serial_\w"', rf'\1"{want}"', b)
                        out.append(b)
                report[(bus, "tevs nodes")] += 1
            i = j
            continue
        if m:
            stack.append(m.group(1))
        elif s == "};":
            stack.pop()
        out.append(line)
        i += 1
    return out, report


def describe(lines):
    """Per TEVS node: its modes (WxH, in node order) and sinterfaces, from the text."""
    nodes, stack, cur, mode = {}, [], None, None
    for line in lines:
        s = strip_strings(line).strip()
        m = re.match(r"([^\s{]+)\s*\{$", s)
        if m:
            stack.append(m.group(1))
            if len(stack) >= 2 and stack[-1].startswith("tevs@"):
                cur = f"{stack[-2]}/{stack[-1]}"
                nodes[cur] = {"modes": {}, "sinterface": set()}
            elif cur and re.fullmatch(r"mode\d+", m.group(1)):
                mode = int(m.group(1)[4:])
                nodes[cur]["modes"][mode] = {}
            continue
        if s == "};":
            top = stack.pop() if stack else ""
            if top.startswith("tevs@"):
                cur = None
            elif re.fullmatch(r"mode\d+", top):
                mode = None
            continue
        if cur is not None and mode is not None:
            for key in ("active_w", "active_h"):
                mm = re.search(rf'{key} = "(\d+)"', line)
                if mm:
                    nodes[cur]["modes"][mode][key] = mm.group(1)
            mm = re.search(r'tegra_sinterface = "(\w+)"', line)
            if mm:
                nodes[cur]["sinterface"].add(mm.group(1))
    for n in nodes.values():
        n["modes"] = [f"{v.get('active_w', '?')}x{v.get('active_h', '?')}" for _, v in sorted(n["modes"].items())]
    return nodes


def check(lines):
    ok = True
    want_modes = [f"{w}x{h}" for w, h, _ in MODES]
    nodes = describe(lines)
    if not nodes:
        print("no tevs@ nodes found: is this the decompiled camera device tree?")
        return False
    for name, n in nodes.items():
        bus = name.split("/")[0]
        good = n["modes"] == want_modes and n["sinterface"] == {SINTERFACE.get(bus)}
        ok &= good
        print(f"{'ok ' if good else 'BAD'} {name}: modes {' '.join(n['modes'])}; sinterface {' '.join(sorted(n['sinterface']))}")
    return ok


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dts", help="decompiled device tree, edited in place")
    ap.add_argument("--check", action="store_true", help="only report, change nothing")
    a = ap.parse_args()
    lines = open(a.dts).read().split("\n")
    if not a.check:
        lines, report = fix(lines)
        for (bus, what), n in sorted(report.items()):
            print(f"fixed {n} {what} on {bus}")
        open(a.dts, "w").write("\n".join(lines))
    ok = check(lines)
    print("all TEVS nodes are safe to stream" if ok else "NOT safe to stream: see BAD lines")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
