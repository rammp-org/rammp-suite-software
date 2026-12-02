#!/usr/bin/env python3
"""Module.symvers for the out-of-tree NVIDIA modules this machine actually runs.

    python3 gmsl/symvers.py /lib/modules/$(uname -r)/updates > installed.symvers

The kernel headers' Module.symvers covers the in-tree kernel only. tegra-camera, nvhost and friends come
from Seeed's image under /lib/modules/<release>/updates, and their symbol CRCs (CONFIG_MODVERSIONS) can
differ from NVIDIA's /usr/src/nvidia/nvidia-oot/Module.symvers. A module built against the wrong CRCs
fails to load ("disagrees about version of symbol"), so read the CRCs from the installed .ko files.
"""
import os
import subprocess
import sys


def exports(ko):
    """(crc, symbol) for each symbol the module exports with a CRC."""
    crc = {}
    for line in subprocess.run(["readelf", "-sW", ko], capture_output=True, text=True).stdout.splitlines():
        f = line.split()
        if len(f) >= 8 and f[0].endswith(":") and f[7].startswith("__crc_"):
            crc[f[7][6:]] = int(f[1], 16) & 0xFFFFFFFF
    return sorted((c, s) for s, c in crc.items())


# Seeed's own GMSL drivers (maxim-serdes, max9296, max96712, ...) export the same symbol names as
# TechNexion's maxim-gmsl modules; listing them would make modpost resolve TechNexion's symbols to them.
SKIP = ("drivers/media/i2c",)


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else f"/lib/modules/{os.uname().release}/updates"
    n = 0
    for d, _, files in sorted(os.walk(root)):
        if any(os.path.relpath(d, root).startswith(s) for s in SKIP):
            continue
        for f in sorted(files):
            if f.endswith(".ko"):
                mod = os.path.join(d, f[:-3])
                # all marked GPL: modpost only uses the type to stop non-GPL modules, and these are GPL
                for c, sym in exports(os.path.join(d, f)):
                    print(f"0x{c:08x}\t{sym}\t{mod}\tEXPORT_SYMBOL_GPL\t")
                    n += 1
    if n == 0:
        sys.exit(f"no exported symbols with CRCs under {root}")
    print(f"{n} symbols from {root}", file=sys.stderr)


if __name__ == "__main__":
    main()
