#!/usr/bin/env python3
"""After a boot: did each GMSL camera come up, and does it stream? Read-only; run as your user.

    python3 gmsl/check.py               # boot entry, drivers, per-port device chain, video nodes
    python3 gmsl/check.py --links       # + GMSL link lock read from each MAX96712 (i2c group)
    python3 gmsl/check.py --grab        # + stream each camera: frame rate, one frame -> /tmp/gmsl-p<N>.png
    python3 gmsl/check.py --dmesg       # + the camera lines of the kernel log (sudo dmesg)

Per port, the chain is: deserializer -> serializer -> GPIO expander -> TEVS sensor -> /dev/videoN.
The first link that is missing is where to look.
"""
import argparse
import glob
import os
import re
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from overlay import DES, LINKS, port_info  # noqa: E402

DT = "/proc/device-tree"
I2C = "/sys/bus/i2c/devices"
MODS = ["max_serdes_all_tn", "max96712_tn", "max96717_tn", "tevs"]
# MAX96712 link lock: CTRL3 (0x1a) for link A, CTRL12-14 (0x0a-0x0c) for B-D, bit 3 (max96712_tn.c)
LOCK_REG = [0x1A, 0x0A, 0x0B, 0x0C]


def read(path, default=None):
    try:
        with open(path, "rb") as f:
            return f.read().rstrip(b"\0").decode(errors="replace").strip()
    except OSError:
        return default


def run(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)


def i2c_bus_numbers():
    """{'i2c@3190000': 3, ...}: Linux bus number of each SoC I2C controller."""
    out = {}
    for d in glob.glob(f"{I2C}/i2c-*"):
        name = read(f"{d}/name", "")
        m = re.match(r"([0-9a-f]+)\.i2c$", name)
        if m:
            out[f"i2c@{m.group(1)}"] = int(d.rsplit("-", 1)[1])
    return out


def devices_by_of_node():
    """{device-tree path: (sysfs name, bound driver or None)} for every I2C client."""
    out = {}
    for d in glob.glob(f"{I2C}/*-*"):
        node = os.path.realpath(f"{d}/of_node") if os.path.exists(f"{d}/of_node") else None
        if not node:
            continue
        drv = os.path.basename(os.path.realpath(f"{d}/driver")) if os.path.exists(f"{d}/driver") else None
        out[node.replace("/sys/firmware/devicetree/base", "")] = (os.path.basename(d), drv)
    return out


def video_nodes():
    """{'tevs 7-004b': '/dev/video0', ...}"""
    out = {}
    for d in sorted(glob.glob("/sys/class/video4linux/video*")):
        name = read(f"{d}/name", "")
        m = re.search(r"(tevs \d+-[0-9a-f]{4})", name)
        if m:
            out[m.group(1)] = "/dev/" + os.path.basename(d)
    return out


def boot_info():
    ports = read(f"{DT}/tegra-camera-platform/rammp,gmsl-ports")
    build = read(f"{DT}/tegra-camera-platform/rammp,gmsl-build", "")
    badges = [read(p) for p in sorted(glob.glob(f"{DT}/tegra-camera-platform/modules/*/badge"))]
    print(f"kernel     {os.uname().release}")
    print(f"cmdline    {read('/proc/cmdline', '')[:110]}...")
    if ports is not None:
        print(f"device tree: gmsl/overlay.py ports {ports}  (build {build or '?'})")
        return [int(p) for p in ports.split()]
    tevs = sorted(glob.glob(f"{DT}/bus@0/i2c@*/tevs@*"))
    print(f"device tree: not from gmsl/build.sh; camera badges {badges}, TEVS nodes {[t[len(DT):] for t in tevs]}")
    ports = []
    for t in tevs:  # an older tree (gm2 / gm8): derive the ports from its TEVS nodes
        d = next((i for i, c in enumerate(DES) if c["bus"] == t.split("/")[-2]), None)
        try:
            link = int.from_bytes(open(f"{t}/technexion,gmsl-des-channel", "rb").read(), "big")
        except OSError:
            continue
        if d is not None:
            ports.append(4 * d + link)
    return sorted(ports)


# camera_common.c indexes the DT modes by the TEVS driver's format index (4 formats for the AR0234)
TEVS_FORMATS = 4


def mode_check():
    """Warn about TEVS nodes with fewer DT modes than the driver has formats: streaming them panics."""
    bad = []
    for t in sorted(glob.glob(f"{DT}/bus@0/i2c@*/tevs@*")):
        n = len(glob.glob(f"{t}/mode[0-9]*"))
        if n < TEVS_FORMATS:
            bad.append(f"{t[len(DT) + 7:]} ({n})")
    if bad:
        print(f"DANGER     TEVS nodes with fewer than {TEVS_FORMATS} modes: {', '.join(bad)}. Starting a stream at any "
              "size but 640x480 reads past their modes and panics the kernel (nvcsi_deskew_setup). Do not stream; "
              "boot a gmsl/build.sh tree.")
    return not bad


def modules():
    loaded = {l.split()[0] for l in open("/proc/modules")}
    state = "  ".join(f"{m} {'yes' if m in loaded else 'NO'}" for m in MODS)
    unit = run(["systemctl", "is-active", "rammp-gmsl.service"]).stdout.strip()
    print(f"drivers    {state}   (rammp-gmsl.service: {unit})")
    return all(m in loaded for m in MODS)


def find(devs, pattern):
    """(device-tree path, sysfs name, driver) of the first I2C client whose path matches."""
    for node, (name, drv) in sorted(devs.items()):
        if re.fullmatch(pattern, node):
            return node, name, drv
    return None, None, None


def tevs_node(bus, link):
    """The TEVS node on bus for deserializer channel link (its address differs between trees)."""
    for t in sorted(glob.glob(f"{DT}/bus@0/{bus}/tevs@*")):
        try:
            if int.from_bytes(open(f"{t}/technexion,gmsl-des-channel", "rb").read(), "big") == link:
                return t[len(DT):]
        except OSError:
            pass
    return None


def chain(ports):
    devs, videos = devices_by_of_node(), video_nodes()
    found = {}
    print("\nport  des link  deserializer       serializer         gpio expander      sensor             video")
    for p in ports:
        d, link, c = port_info(p)
        des = f"/bus@0/{c['bus']}/gmsl-deserializer@29"
        ser = rf"{re.escape(des)}/i2c-mux/i2c@{link}/gmsl-serializer@[0-9a-f]+"
        cells, video = [], "-"
        for kind, pattern in (("des", re.escape(des)), ("ser", ser), ("pca", ser + r"/i2c-mux/i2c@0/pca9554@[0-9a-f]+"),
                              ("tevs", re.escape(tevs_node(c["bus"], link) or "-"))):
            node, name, drv = find(devs, pattern)
            cells.append(f"{name} {drv}" if drv else (f"{name} UNBOUND" if name else "absent"))
            if kind == "tevs" and drv:
                video = videos.get(f"tevs {name}", "-")
        found[p] = video if video != "-" else None
        print(f"{p:>4}  {d:>3}  {LINKS[link]:>3}   " + "".join(f"{x:<19}" for x in cells) + video)
    others = {k: v for k, v in videos.items() if v not in found.values()}
    if others:
        print(f"other TEVS video nodes: {others}")
    return found


def links(ports):
    buses = i2c_bus_numbers()
    print("\nGMSL link lock (MAX96712 at 0x29; read only):")
    for d, c in enumerate(DES):
        bus = buses.get(c["bus"])
        state = []
        for link, reg in enumerate(LOCK_REG):
            r = run(["i2ctransfer", "-f", "-y", str(bus), "w2@0x29", "0x00", f"0x{reg:02x}", "r1"])
            if r.returncode:
                state = [f"no answer on i2c-{bus} ({(r.stderr.strip() or 'error')[:60]})"]
                break
            locked = int(r.stdout.split()[0], 16) & 0x08
            state.append(f"port {4 * d + link} ({LINKS[link]}) {'LOCKED' if locked else 'no lock'}")
        print(f"  des {d} (i2c-{bus}): " + ", ".join(state))
    print("  'no answer' is expected for a deserializer this device tree does not use: it stays in reset.")


def biggest_mode(dev):
    out = run(["v4l2-ctl", "-d", dev, "--list-formats-ext"]).stdout
    sizes = [tuple(map(int, m)) for m in re.findall(r"Size: Discrete (\d+)x(\d+)", out)]
    return max(sizes, key=lambda s: s[0] * s[1]) if sizes else (1920, 1200)


def grab(found, frames):
    print(f"\nstreaming {frames} frames per camera:")
    for p, dev in found.items():
        if not dev:
            print(f"  port {p}: no video node")
            continue
        w, h = biggest_mode(dev)
        fmt = f"width={w},height={h},pixelformat=UYVY"
        r = run(["v4l2-ctl", "-d", dev, f"--set-fmt-video={fmt}", "--stream-mmap", f"--stream-count={frames}"],
                timeout=60)
        fps = re.findall(r"([\d.]+) fps", r.stderr + r.stdout)
        if r.returncode:
            print(f"  port {p} {dev} {w}x{h}: FAILED ({(r.stderr.strip() or r.stdout.strip())[-200:]})")
            continue
        raw = f"/tmp/gmsl-p{p}.uyvy"
        run(["v4l2-ctl", "-d", dev, f"--set-fmt-video={fmt}", "--stream-mmap", "--stream-skip=10",
             "--stream-count=1", f"--stream-to={raw}"], timeout=30)
        png = to_png(raw, w, h, f"/tmp/gmsl-p{p}.png")
        print(f"  port {p} {dev} {w}x{h}: {fps[-1] + ' fps' if fps else 'streamed (no fps printed)'}"
              f"{', frame ' + png if png else ''}")


def to_png(raw, w, h, png):
    try:
        import cv2
        import numpy as np
    except ImportError:
        return raw
    try:
        data = np.fromfile(raw, np.uint8)[: w * h * 2].reshape(h, w, 2)
        cv2.imwrite(png, cv2.cvtColor(data, cv2.COLOR_YUV2BGR_UYVY))
        os.remove(raw)
        return png
    except (ValueError, OSError):
        return raw


def dmesg():
    print("\nkernel log (camera lines):")
    r = run(["dmesg"])
    if r.returncode:
        r = run(["sudo", "-n", "dmesg"])
    if r.returncode:
        print("  needs root: sudo dmesg | grep -iE 'tevs|max967|max_des|max_ser|serdes|gmsl|nvcsi|vi5|pca953'")
        return
    pat = re.compile(r"tevs|max967|max_des|max_ser|serdes|gmsl|nvcsi|vi5|pca953|tegra-camrtc|i2c-(3|7)\b", re.I)
    for line in r.stdout.splitlines():
        if pat.search(line):
            print("  " + line)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ports", nargs="*", type=int, help="ports to check (default: those in the booted device tree)")
    ap.add_argument("--links", action="store_true", help="read GMSL link lock from the deserializers")
    ap.add_argument("--grab", nargs="?", const=60, type=int, metavar="FRAMES", help="stream each camera")
    ap.add_argument("--dmesg", action="store_true", help="show the camera lines of the kernel log")
    a = ap.parse_args()
    ports = boot_info()
    ports = a.ports or ports
    safe = mode_check()
    modules()
    found = chain(ports) if ports else {}
    if not ports:
        print("no camera ports in this device tree")
    if a.links:
        links(ports)
    if a.grab and found and not safe:
        print("\n--grab skipped: this device tree would panic the kernel on stream start (see DANGER above)")
    elif a.grab and found:
        grab(found, a.grab)
    if a.dmesg:
        dmesg()
    ok = bool(found) and all(found.values())
    print(f"\n{'all' if ok else 'NOT all'} of ports {' '.join(map(str, ports))} have a video node")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
