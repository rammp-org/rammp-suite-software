#!/usr/bin/env python3
"""A solved calibration -> the camera mounts file rammp-deployments publishes on /tf_static.

Reads results/<mode>/calibration.json (colmap_calib.py, or kalibr_to_json.py after a hand-eye) and writes
the mounts.yaml format of <deployment>/config/robots/<robot>/transforms/cameras.yaml: one transform per
camera, rig.yaml's base_frame -> export_frame. Copy the file there unchanged.

  python3 export/mounts.py <dataset>/results/refine/calibration.json [--out cameras.yaml] [--rig rig.yaml]

export_axes in rig.yaml picks the child frame's axes: "optical" (z forward, x right, y down: the frame the
images and camera_info use) or "link" (x forward, y left, z up, REP-103 body axes, as a driver's
<camera>_link). Camera heights come from the nominal mounts: planar driving cannot observe them.
"""
import argparse
import datetime
import json
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(os.path.dirname(HERE), "calibrate"))
from rig_config import load as load_rig  # noqa: E402

# optical_from_link: the link frame's x/y/z axes (forward, left, up) in optical coordinates
OPTICAL_FROM_LINK = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def quat_xyzw(R):
    """Unit quaternion (x, y, z, w) of a rotation matrix, w >= 0."""
    m = np.asarray(R, float)
    t = np.trace(m)
    if t > 0:
        s = 2.0 * np.sqrt(t + 1.0)
        q = [(m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s, s / 4]
    else:
        i = int(np.argmax(np.diag(m)))
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * np.sqrt(1.0 + m[i, i] - m[j, j] - m[k, k])
        q = [0.0, 0.0, 0.0, (m[k, j] - m[j, k]) / s]
        q[i] = s / 4
        q[j] = (m[j, i] + m[i, j]) / s
        q[k] = (m[k, i] + m[i, k]) / s
    q = np.array(q) / np.linalg.norm(q)
    return q if q[3] >= 0 else -q


def mounts(calib, rig):
    """[(camera, parent, child, xyz, quat_xyzw)] for the rig's cameras present in the calibration."""
    out = []
    for name in rig.cameras:
        c = calib["cameras"].get(name)
        if c is None or "base_from_optical" not in c:
            continue
        T = np.array(c["base_from_optical"], float)
        R = T[:3, :3] if rig.export_axes == "optical" else T[:3, :3] @ OPTICAL_FROM_LINK
        out.append((name, rig.base_frame, rig.export_frame(name), T[:3, 3], quat_xyzw(R)))
    return out


def render(calib, rig, source):
    ms = mounts(calib, rig)
    he = calib.get("hand_eye", {})
    cost = calib.get("colmap_stats", {}).get("BA final cost", "?")
    when = datetime.date.today().isoformat()
    lines = [
        f"# Fisheye camera mounts, solved {when} by rammp-suite-software calibration/fisheye (not hand-measured),",
        f"# in rammp-calibration's mounts.yaml format. Published by the manifest's static_tf node.",
        f"# Source: {source}",
        f"# Mode {calib.get('mode', '?')}, reference {calib.get('ref_camera', '?')}; bundle adjustment cost {cost};",
        f"# hand-eye over {he.get('frames', '?')} frames, residual {he.get('rot_residual_deg_rms', float('nan')):.3f} deg / "
        f"{1000 * he.get('trans_residual_m_rms', float('nan')):.1f} mm rms.",
        f"# Child frames have {rig.export_axes} axes. Heights (z) are the nominal mounts': planar driving does not",
        "# observe them.",
        "mounts:",
        "  ros__parameters:",
        f"    transforms: [{', '.join(m[0] for m in ms)}]",
    ]
    for name, parent, child, xyz, q in ms:
        lines += [f"    {name}:",
                  f"      parent: {parent}",
                  f"      child: {child}",
                  f"      xyz: [{', '.join(f'{v:.6f}' for v in xyz)}]",
                  f"      quat_xyzw: [{', '.join(f'{v:.9f}' for v in q)}]"]
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("calibration", help="results/<mode>/calibration.json")
    ap.add_argument("--out", help="default: cameras.yaml next to the calibration")
    ap.add_argument("--rig", help="rig description (default: $FISHEYE_RIG, else calibration/fisheye/rig.yaml)")
    a = ap.parse_args()
    rig = load_rig(a.rig)
    calib = json.load(open(a.calibration))
    out = a.out or os.path.join(os.path.dirname(os.path.abspath(a.calibration)), "cameras.yaml")
    text = render(calib, rig, os.path.abspath(a.calibration))
    solved = {m[0] for m in mounts(calib, rig)}
    missing = [c for c in rig.cameras if c not in solved]
    with open(out, "w") as f:
        f.write(text)
    print(f"mounts -> {out}" + (f" (no solved pose for {', '.join(missing)})" if missing else ""))


if __name__ == "__main__":
    main()
