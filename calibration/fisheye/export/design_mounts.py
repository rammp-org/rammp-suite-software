#!/usr/bin/env python3
"""The chair's design camera mounts, from the RAMMS sim's mount report -> a mounts file (design/<layout>.yaml).

The sim's report (ramms-sim doc/mebot_camera_mounts_<layout>.yaml, from Scripts/calib/mount_report.py) gives
each TN_* camera's base_link -> <cam>_link pose (x along the optical axis, y left, z up; URDF fixed-axis
roll, pitch, yaw). The output is in the same mounts.yaml format as export/mounts.py and the robot's
transforms/cameras.yaml, base_link -> fisheye_<pos>_<side> with link axes, the frame the gmsl camera node
puts its optical frame under. rig.yaml's design_mounts points at one, and the recorder uses it for any
camera /tf_static has no mount for.

  python3 export/design_mounts.py <ramms-sim>/doc/mebot_camera_mounts_rail_tail_balanced.yaml \
      --out design/rail_tail_balanced.yaml
"""
import argparse
import math
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from mounts import quat_xyzw  # noqa: E402

# sim name -> robot name (gmsl/README.md: left/right as seen sitting in the chair)
NAMES = {
    "TN_Front_L": "fisheye_front_left", "TN_Front_R": "fisheye_front_right",
    "TN_Side_L": "fisheye_side_left", "TN_Side_R": "fisheye_side_right",
    "TN_Rear_L": "fisheye_rear_left", "TN_Rear_R": "fisheye_rear_right",
}


def rpy_to_mat(r, p, y):
    """URDF fixed-axis roll, pitch, yaw: Rz(y) Ry(p) Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def render(report, layout, source):
    lines = [
        f"# Design fisheye mounts, layout {layout}: the RAMMS sim's poses, not measured on the chair.",
        f"# From {source} (ramms-sim Scripts/calib/mount_report.py) by export/design_mounts.py.",
        "# base_link -> <camera> with link axes (x along the optical axis, y left, z up); the gmsl camera",
        "# node publishes <camera> -> <camera>_optical_frame. Sim base_link: floor at z = "
        f"{report['frames'].get('floor_z_m', '?')} m.",
        "# Lens centre (entrance pupil); yaw from straight ahead (+ left), down = tilt below horizontal:",
    ]
    names = []
    for sim, cam in report["design"].items():
        if sim not in NAMES:
            raise SystemExit(f"{source}: unknown camera {sim}")
        names.append(NAMES[sim])
        lines.append(f"#   {NAMES[sim]:20s} xyz {cam['xyz_m'][0]:+.3f} {cam['xyz_m'][1]:+.3f} {cam['xyz_m'][2]:+.3f}"
                     f"  yaw {cam['yaw_deg']:+.0f}  down {cam['down_deg']:+.0f}")
    lines += ["mounts:", "  ros__parameters:", f"    transforms: [{', '.join(names)}]"]
    for sim, cam in report["design"].items():
        q = quat_xyzw(rpy_to_mat(*cam["urdf_rpy"]))
        lines += [f"    {NAMES[sim]}:",
                  "      parent: base_link",
                  f"      child: {NAMES[sim]}",
                  f"      xyz: [{', '.join(f'{v:.4f}' for v in cam['xyz_m'])}]",
                  f"      quat_xyzw: [{', '.join(f'{v:.9f}' for v in q)}]"]
    return "\n".join(lines) + "\n"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("report", help="ramms-sim doc/mebot_camera_mounts_<layout>.yaml")
    ap.add_argument("--out", required=True)
    a = ap.parse_args()
    layout = os.path.basename(a.report).removeprefix("mebot_camera_mounts_").removesuffix(".yaml")
    with open(a.report) as f:
        text = render(yaml.safe_load(f), layout, os.path.basename(a.report))
    with open(a.out, "w") as f:
        f.write(text)
    print(f"{layout} -> {a.out}")


if __name__ == "__main__":
    main()
