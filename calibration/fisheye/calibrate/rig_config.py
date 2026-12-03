#!/usr/bin/env python3
"""The rig description (calibration/fisheye/rig.yaml): camera names, topics, frames, reference camera.

  from rig_config import load; rig = load()           # $FISHEYE_RIG, else ../rig.yaml
  rig.cameras, rig.ref_camera, rig.image_topic("fisheye_front_left"), ...

From the shell (calibrate.sh, kalibr_calib.sh):
  python3 calibrate/rig_config.py ref_camera           # one value
  python3 calibrate/rig_config.py cameras              # space-separated list
"""
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = os.path.join(os.path.dirname(HERE), "rig.yaml")
SIM = os.path.join(os.path.dirname(HERE), "rig_sim.yaml")  # the RAMMS sim's rig
REQUIRED = ("base_frame", "ref_camera", "odom_topic", "cameras", "image_topic", "info_topic", "optical_frame", "export_frame")


class Rig:
    def __init__(self, d, path):
        missing = [k for k in REQUIRED if k not in d]
        if missing:
            raise ValueError(f"{path}: missing {', '.join(missing)}")
        self.path = path
        self.base_frame = d["base_frame"]
        self.ref_camera = d["ref_camera"]
        self.odom_topic = d["odom_topic"]
        self.sync_tol = float(d.get("sync_tol", 0.0))
        self.cameras = list(d["cameras"])
        self.masks = d.get("masks") or ""
        self.nominal_focal = float(d.get("nominal_focal", 727.0))
        self.export_axes = d.get("export_axes", "optical")
        if self.export_axes not in ("optical", "link"):
            raise ValueError(f"{path}: export_axes must be optical or link, not {self.export_axes}")
        self._t = {k: d[k] for k in ("image_topic", "info_topic", "optical_frame", "export_frame")}
        if len(set(self.cameras)) != len(self.cameras):
            raise ValueError(f"{path}: camera names repeat")
        if self.ref_camera not in self.cameras:
            raise ValueError(f"{path}: ref_camera {self.ref_camera} is not in cameras")
        if self.masks and not os.path.isabs(self.masks):
            self.masks = os.path.normpath(os.path.join(os.path.dirname(path), self.masks))
        self.design_mounts = d.get("design_mounts") or ""  # mounts file of design poses; "" = none
        if self.design_mounts and not os.path.isabs(self.design_mounts):
            self.design_mounts = os.path.normpath(os.path.join(os.path.dirname(path), self.design_mounts))

    def image_topic(self, name):
        return self._t["image_topic"].format(name=name)

    def info_topic(self, name):
        return self._t["info_topic"].format(name=name)

    def optical_frame(self, name):
        return self._t["optical_frame"].format(name=name)

    def export_frame(self, name):
        return self._t["export_frame"].format(name=name)


# optical_from_link: the link frame's x/y/z axes (forward, left, up) in optical coordinates
OPTICAL_FROM_LINK = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def read_mounts(path):
    """A mounts.yaml file (export/mounts.py, design/, a robot's transforms/cameras.yaml) ->
    {name: (parent, child, 4x4 parent_from_child)}."""
    with open(path) as f:
        p = yaml.safe_load(f)["mounts"]["ros__parameters"]
    out = {}
    for name in p["transforms"]:
        m = p[name]
        T = np.eye(4)
        T[:3, :3] = quat_to_mat(m["quat_xyzw"])
        T[:3, 3] = m["xyz"]
        out[name] = (m["parent"], m["child"], T)
    return out


def design_base_from_optical(rig):
    """{camera: 4x4 base_frame <- optical} from rig.design_mounts (empty without one). The mounts' child
    frames are the rig's export_frame with its export_axes."""
    if not rig.design_mounts:
        return {}
    by_child = {child: (parent, T) for parent, child, T in read_mounts(rig.design_mounts).values()}
    out = {}
    for cam in rig.cameras:
        parent, T = by_child.get(rig.export_frame(cam), (None, None))
        if T is None:
            continue
        if parent != rig.base_frame:
            raise ValueError(f"{rig.design_mounts}: {cam} is mounted on {parent}, not {rig.base_frame}")
        T = T.copy()
        if rig.export_axes == "link":
            T[:3, :3] = T[:3, :3] @ OPTICAL_FROM_LINK.T
        out[cam] = T
    return out


def load(path=None):
    path = os.path.abspath(path or os.environ.get("FISHEYE_RIG") or DEFAULT)
    with open(path) as f:
        return Rig(yaml.safe_load(f), path)


if __name__ == "__main__":
    rig = load()
    v = getattr(rig, sys.argv[1])
    print(" ".join(v) if isinstance(v, list) else v)
