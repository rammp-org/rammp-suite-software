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

    def image_topic(self, name):
        return self._t["image_topic"].format(name=name)

    def info_topic(self, name):
        return self._t["info_topic"].format(name=name)

    def optical_frame(self, name):
        return self._t["optical_frame"].format(name=name)

    def export_frame(self, name):
        return self._t["export_frame"].format(name=name)


def load(path=None):
    path = os.path.abspath(path or os.environ.get("FISHEYE_RIG") or DEFAULT)
    with open(path) as f:
        return Rig(yaml.safe_load(f), path)


if __name__ == "__main__":
    rig = load()
    v = getattr(rig, sys.argv[1])
    print(" ".join(v) if isinstance(v, list) else v)
