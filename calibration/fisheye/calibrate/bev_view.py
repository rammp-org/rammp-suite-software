#!/usr/bin/env python3
"""Bird's-eye view (inverse perspective mapping onto the floor) from the rig's fisheye cameras, with a
calibration from the pipeline: each cell of a ground grid around base_link is projected into every camera
(Kannala-Brandt / OpenCV fisheye intrinsics, base_link <- optical extrinsics) and the cameras are blended
by viewing angle, the robot's own pixels masked out. A calibration error shows up as seams: lines and kerbs
that break or double where two cameras meet.

  python3 calibrate/bev_view.py --dataset <recording> --calib <calibration.json> [--compare nominal]
      [--frames 40] [--out <dir>]
Panels: the calibration under test, the comparison (default: nominal = ground truth in the sim) and
|difference|. Writes <out>/bev_<stamp>.png per frame and bev.mp4 (ffmpeg). Needs OpenCV (e.g. the DA3
environment, or ROS 2's python3 -s).
"""
import argparse
import csv
import json
import math
import os
import shutil
import subprocess

import sys

import cv2
import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rig_config import load as load_rig  # noqa: E402


def load_calib(path, nominal):
    """{cam: (fx, fy, cx, cy, D[4], base_from_optical 4x4)} from a calibration.json or 'nominal'."""
    out = {}
    if path == "nominal":
        for c, n in nominal.items():
            K = n["K"]
            out[c] = (K[0], K[4], K[2], K[5], np.array(n["D"][:4]), np.array(n["base_from_optical"]))
        return out
    d = json.load(open(path))["cameras"]
    for c, e in d.items():
        if "base_from_optical" in e:
            out[c] = (e["fx"], e["fy"], e["cx"], e["cy"], np.array(e["D"][:4]), np.array(e["base_from_optical"]))
    return out


def perturb(calib, deg, mm, seed=0):
    """Calibration with a random mounting error of deg (rotation) and mm (translation) per camera."""
    rng = np.random.default_rng(seed)
    out = {}
    for c, (fx, fy, cx, cy, D, B) in calib.items():
        ax = rng.normal(size=3)
        ax *= math.radians(deg) / np.linalg.norm(ax)
        R, _ = cv2.Rodrigues(ax)
        t = rng.normal(size=3)
        t *= mm / 1000 / np.linalg.norm(t)
        P = np.eye(4)
        P[:3, :3], P[:3, 3] = R, t
        out[c] = (fx, fy, cx, cy, D, B @ P)
    return out


def bev_maps(calib, masks, half, res, floor_z, max_theta):
    """Per camera: (map_x, map_y, weight) over the grid; BEV up = +x (forward), right = -y."""
    n = int(round(2 * half / res))
    v, u = np.mgrid[0:n, 0:n]
    x = half - (v + 0.5) * res
    y = half - (u + 0.5) * res
    P = np.stack([x, y, np.full_like(x, floor_z), np.ones_like(x)], -1).reshape(-1, 4)
    maps = {}
    for c, (fx, fy, cx, cy, D, B) in calib.items():
        q = (np.linalg.inv(B) @ P.T).T[:, :3]
        r = np.hypot(q[:, 0], q[:, 1])
        th = np.arctan2(r, q[:, 2])
        t2 = th * th
        td = th * (1 + D[0] * t2 + D[1] * t2 ** 2 + D[2] * t2 ** 3 + D[3] * t2 ** 4)
        s = td / np.maximum(r, 1e-12)
        mx = (fx * q[:, 0] * s + cx).reshape(n, n).astype(np.float32)
        my = (fy * q[:, 1] * s + cy).reshape(n, n).astype(np.float32)
        w = (np.cos(np.minimum(th, math.pi / 2)) ** 2).reshape(n, n)
        w[(th.reshape(n, n) > math.radians(max_theta))] = 0
        m = masks.get(c)
        if m is not None:  # robot pixels (and out-of-image) get no weight
            w *= cv2.remap(m, mx, my, cv2.INTER_NEAREST, borderValue=0) / 255.0
        maps[c] = (mx, my, w.astype(np.float32))
    return maps


def render(maps, images):
    acc, wsum = None, None
    for c, (mx, my, w) in maps.items():
        if c not in images:
            continue
        s = cv2.remap(images[c], mx, my, cv2.INTER_LINEAR, borderValue=0).astype(np.float32)
        acc = s * w[..., None] if acc is None else acc + s * w[..., None]
        wsum = w if wsum is None else wsum + w
    out = acc / np.maximum(wsum, 1e-6)[..., None]
    out[wsum < 1e-3] = 40  # no camera sees it (robot footprint)
    return np.clip(out, 0, 255).astype(np.uint8)


def label(img, text):
    img = img.copy()
    cv2.rectangle(img, (0, 0), (img.shape[1], 34), (0, 0, 0), -1)
    cv2.putText(img, text, (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)
    return img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--calib", required=True, help="calibration.json, or 'nominal'")
    ap.add_argument("--name", default="calibrated", help="label of --calib")
    ap.add_argument("--compare", default="nominal", help="second calibration (default nominal = ground truth)")
    ap.add_argument("--compare-name", default="ground truth")
    ap.add_argument("--perturbed", type=float, nargs=2, metavar=("DEG", "MM"), default=(1.0, 10.0),
                    help="also show the comparison with this random mounting error (0 0 = off)")
    ap.add_argument("--half", type=float, default=5.0, help="m from the robot to each BEV edge")
    ap.add_argument("--res", type=float, default=0.01, help="m per BEV pixel")
    ap.add_argument("--floor-z", type=float, default=-0.055, help="floor height in base_link, m")
    ap.add_argument("--max-theta", type=float, default=88.0)
    ap.add_argument("--frames", type=int, default=40, help="frames with every camera, spread over the drive")
    ap.add_argument("--out")
    ap.add_argument("--rig", help="rig description (default: $FISHEYE_RIG, else calibration/fisheye/rig.yaml)")
    a = ap.parse_args()
    CAMS = load_rig(a.rig).cameras

    ds = os.path.abspath(a.dataset)
    out = a.out or os.path.join(ds, "results", "bev")
    os.makedirs(out, exist_ok=True)
    nominal = json.load(open(os.path.join(ds, "nominal", "cameras.json")))["cameras"]
    masks = {}
    for c in CAMS:
        p = os.path.join(ds, "masks", f"{c}.png")
        if os.path.exists(p):
            masks[c] = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
    calibs = [(a.name, load_calib(a.calib, nominal)), (a.compare_name, load_calib(a.compare, nominal))]
    if a.perturbed[0] > 0 or a.perturbed[1] > 0:
        calibs.append((f"{a.compare_name} + {a.perturbed[0]:g} deg / {a.perturbed[1]:g} mm mount error",
                       perturb(calibs[1][1], *a.perturbed)))
    maps = [(n, bev_maps(c, masks, a.half, a.res, a.floor_z, a.max_theta)) for n, c in calibs]

    rows = [r for r in csv.DictReader(open(os.path.join(ds, "frames.csv"))) if len(r["cameras"].split(";")) == len(CAMS)]
    pick = [rows[i] for i in np.linspace(0, len(rows) - 1, min(a.frames, len(rows))).astype(int)]
    paths = []
    for k, r in enumerate(pick):
        st = r["stamp_ns"]
        images = {c: cv2.imread(os.path.join(ds, "images", c, f"{st}.jpg")) for c in CAMS}
        views = [render(m, images) for _, m in maps]
        diff = cv2.applyColorMap(np.clip(4 * cv2.absdiff(cv2.cvtColor(views[0], cv2.COLOR_BGR2GRAY),
                                                         cv2.cvtColor(views[1], cv2.COLOR_BGR2GRAY)), 0, 255)
                                 .astype(np.uint8), cv2.COLORMAP_INFERNO)
        panels = [label(views[0], calibs[0][0]), label(views[1], calibs[1][0]),
                  label(diff, f"|{calibs[0][0]} - {calibs[1][0]}| x4")]
        if len(views) > 2:
            panels.append(label(views[2], calibs[2][0]))
        top = np.hstack(panels[:2])
        bottom = np.hstack(panels[2:4]) if len(panels) == 4 else np.hstack([panels[2], np.zeros_like(panels[2])])
        frame = np.vstack([top, bottom])
        frame = cv2.resize(frame, (frame.shape[1] // 2 * 2 // 2, frame.shape[0] // 2 * 2 // 2), interpolation=cv2.INTER_AREA)
        p = os.path.join(out, f"bev_{k:03d}.png")
        cv2.imwrite(p, frame)
        paths.append(p)
        print(f"frame {k + 1}/{len(pick)}  {st}", end="\r", flush=True)
    print()
    if shutil.which("ffmpeg") and len(paths) > 1:
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", "4", "-i", os.path.join(out, "bev_%03d.png"),
                        "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20", os.path.join(out, "bev.mp4")], check=False)
    print(f"{len(paths)} BEV frames -> {out}" + (" (+ bev.mp4)" if os.path.exists(os.path.join(out, "bev.mp4")) else ""))


if __name__ == "__main__":
    main()
