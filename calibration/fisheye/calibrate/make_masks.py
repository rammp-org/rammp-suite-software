#!/usr/bin/env python3
"""Per-camera masks of the robot's own body for COLMAP (white = use, black = ignore).

The footrest, casters, seat frame and arm move with the cameras, so features on them would anchor the
reconstruction to the robot. Robot pixels come from:
  --robot-masks DIR  white-on-black robot masks per camera, DIR/<cam>.png (rig.yaml masks; calibrate.sh passes
                     it). In the sim, render them with the robot shown and hidden; on the chair, make them from
                     its own images once the cameras are mounted.
  --from-images      learned from the recording: pixels that barely change between keyframes. Unreliable:
                     shiny robot parts change with the light while plain ground and the horizon do not.
Without either, only the image corners are masked, and the robot's own body can pull the solution: give
masks for a calibration that is used.

The image corners beyond --max-theta off-axis are always masked (COLMAP's fisheye model only projects
points in front of the camera); the robot mask is dilated by --grow px.

  python3 calibrate/make_masks.py --dataset <dataset>          # writes <dataset>/masks/<cam>.png
"""
import argparse
import glob
import json
import math
import os

import numpy as np
from PIL import Image, ImageFilter

HERE = os.path.dirname(os.path.abspath(__file__))


def theta_mask(width, height, fx, fy, cx, cy, k, max_theta):
    """True where the pixel's ray is within max_theta of the optical axis (KB model inverted)."""
    th = np.linspace(0, math.radians(120), 6000)
    t2 = th * th
    td = th * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
    u, v = np.meshgrid(np.arange(width) + 0.5, np.arange(height) + 0.5)
    r = np.hypot((u - cx) / fx, (v - cy) / fy)
    theta = np.interp(r, td, th, right=np.inf)
    return np.degrees(theta) <= max_theta


def static_mask(paths, thr, scale=4):
    """True where the image barely changes across consecutive keyframes (robot body, empty sky)."""
    prev, acc, n = None, None, 0
    for p in paths:
        im = Image.open(p).convert("L")
        im = np.asarray(im.resize((im.width // scale, im.height // scale), Image.BILINEAR), np.float32)
        if prev is not None:
            d = np.abs(im - prev)
            acc = d if acc is None else acc + d
            n += 1
        prev = im
    mean = acc / max(n, 1)
    return mean < thr, mean


def grow(mask, px):
    if px <= 0:
        return mask
    im = Image.fromarray(mask.astype(np.uint8) * 255).filter(ImageFilter.MaxFilter(2 * (px // 2) + 1))
    return np.asarray(im) > 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True, help="dataset from record_rig.py (images/, nominal/)")
    ap.add_argument("--max-theta", type=float, default=88.0, help="deg off-axis kept")
    ap.add_argument("--grow", type=int, default=12, help="px dilation of the robot mask")
    ap.add_argument("--static-thr", type=float, default=3.0, help="mean 8-bit change below which a pixel is robot")
    ap.add_argument("--max-frames", type=int, default=80, help="keyframes used per camera")
    ap.add_argument("--robot-masks", default="", help="folder of <cam>.png, white = robot")
    ap.add_argument("--from-images", action="store_true", help="learn static pixels from the recording instead")
    args = ap.parse_args()
    nominal = json.load(open(os.path.join(args.dataset, "nominal", "cameras.json")))["cameras"]
    out_dir = os.path.join(args.dataset, "masks")
    os.makedirs(out_dir, exist_ok=True)
    for name in sorted(os.listdir(os.path.join(args.dataset, "images"))):
        info = nominal.get(name, {})
        paths = sorted(glob.glob(os.path.join(args.dataset, "images", name, "*.jpg")))
        if not paths or "K" not in info:
            print(f"{name}: skipped (no images or no camera_info)")
            continue
        width, height = info["width"], info["height"]
        K, D = info["K"], info["D"]
        rm = os.path.join(args.robot_masks, f"{name}.png") if args.robot_masks else ""
        if not args.from_images and rm and os.path.exists(rm):
            robot = np.asarray(Image.open(rm).convert("L").resize((width, height), Image.NEAREST)) > 127
        elif not args.from_images:
            print(f"{name}: WARNING no robot mask{' in ' + args.robot_masks if args.robot_masks else ''}; "
                  "only the image corners are masked")
            robot = np.zeros((height, width), bool)
        else:
            step = max(1, len(paths) // args.max_frames)
            small, _ = static_mask(paths[::step], args.static_thr)
            robot = np.asarray(Image.fromarray(small.astype(np.uint8) * 255).resize((width, height), Image.NEAREST)) > 0
        robot = grow(robot, args.grow)
        keep = ~robot & theta_mask(width, height, K[0], K[4], K[2], K[5], D, args.max_theta)
        Image.fromarray(keep.astype(np.uint8) * 255).save(os.path.join(out_dir, f"{name}.png"))
        print(f"{name}: {100 * keep.mean():.1f}% of the image kept ({100 * robot.mean():.1f}% masked as robot/static)")


if __name__ == "__main__":
    main()
