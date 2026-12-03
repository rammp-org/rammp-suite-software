#!/usr/bin/env python3
"""A clean surround (bird's-eye) view from the rig's fisheyes, for looking at rather than for checking a
calibration (bev_view.py shows the seams; this hides what a floor projection cannot show):

  - exposure matched: one gain per camera per frame, solved from where cameras overlap on the floor
    (Brown & Lowe's gain compensation), so seams do not show as brightness steps;
  - the robot drawn from above where no camera sees the floor: the chair's collision boxes (the planner's
    curobo layers: drive base, seat, occupant), at their place in base_link;
  - faded towards the edge, where anything taller than the floor smears into streaks.

  python3 calibrate/bev_render.py --dataset <dataset> --calib <calibration.json | nominal>
      [--chair <rammp-deployments>/<deployment>/config/robots/<robot>] [--bag <bag> --fps 10]
      [--half 3] [--res 0.01] [--out <dir>]

Frames are the dataset's (frames with every camera), or with --bag every image of the bag (frames within
the rig's sync_tol), at --fps, for a smooth video. Writes <out>/bev_<n>.png and bev.mp4 (ffmpeg). Needs
OpenCV, and the rosbags package for --bag.
"""
import argparse
import csv
import json
import os
import shutil
import subprocess
import sys

import cv2
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import bev_view as bv  # noqa: E402
from rig_config import load as load_rig  # noqa: E402

LAYER_COLOURS = {"platform": (62, 62, 66), "seat": (104, 106, 112), "person": (118, 146, 186)}  # BGR


def chair_boxes(robot_dir):
    """[(layer, (x0, y0), (x1, y1), z_top)] in base_link, from the robot's curobo layers (in arm_mount)."""
    mounts = yaml.safe_load(open(os.path.join(robot_dir, "transforms", "world.yaml")))["mounts"]["ros__parameters"]
    am = mounts["arm_mount"]
    if am["parent"] != "base_link" or any(abs(v) > 1e-6 for v in am["quat_xyzw"][:3]):
        raise SystemExit("chair: expected base_link -> arm_mount as a translation")
    off = np.array(am["xyz"])
    out = []
    for layer in ("platform", "seat", "person"):
        path = os.path.join(robot_dir, "curobo", f"layer_mebot_{layer}.yaml")
        if not os.path.exists(path):
            continue
        for o in yaml.safe_load(open(path)).get("obstacles", []):
            p, d = off + np.array(o["position"]), np.array(o["dims"])
            out.append((layer, (p[0] - d[0] / 2, p[1] - d[1] / 2), (p[0] + d[0] / 2, p[1] + d[1] / 2), p[2] + d[2] / 2))
    return out


def draw_chair(img, boxes, half, res):
    """Top-down boxes, lowest first, each shaded by its height; BEV up = +x, right = -y."""
    def px(x, y):
        return int(round((half - y) / res)), int(round((half - x) / res))
    layer = np.zeros_like(img)
    alpha = np.zeros(img.shape[:2], np.float32)
    for name, (x0, y0), (x1, y1), zt in sorted(boxes, key=lambda b: b[3]):
        c = np.array(LAYER_COLOURS[name], float) * (0.75 + 0.35 * min(1.0, max(0.0, zt / 1.2)))
        a, b = px(x1, y1), px(x0, y0)
        cv2.rectangle(layer, a, b, tuple(int(v) for v in np.clip(c, 0, 255)), -1, cv2.LINE_AA)
        cv2.rectangle(layer, a, b, (30, 30, 32), 1, cv2.LINE_AA)
        cv2.rectangle(alpha, a, b, 1.0, -1)
    # a small arrow: forward
    tip, tail = px(max(b[2][0] for b in boxes) + 0.12, 0.0), px(max(b[2][0] for b in boxes) - 0.05, 0.0)
    cv2.arrowedLine(layer, tail, tip, (40, 200, 255), 2, cv2.LINE_AA, tipLength=0.5)
    cv2.arrowedLine(alpha, tail, tip, 1.0, 2, cv2.LINE_AA, tipLength=0.5)
    return layer, alpha


def gains(maps, images, ring):
    """Per-camera gain from floor overlaps: min sum_ij n_ij (g_i m_ij - g_j m_ji)^2 + sigma (g - 1)^2."""
    cams = [c for c in maps if c in images]
    gray = {c: cv2.cvtColor(cv2.remap(images[c], maps[c][0], maps[c][1], cv2.INTER_LINEAR), cv2.COLOR_BGR2GRAY)
            .astype(np.float32) for c in cams}
    n = len(cams)
    A, b = np.zeros((n, n)), np.zeros(n)
    for i in range(n):
        for j in range(i + 1, n):
            ov = (maps[cams[i]][2] > 0.05) & (maps[cams[j]][2] > 0.05) & ring
            k = int(ov.sum())
            if k < 500:
                continue
            mi, mj = float(gray[cams[i]][ov].mean()), float(gray[cams[j]][ov].mean())
            w = k / 1e4
            A[i, i] += w * mi * mi; A[j, j] += w * mj * mj
            A[i, j] -= w * mi * mj; A[j, i] -= w * mi * mj
    sigma = 0.1 * max(1.0, np.trace(A) / max(n, 1))  # prior towards 1 keeps the overall brightness
    A += sigma * np.eye(n)
    b += sigma
    g = np.linalg.solve(A, b)
    return {c: float(np.clip(g[k], 0.5, 2.0)) for k, c in enumerate(cams)}


def footprint(boxes, half, res, pad):
    """1 inside the robot's top-down outline grown by `pad` m: no camera pixels there (they show the robot
    itself, or the floor seen past it at grazing angles)."""
    n = int(round(2 * half / res))
    m = np.zeros((n, n), np.uint8)
    for _, (x0, y0), (x1, y1), _ in boxes:
        a = (int(round((half - y1) / res)), int(round((half - x1) / res)))
        b = (int(round((half - y0) / res)), int(round((half - x0) / res)))
        cv2.rectangle(m, a, b, 255, -1)
    k = max(1, int(round(pad / res)))
    m = cv2.dilate(m, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
    return cv2.GaussianBlur(m.astype(np.float32) / 255.0, (2 * (k // 2) + 1,) * 2, 0)


def render(maps, images, gain, boxes, half, res, fade, sharp, pad, fill=0.3):
    acc, wsum = None, None
    for c, (mx, my, w) in maps.items():
        if c not in images:
            continue
        w = w ** sharp  # sharper blend: each floor cell mostly from the camera that sees it most squarely
        s = cv2.remap(images[c], mx, my, cv2.INTER_LINEAR, borderValue=0).astype(np.float32) * gain.get(c, 1.0)
        acc = s * w[..., None] if acc is None else acc + s * w[..., None]
        wsum = w if wsum is None else wsum + w
    img = acc / np.maximum(wsum, 1e-6)[..., None]
    n = img.shape[0]
    v, u = np.mgrid[0:n, 0:n]
    r = np.hypot(half - (v + 0.5) * res, half - (u + 0.5) * res)
    bg = np.array([38, 36, 34], np.float32)
    # seen: by the cameras' combined weight (soft at the blind spot's edge); faded with distance
    seen = (wsum > 0.05 ** sharp).astype(np.uint8)
    # Small unseen gaps (mask noise, a strip the cameras just miss) are filled from the floor around them,
    # up to `fill` m from it; larger blind areas stay background. Edges are then softened.
    if fill > 0:
        k = max(1, int(round(fill / res)))
        near = cv2.dilate(seen, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * k + 1, 2 * k + 1)))
        gap = ((near > 0) & (seen == 0)).astype(np.uint8)
        if gap.any():
            small = cv2.resize(np.clip(img, 0, 255).astype(np.uint8), None, fx=0.5, fy=0.5, interpolation=cv2.INTER_AREA)
            g2 = cv2.resize(gap, (small.shape[1], small.shape[0]), interpolation=cv2.INTER_NEAREST)
            filled = cv2.resize(cv2.inpaint(small, g2, 6, cv2.INPAINT_TELEA), (n, n), interpolation=cv2.INTER_LINEAR)
            img = np.where(gap[..., None] > 0, filled.astype(np.float32), img)
            seen = np.maximum(seen, gap)
    soft = max(3, int(round(0.06 / res)) | 1)
    seen = cv2.GaussianBlur(seen.astype(np.float32), (soft, soft), 0)
    radial = np.clip((half - r) / (half * (1 - fade)), 0, 1) if fade < 1 else np.ones_like(r)
    keep = 1 - footprint(boxes, half, res, pad) if boxes else 1.0
    a = (seen * radial * keep)[..., None]
    img = img * a + bg * (1 - a)
    if boxes:
        layer, alpha = draw_chair(img, boxes, half, res)
        alpha = cv2.GaussianBlur(alpha, (3, 3), 0)[..., None]
        img = img * (1 - alpha) + layer.astype(np.float32) * alpha
    return np.clip(img, 0, 255).astype(np.uint8)


def frames_from_dataset(ds, cams):
    rows = [r for r in csv.DictReader(open(os.path.join(ds, "frames.csv"))) if len(r["cameras"].split(";")) == len(cams)]
    for r in rows:
        st = r["stamp_ns"]
        yield st, {c: cv2.imread(os.path.join(ds, "images", c, f"{st}.jpg")) for c in cams}


def frames_from_bag(bag, rig, cams, fps, tol):
    """Every `1/fps` s of the bag, one image per camera within `tol` s of the reference camera's. A reference
    frame waits until every camera has an image at or after it, then takes each camera's nearest."""
    from collections import deque
    from pathlib import Path

    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore

    topic = {rig.image_topic(c): c for c in cams}
    buf = {c: deque(maxlen=6) for c in cams}
    pending, last_out = deque(), None
    with AnyReader([Path(bag)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
        conns = [c for c in r.connections if c.topic in topic]
        for c, t, raw in r.messages(connections=conns):
            m = r.deserialize(raw, c.msgtype)
            cam = topic[c.topic]
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            buf[cam].append((st, m.data))
            if cam == rig.ref_camera and (last_out is None or st - last_out >= 1.0 / fps):
                pending.append(st)
                last_out = st
            while pending and all(buf[k] and buf[k][-1][0] >= pending[0] for k in cams):
                t0 = pending.popleft()
                pick = {k: min(buf[k], key=lambda e: abs(e[0] - t0)) for k in cams}
                if all(abs(e[0] - t0) <= tol for e in pick.values()):
                    yield str(int(t0 * 1e9)), {k: cv2.imdecode(np.frombuffer(bytes(e[1]), np.uint8), cv2.IMREAD_COLOR)
                                               for k, e in pick.items()}


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--dataset", required=True, help="dataset (nominal/, masks/; and its frames unless --bag)")
    ap.add_argument("--calib", required=True, help="calibration.json, or 'nominal'")
    ap.add_argument("--chair", help="robot config dir with transforms/world.yaml and curobo/layer_mebot_*.yaml")
    ap.add_argument("--bag", help="render every frame of this bag instead of the dataset's keyframes")
    ap.add_argument("--fps", type=float, default=10.0, help="--bag: frames per second of video")
    ap.add_argument("--half", type=float, default=3.0, help="m from the robot to each edge")
    ap.add_argument("--res", type=float, default=0.01, help="m per pixel")
    ap.add_argument("--floor-z", type=float, default=-0.055, help="floor height in base_link, m")
    ap.add_argument("--max-theta", type=float, default=75.0, help="deg off-axis used per camera")
    ap.add_argument("--fade", type=float, default=0.6, help="fraction of the radius left unfaded")
    ap.add_argument("--sharp", type=float, default=3.0, help="blend weight exponent (1 = bev_view's soft blend)")
    ap.add_argument("--pad", type=float, default=0.12, help="m around the robot outline left to the drawing")
    ap.add_argument("--fill", type=float, default=0.3, help="m: unseen gaps this close to seen floor are inpainted")
    ap.add_argument("--masks", help="folder of <cam>.png robot masks (default: the dataset's masks/)")
    ap.add_argument("--max-frames", type=int, default=0, help="0 = all")
    ap.add_argument("--rig")
    ap.add_argument("--out")
    a = ap.parse_args()

    rig = load_rig(a.rig)
    cams = rig.cameras
    ds = os.path.abspath(a.dataset)
    out = a.out or os.path.join(ds, "results", "bev_clean")
    os.makedirs(out, exist_ok=True)
    nominal = json.load(open(os.path.join(ds, "nominal", "cameras.json")))["cameras"]
    mdir = a.masks or os.path.join(ds, "masks")
    masks = {c: cv2.imread(os.path.join(mdir, f"{c}.png"), cv2.IMREAD_GRAYSCALE)
             for c in cams if os.path.exists(os.path.join(mdir, f"{c}.png"))}
    maps = bv.bev_maps(bv.load_calib(a.calib, nominal), masks, a.half, a.res, a.floor_z, a.max_theta)
    boxes = chair_boxes(a.chair) if a.chair else []
    n = int(round(2 * a.half / a.res))
    v, u = np.mgrid[0:n, 0:n]
    rr = np.hypot(a.half - (v + 0.5) * a.res, a.half - (u + 0.5) * a.res)
    ring = (rr > 0.5) & (rr < 2.5)

    src = frames_from_bag(a.bag, rig, cams, a.fps, max(rig.sync_tol, 0.025)) if a.bag else frames_from_dataset(ds, cams)
    paths, g_prev = [], None
    for k, (st, images) in enumerate(src):
        if a.max_frames and k >= a.max_frames:
            break
        g = gains(maps, images, ring)
        if g_prev:  # smooth over time: no flicker as auto exposure moves
            g = {c: 0.7 * g_prev.get(c, g[c]) + 0.3 * g[c] for c in g}
        g_prev = g
        img = render(maps, images, g, boxes, a.half, a.res, a.fade, a.sharp, a.pad, a.fill)
        p = os.path.join(out, f"bev_{k:04d}.png")
        cv2.imwrite(p, img)
        paths.append(p)
        if k % 20 == 0:
            print(f"frame {k + 1}  gains " + " ".join(f"{c.removeprefix('fisheye_')} {g[c]:.2f}" for c in cams if c in g), flush=True)
    if shutil.which("ffmpeg") and len(paths) > 1:
        rate = a.fps if a.bag else 4
        subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-framerate", f"{rate:g}", "-i", os.path.join(out, "bev_%04d.png"),
                        "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "20",
                        os.path.join(out, "bev.mp4")], check=False)
    print(f"{len(paths)} frames -> {out}" + (" (+ bev.mp4)" if os.path.exists(os.path.join(out, "bev.mp4")) else ""))


if __name__ == "__main__":
    main()
