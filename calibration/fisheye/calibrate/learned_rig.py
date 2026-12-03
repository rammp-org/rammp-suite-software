#!/usr/bin/env python3
"""Rig calibration from a feed-forward reconstruction model (Depth Anything 3), as a fast alternative to
COLMAP's mapper.

Each fisheye image is resampled through the lens model in nominal/cameras.json (datasheet values on the
robot) into pinhole views (--hfov) yawed by --yaws about the optical frame's vertical, so the 190 deg lens
is used out to its edges and neighbouring cameras share scene. A virtual view's pose maps back to its
camera through the known yaw. DA3 predicts the poses of all views of a chunk of frames in one pass.

  rig         per frame cam_from_ref = cam_from_world ref_from_world^-1 over the frames with every camera,
              rotation-averaged (translation median); metric scale = odometry / DA3 distance per pass
              (DA3's own metric depth came out ~1.75x long on the sim chair's low views)
  trajectory  the rig pose of every frame: overlapping passes, each frame averaged over its cameras through
              the rig, passes chained on shared frames (for colmap_calib.py --init learned)

Writes <dataset>/results/learned/{rig_init.json, poses.json} and prints the error against nominal (ground
truth in the sim). Run with the Python of a Depth Anything 3 environment:
  "$DA3_PYTHON" calibrate/learned_rig.py --dataset <dataset>
"""
import argparse
import csv
import json
import math
import os
import sys
import time

os.environ.setdefault("DA3_LOG_LEVEL", "WARN")  # DA3 prints INFO lines per pass; keep the progress bars readable

import cv2
import numpy as np

from scipy.spatial.transform import Rotation
from tqdm import tqdm

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rig_config import load as load_rig  # noqa: E402


def yaw_R(deg):
    """virtual_from_cam for a view turned by deg about the optical frame's y (down) axis (+ = to the right)."""
    a = math.radians(deg)
    return np.array([[math.cos(a), 0, -math.sin(a)], [0, 1, 0], [math.sin(a), 0, math.cos(a)]])


def tilt_R(deg):
    """virtual_from_cam for a view tilted up by deg about the optical frame's x (right) axis."""
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), math.sin(a)], [0, -math.sin(a), math.cos(a)]])


def view_map(K, D, w, h, hfov, yaw, up=0.0, Rv=None):
    """Fisheye pixel coordinates (map_x, map_y) of a w x h pinhole view, and its virtual_from_cam. The view is
    tilted up by `up` deg first, then turned by `yaw` deg (so for an unrolled camera the yawed views stay
    level with each other); or Rv (virtual_from_cam) given directly."""
    f = (w / 2) / math.tan(math.radians(hfov) / 2)
    u, v = np.meshgrid(np.arange(w) + 0.5 - w / 2, np.arange(h) + 0.5 - h / 2)
    Rv = yaw_R(yaw) @ tilt_R(up) if Rv is None else np.asarray(Rv, float)
    d = np.stack([u / f, v / f, np.ones_like(u)], -1) @ Rv  # rows: Rv^T d_virtual = ray in the camera frame
    th = np.arccos(np.clip(d[..., 2] / np.linalg.norm(d, axis=-1), -1, 1))
    t2 = th * th
    td = th * (1 + D[0] * t2 + D[1] * t2 ** 2 + D[2] * t2 ** 3 + D[3] * t2 ** 4)
    r = np.maximum(np.hypot(d[..., 0], d[..., 1]), 1e-12)
    mx = (K[0] * td * d[..., 0] / r + K[2]).astype(np.float32)
    my = (K[4] * td * d[..., 1] / r + K[5]).astype(np.float32)
    return mx, my, Rv


def rot_err(Ra, Rb):
    return math.degrees(Rotation.from_matrix(Ra @ Rb.T).magnitude())


def mean_pose(Ts):
    """Average of 4x4 world->camera poses: rotation mean, camera-centre mean."""
    R = Rotation.from_matrix(np.array([m[:3, :3] for m in Ts])).mean().as_matrix()
    c = np.mean([-m[:3, :3].T @ m[:3, 3] for m in Ts], axis=0)
    P = np.eye(4)
    P[:3, :3], P[:3, 3] = R, -R @ c
    return P


def centre(P):
    return -P[:3, :3].T @ P[:3, 3]


class Passes:
    def __init__(self, args, ds, nom, cams, odom):
        from depth_anything_3.api import DepthAnything3
        import torch
        self.torch = torch
        self.model = DepthAnything3.from_pretrained(args.model).to("cuda").eval()
        self.a, self.ds, self.odom = args, ds, odom
        w, h = args.size
        self.maps = {(c, y): view_map(nom[c]["K"], nom[c]["D"], w, h, args.hfov, y) for c in cams for y in args.yaws}
        self.scales = []
        # expected "up" in each camera's optical frame from the nominal/design mount, to pick the ground plane
        self.up_nom = {c: np.array(nom[c]["base_from_optical"])[:3, :3].T @ np.array([0, 0, 1.0]) for c in cams
                       if "base_from_optical" in nom[c]}
        self.f_view = (w / 2) / math.tan(math.radians(args.hfov) / 2)
        self.wh = (w, h)
        self.rng = np.random.default_rng(0)

    def ground(self, pts, up0, max_dev=25.0):
        """RANSAC ground plane of camera-frame points (N,3): (unit up normal, camera height) or None."""
        best, bn = None, 0
        cosmax = math.cos(math.radians(max_dev))
        for _ in range(300):
            a, b, c = pts[self.rng.choice(len(pts), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            if n @ up0 < 0:
                n = -n
            if n @ up0 < cosmax:
                continue
            h = -n @ a
            if h <= 0:
                continue
            inl = np.abs(pts @ n + h) < 0.02 * h
            if inl.sum() > bn:
                best, bn = inl, inl.sum()
        if best is None or bn < 200:
            return None
        q = pts[best]
        m = q.mean(0)
        n = np.linalg.eigh((q - m).T @ (q - m))[1][:, 0]  # smallest-variance direction
        if n @ up0 < 0:
            n = -n
        return n, float(-n @ m)

    def run(self, chunk):
        """chunk: [(stamp, [cams])] -> {(i, cam): cam_from_world (metric)}, scale, views."""
        views = [(i, c, y) for i, (st, cs) in enumerate(chunk) for c in cs for y in self.a.yaws]
        cache, imgs = {}, []
        for i, c, y in views:
            key = (chunk[i][0], c)
            if key not in cache:
                cache[key] = cv2.imread(os.path.join(self.ds, "images", c, f"{key[0]}.jpg"))
            mx, my, _ = self.maps[(c, y)]
            imgs.append(cv2.cvtColor(cv2.remap(cache[key], mx, my, cv2.INTER_LINEAR), cv2.COLOR_BGR2RGB))
        with self.torch.no_grad():
            pred = self.model.inference(imgs, process_res=self.a.process_res, use_ray_pose=self.a.ray_pose)
        per = {}
        for k, (i, c, y) in enumerate(views):
            Ev = np.eye(4)
            Ev[:3, :4] = pred.extrinsics[k]  # virtual_from_world (OpenCV)
            Rv4 = np.eye(4)
            Rv4[:3, :3] = self.maps[(c, y)][2]
            per.setdefault((i, c), []).append(Rv4.T @ Ev)  # cam_from_world
        poses = {k: mean_pose(v) for k, v in per.items()}
        # ground plane per (frame, camera) from DA3's depth, in the camera frame (DA3 units)
        grounds = {}
        if self.a.ground:
            D = pred.depth
            Hd, Wd = D.shape[1:]
            fx, fy = self.f_view * Wd / self.wh[0], self.f_view * Hd / self.wh[1]
            uu, vv = np.meshgrid(np.arange(Wd) + 0.5 - Wd / 2, np.arange(Hd) + 0.5 - Hd / 2)
            rays = np.stack([uu / fx, vv / fy, np.ones_like(uu)], -1)
            pts = {}
            for k, (i, c, y) in enumerate(views):
                p = (rays * D[k][..., None]).reshape(-1, 3)[::7] @ self.maps[(c, y)][2]  # virtual -> camera
                pts.setdefault((i, c), []).append(p)
            for key, ps in pts.items():
                if key[1] in self.up_nom:
                    g = self.ground(np.concatenate(ps), self.up_nom[key[1]])
                    if g is not None:
                        grounds[key] = g
        # metric scale: each camera's own track against odometry; turning in place gives no usable distances
        ratios = []
        for c in {c for _, c in poses}:
            idx = sorted(i for i, cc in poses if cc == c)
            for p in range(len(idx)):
                for q in range(p + 1, len(idx)):
                    do = np.linalg.norm(self.odom[chunk[idx[p]][0]] - self.odom[chunk[idx[q]][0]])
                    if do > 0.5:
                        dc = np.linalg.norm(centre(poses[(idx[p], c)]) - centre(poses[(idx[q], c)]))
                        ratios.append(do / max(dc, 1e-9))
        if len(ratios) >= 3:
            scale = float(np.median(ratios))
            self.scales.append(scale)
        else:
            scale = float(np.median(self.scales)) if self.scales else 1.0
        for P in poses.values():
            P[:3, 3] *= scale
        grounds = {k: (n, h * scale) for k, (n, h) in grounds.items()}
        return poses, scale, len(imgs), grounds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--rig", help="rig description (default: $FISHEYE_RIG, else calibration/fisheye/rig.yaml)")
    ap.add_argument("--ref", help="reference camera (default: rig.yaml ref_camera)")
    ap.add_argument("--model", default="depth-anything/DA3NESTED-GIANT-LARGE")
    ap.add_argument("--hfov", type=float, default=90.0, help="pinhole view horizontal FOV, deg (120 confuses DA3)")
    ap.add_argument("--yaws", type=float, nargs="+", default=[-40.0, 0.0, 40.0], help="view yaws per camera, deg")
    ap.add_argument("--size", type=int, nargs=2, default=(640, 400))
    ap.add_argument("--max-views", type=int, default=110, help="views per DA3 pass")
    ap.add_argument("--rig-frames", type=int, default=0, help="frames with every camera used for the rig (0 = all)")
    ap.add_argument("--process-res", type=int, default=504)
    ap.add_argument("--ray-pose", action="store_true", help="DA3's ray-based pose head instead of the camera decoder")
    ap.add_argument("--ground", action="store_true", help="fit the ground plane per camera from DA3's depth")
    ap.add_argument("--no-trajectory", action="store_true", help="rig only; skip the per-frame rig poses")
    ap.add_argument("--traj-overlap", type=int, default=3, help="trajectory: frames shared by consecutive passes")
    args = ap.parse_args()
    args.ref = args.ref or load_rig(args.rig).ref_camera

    ds = os.path.abspath(args.dataset)
    nom = json.load(open(os.path.join(ds, "nominal", "cameras.json")))["cameras"]
    cams = sorted(c for c in os.listdir(os.path.join(ds, "images")) if c in nom and "K" in nom[c])
    rows = list(csv.DictReader(open(os.path.join(ds, "frames.csv"))))
    frames = sorted((int(r["stamp_ns"]), [c for c in r["cameras"].split(";") if c in cams]) for r in rows)
    odom = {int(r["stamp_ns"]): np.array([float(r[k]) for k in ("x", "y", "z")]) for r in rows}
    full = [f for f in frames if len(f[1]) == len(cams)]
    if args.rig_frames:
        full = [full[i] for i in np.linspace(0, len(full) - 1, args.rig_frames).astype(int)]
    nv = len(args.yaws)
    print(f"{len(full)} frames with all {len(cams)} cameras; {nv} views per camera")
    P = Passes(args, ds, nom, cams, odom)
    t0 = time.time()

    # ---- rig: passes over the full frames, in time order (a pass spans a stretch of the drive)
    per_pass = max(2, args.max_views // (len(cams) * nv))
    rel = {c: [] for c in cams}
    ground = {c: [] for c in cams}
    starts = [s0 for s0 in range(0, len(full), per_pass) if len(full[s0:s0 + per_pass]) >= 2]
    bar = tqdm(starts, desc="DA3 rig", unit="pass", dynamic_ncols=True)
    for s0 in bar:
        chunk = full[s0:s0 + per_pass]
        poses, scale, n, gr = P.run(chunk)
        for (i, c), g in gr.items():
            ground[c].append(g)
        for i in range(len(chunk)):
            Eref = poses[(i, args.ref)]
            for c in cams:
                rel[c].append(poses[(i, c)] @ np.linalg.inv(Eref))
        bar.set_postfix(views=n, scale=f"{scale:.3f}")

    B = {c: np.array(nom[c]["base_from_optical"]) for c in cams if "base_from_optical" in nom[c]}
    out = {}
    print(f"\n{'camera':12s} {'rot err':>8s} {'spread':>7s} {'trans err':>10s}   (vs nominal)")
    for c in cams:
        Rm = Rotation.from_matrix(np.array([T[:3, :3] for T in rel[c]])).mean().as_matrix()
        t = np.median(np.array([T[:3, 3] for T in rel[c]]), axis=0)
        Tm = np.eye(4)
        Tm[:3, :3], Tm[:3, 3] = Rm, t
        out[c] = Tm.tolist()
        spread = np.median([rot_err(T[:3, :3], Rm) for T in rel[c]])
        if c in B and args.ref in B:
            g = np.linalg.inv(B[c]) @ B[args.ref]
            print(f"{c:12s} {rot_err(Rm, g[:3, :3]):7.2f}° {spread:6.2f}° {1000 * np.linalg.norm(t - g[:3, 3]):8.0f} mm")
    if args.ground:
        print(f"\n{'camera':12s} {'planes':>6s} {'up err':>7s} {'spread':>7s} {'height':>7s} {'nominal':>8s}")
        for c in cams:
            if not ground[c]:
                print(f"{c:12s} no ground plane")
                continue
            ns = np.array([g[0] for g in ground[c]])
            n = ns.mean(0) / np.linalg.norm(ns.mean(0))
            hs = np.median([g[1] for g in ground[c]])
            sp = np.median(np.degrees(np.arccos(np.clip(ns @ n, -1, 1))))
            up = P.up_nom.get(c)
            err = math.degrees(math.acos(min(1, n @ up))) if up is not None else float("nan")
            hn = B[c][2, 3] if c in B else float("nan")
            print(f"{c:12s} {len(ns):6d} {err:6.2f}° {sp:6.2f}° {hs:6.3f}m {hn:7.3f}m (base_link z)")
    ld = os.path.join(ds, "results", "learned")
    os.makedirs(ld, exist_ok=True)
    json.dump({"ref_camera": args.ref, "model": args.model, "yaws": args.yaws, "hfov": args.hfov, "cam_from_ref": out},
              open(os.path.join(ld, "rig_init.json"), "w"), indent=1)
    if args.no_trajectory:
        return

    # ---- trajectory: every frame, overlapping passes chained on shared frames
    cfr = {c: np.array(m) for c, m in out.items()}
    traj = {}  # stamp -> rig_from_world (m)
    i0 = 0
    bar = tqdm(total=len(frames), desc="DA3 trajectory", unit="frame", dynamic_ncols=True)
    while i0 < len(frames):
        chunk, n = [], 0
        for st, cs in frames[i0:]:
            if chunk and n + len(cs) * nv > args.max_views:
                break
            chunk.append((st, cs))
            n += len(cs) * nv
        poses, scale, n, _ = P.run(chunk)
        local = {}
        for i, (st, cs) in enumerate(chunk):
            est = [np.linalg.inv(cfr[c]) @ poses[(i, c)] for c in cs if (i, c) in poses]  # rig_from_world
            if est:
                local[st] = mean_pose(est)
        shared = [st for st in local if st in traj]
        if traj and not shared:
            tqdm.write(f"trajectory: pass at frame {i0} shares no frame with the previous one; stopping")
            break
        A = np.eye(4)  # local world <- trajectory world, averaged over the shared frames
        if shared:
            As = [np.linalg.inv(local[st]) @ traj[st] for st in shared]
            A[:3, :3] = Rotation.from_matrix(np.array([m[:3, :3] for m in As])).mean().as_matrix()
            A[:3, 3] = np.mean([m[:3, 3] for m in As], axis=0)
        for st, Pl in local.items():
            traj.setdefault(st, Pl @ A)
        bar.set_postfix(views=n, scale=f"{scale:.3f}", posed=len(traj))
        bar.update(len(traj) - bar.n)
        if i0 + len(chunk) >= len(frames):
            break
        i0 += max(1, len(chunk) - args.traj_overlap)
    bar.close()
    json.dump({"rig_from_world": {str(k): v.tolist() for k, v in traj.items()}},
              open(os.path.join(ld, "poses.json"), "w"))
    print(f"wrote {len(traj)} rig poses -> {ld}/poses.json")


if __name__ == "__main__":
    main()
