#!/usr/bin/env python3
"""Targetless calibration of a fisheye rig with COLMAP (headless CLI).

Input: a dataset from record_rig.py (images/<cam>/<stamp_ns>.jpg, frames.csv, nominal/cameras.json) and
masks from make_masks.py. Output in <dataset>/results/<mode>/:
  calibration.json        per camera: OpenCV-fisheye intrinsics (pixel centres at integers, like ROS),
                          cam_from_ref and base_from_optical (metric), plus solve statistics
  camera_info/<cam>.yaml  ROS camera_info (equidistant)
  colmap/                 the database, models and logs

Modes:
  refine  intrinsics start from the datasheet (--focal, default rig.yaml nominal_focal; centred, no
          distortion) and are refined: the
          fully targetless calibration
  fixed   intrinsics held at the nominal camera_info; only the rig is solved (separates intrinsic from
          extrinsic error)

Pipeline:
  1. SIFT per camera folder with its mask, OPENCV_FISHEYE model, one camera per folder.
  2. Matching on an explicit pair list: every pair of images within --window frames of each other in time
     (all cameras), so cross-camera links form even though the capture staggers camera pairs.
  3. Stage A: mapper with each camera independent.
  4. Rig init: cam_from_ref per camera from stage A, interpolating the reference camera's trajectory to
     each image's stamp (staggered pairs never share a frame with the reference camera, which COLMAP's
     own rig_configurator --input_path would need), averaged over all images.
  5. rig_configurator with those poses, then stage B mapper with the rig (sensor_from_rig refined) and a
     final rig bundle adjustment.
  6. Metric scale and base_link: hand-eye between the rig trajectory and odometry (frames.csv). Planar
     driving leaves the rig height unobservable; it is taken from the nominal reference camera.

  python3 calibrate/colmap_calib.py --dataset <dataset> --mode refine
"""
import argparse
import csv
import json
import math
import os
import shutil
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from rig_config import load as load_rig  # noqa: E402

COLMAP = shutil.which("colmap") or "/usr/local/bin/colmap"


# ---------------------------------------------------------------------------- rotations
def q_to_R(q):  # q = (w, x, y, z)
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def R_to_q(R):
    w = math.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2, R[2, 1] - R[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2, R[0, 2] - R[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2, R[1, 0] - R[0, 1])
    q = np.array([w, x, y, z])
    return q / np.linalg.norm(q)


def rotvec(R):
    c = np.clip((np.trace(R) - 1) / 2, -1, 1)
    a = math.acos(c)
    if a < 1e-9:
        return np.zeros(3)
    v = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    return v * (a / (2 * math.sin(a))) if a < math.pi - 1e-6 else v / np.linalg.norm(v) * a


def exp_R(v):
    a = np.linalg.norm(v)
    if a < 1e-12:
        return np.eye(3)
    k = v / a
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * K + (1 - math.cos(a)) * K @ K


def mean_R(Rs):
    U, _, Vt = np.linalg.svd(sum(Rs))
    R = U @ Vt
    if np.linalg.det(R) < 0:
        U[:, -1] *= -1
        R = U @ Vt
    return R


def slerp_R(Ra, Rb, w):
    return Ra @ exp_R(w * rotvec(Ra.T @ Rb))


def T(R, t):
    m = np.eye(4)
    m[:3, :3], m[:3, 3] = R, t
    return m


def inv(Tm):
    return T(Tm[:3, :3].T, -Tm[:3, :3].T @ Tm[:3, 3])


# ---------------------------------------------------------------------------- COLMAP I/O
def run(cmd, log, check=True):
    with open(log, "a") as f:
        f.write("\n$ " + " ".join(cmd) + "\n")
        f.flush()
        t = time.time()
        r = subprocess.run(cmd, stdout=f, stderr=subprocess.STDOUT)
        f.write(f"[exit {r.returncode} after {time.time() - t:.1f} s]\n")
    if check and r.returncode != 0:
        raise RuntimeError(f"{cmd[1]} failed (exit {r.returncode}); see {log}")
    return r.returncode


def read_model(path, log):
    """cameras {id: (model, w, h, params)}, images {id: (name, cam_id, R_cw, t_cw)}, rigs {cam_id: T_cam_from_rig}."""
    txt = path + "_txt"
    os.makedirs(txt, exist_ok=True)
    run([COLMAP, "model_converter", "--input_path", path, "--output_path", txt, "--output_type", "TXT"], log)
    cams, imgs, rigs = {}, {}, {}
    for line in open(os.path.join(txt, "cameras.txt")):
        if line.startswith("#") or not line.strip():
            continue
        p = line.split()
        cams[int(p[0])] = (p[1], int(p[2]), int(p[3]), [float(v) for v in p[4:]])
    lines = [ln for ln in open(os.path.join(txt, "images.txt")) if not ln.startswith("#")]
    for ln in lines[0::2]:
        p = ln.split()
        if len(p) < 10:
            continue
        q = np.array([float(v) for v in p[1:5]])
        imgs[int(p[0])] = (p[9], int(p[8]), q_to_R(q), np.array([float(v) for v in p[5:8]]))
    rp = os.path.join(txt, "rigs.txt")
    if os.path.exists(rp):
        for line in open(rp):
            if line.startswith("#") or not line.strip():
                continue
            p = line.split()
            n, ref_id = int(p[1]), int(p[3])
            rigs[ref_id] = np.eye(4)
            k = 4
            while k < len(p):
                sid, has = int(p[k + 1]), int(p[k + 2])
                if has:
                    vals = [float(v) for v in p[k + 3:k + 10]]
                    rigs[sid] = T(q_to_R(np.array(vals[:4])), np.array(vals[4:7]))
                    k += 10
                else:
                    k += 3
    return cams, imgs, rigs


def mapper(kind, db, images, out, ba_flags, refine, rig, log):
    if kind == "incremental":
        extra = ["--Mapper.ba_refine_sensor_from_rig", "1"] if rig else []
        run([COLMAP, "mapper", "--database_path", db, "--image_path", images, "--output_path", out,
             "--Mapper.multiple_models", "0", *extra, *ba_flags], log)
    else:
        run([COLMAP, "global_mapper", "--database_path", db, "--image_path", images, "--output_path", out,
             "--GlobalMapper.ba_optimize_intrinsics", refine, "--GlobalMapper.ba_optimize_principal_point", "0",
             "--GlobalMapper.ba_optimize_rig_poses", "1" if rig else "0"], log)


def write_known_model(db, cam_from_ref, rig_from_world, ref, out):
    """COLMAP text model (no points) with every frame posed: cameras from the database, the rig from
    cam_from_ref, frames from rig_from_world {stamp: 4x4}. Needs rig_configurator to have run on db.
    Returns the number of posed images."""
    import sqlite3

    def nums(v):
        return " ".join(repr(float(x)) for x in v)
    con = sqlite3.connect(db)
    models = {5: "OPENCV_FISHEYE", 1: "PINHOLE", 4: "OPENCV"}
    cam_by_name, name_of = {}, {}
    for iid, name, cid in con.execute("SELECT image_id, name, camera_id FROM images"):
        cam_by_name[name.split("/")[0]] = cid
        name_of[iid] = (name, cid)
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, "cameras.txt"), "w") as f:
        for cid, m, w, h, blob in con.execute("SELECT camera_id, model, width, height, params FROM cameras"):
            f.write(f"{cid} {models[m]} {w} {h} {nums(np.frombuffer(blob, np.float64))}\n")
    (rig_id,) = con.execute("SELECT rig_id FROM rigs WHERE ref_sensor_id = ?", (cam_by_name[ref],)).fetchone()
    sensors = [(c, cam_by_name[c]) for c in sorted(cam_from_ref) if c != ref and c in cam_by_name]
    with open(os.path.join(out, "rigs.txt"), "w") as f:
        line = f"{rig_id} {len(sensors) + 1} CAMERA {cam_by_name[ref]}"
        for c, cid in sensors:
            m = cam_from_ref[c]
            line += f" CAMERA {cid} 1 {nums(R_to_q(m[:3, :3]))} {nums(m[:3, 3])}"
        f.write(line + "\n")
    data = {}
    for fid, iid in con.execute("SELECT frame_id, data_id FROM frame_data"):
        data.setdefault(fid, []).append(iid)
    n = 0
    with open(os.path.join(out, "frames.txt"), "w") as ff, open(os.path.join(out, "images.txt"), "w") as fi:
        for fid, rid in con.execute("SELECT frame_id, rig_id FROM frames"):
            if rid != rig_id or fid not in data:
                continue
            st = int(name_of[data[fid][0]][0].split("/")[1][:-4])
            P = rig_from_world.get(st)
            if P is None:
                continue
            ids = sorted(data[fid])
            ff.write(f"{fid} {rid} {nums(R_to_q(P[:3, :3]))} {nums(P[:3, 3])} {len(ids)}"
                     + "".join(f" CAMERA {name_of[i][1]} {i}" for i in ids) + "\n")
            for i in ids:
                name, cid = name_of[i]
                C = cam_from_ref.get(name.split("/")[0], np.eye(4)) @ P
                fi.write(f"{i} {nums(R_to_q(C[:3, :3]))} {nums(C[:3, 3])} {cid} {name}\n\n")
                n += 1
    open(os.path.join(out, "points3D.txt"), "w").close()
    con.close()
    return n


def decimate_model(src, dst, max_points, min_track, log, seed=0):
    """Copy of a model keeping at most max_points random points with track length >= min_track (the bundle
    adjustment of a full triangulation takes far longer and does not get better). Returns points kept."""
    import random
    txt = dst + "_txt_in"
    os.makedirs(txt, exist_ok=True)
    run([COLMAP, "model_converter", "--input_path", src, "--output_path", txt, "--output_type", "TXT"], log)
    os.makedirs(dst, exist_ok=True)
    for f in ("cameras.txt", "frames.txt", "rigs.txt"):
        shutil.copy(os.path.join(txt, f), dst)
    pts = [line for line in open(os.path.join(txt, "points3D.txt")) if not line.startswith("#")]
    ok = [line for line in pts if (len(line.split()) - 8) // 2 >= min_track]
    random.Random(seed).shuffle(ok)
    ok = ok[:max_points]
    keep = {line.split(maxsplit=1)[0] for line in ok}
    with open(os.path.join(dst, "points3D.txt"), "w") as f:
        f.writelines(ok)
    with open(os.path.join(txt, "images.txt")) as fi, open(os.path.join(dst, "images.txt"), "w") as fo:
        head = True
        for line in fi:
            if line.startswith("#"):
                continue
            if not head:
                v = line.split()
                for k in range(2, len(v), 3):
                    if v[k] != "-1" and v[k] not in keep:
                        v[k] = "-1"
                line = " ".join(v) + "\n"
            fo.write(line)
            head = not head
    shutil.rmtree(txt)
    return len(keep)


def best_model(sparse_dir):
    best, n = None, -1
    if os.path.exists(os.path.join(sparse_dir, "images.bin")):  # model written straight into the folder
        with open(os.path.join(sparse_dir, "images.bin"), "rb") as fh:
            return sparse_dir, int.from_bytes(fh.read(8), "little")
    for d in sorted(os.listdir(sparse_dir)) if os.path.isdir(sparse_dir) else []:
        p = os.path.join(sparse_dir, d)
        f = os.path.join(p, "images.bin")
        if os.path.exists(f):
            with open(f, "rb") as fh:
                k = int.from_bytes(fh.read(8), "little")
            if k > n:
                best, n = p, k
    return best, n


# ---------------------------------------------------------------------------- pipeline
def colmap_params(fx, fy, cx, cy, k):
    # COLMAP puts pixel centres at +0.5 (origin at the image corner); OpenCV/ROS at integers.
    return ",".join(f"{v:.8g}" for v in (fx, fy, cx + 0.5, cy + 0.5, *k))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--mode", choices=("refine", "fixed"), default="refine")
    ap.add_argument("--rig", help="rig description (default: $FISHEYE_RIG, else calibration/fisheye/rig.yaml)")
    ap.add_argument("--ref", help="reference camera (rig origin; default: rig.yaml ref_camera)")
    ap.add_argument("--focal", type=float, help="refine mode: datasheet focal, px (default: rig.yaml nominal_focal)")
    ap.add_argument("--window", type=int, default=6, help="frames either side whose images are matched")
    ap.add_argument("--min-images", type=int, default=20, help="cameras with fewer images are skipped")
    ap.add_argument("--max-features", type=int, default=8192)
    ap.add_argument("--keep", action="store_true", help="reuse an existing database / matches")
    ap.add_argument("--stride", type=int, default=1, help="use every Nth frame in time")
    ap.add_argument("--refine-principal-point", action="store_true", help="refine mode: also free cx, cy at the end")
    ap.add_argument("--rig-translation", choices=("nominal", "stageA"), default="nominal",
                    help="initial camera-to-rig translations: design/nominal values (default) or stage-A estimates")
    ap.add_argument("--mapper", choices=("global", "incremental"), default="global",
                    help="global (GLOMAP, minutes) or incremental (COLMAP mapper, much slower at this size)")
    ap.add_argument("--init", choices=("stageA", "learned"), default="stageA",
                    help="stageA: COLMAP mapper without the rig, rig from it; learned: rig and frame poses from "
                         "learned_rig.py (results/learned/), then triangulation + rig BA only (no mapper)")
    ap.add_argument("--ba-points", type=int, default=40000, help="--init learned: points kept for the rig BA")
    ap.add_argument("--tag", default="", help="results/<mode><tag>, to keep variants side by side")
    args = ap.parse_args()
    rig = load_rig(args.rig)
    args.ref = args.ref or rig.ref_camera
    args.focal = args.focal or rig.nominal_focal

    ds = os.path.abspath(args.dataset)
    out = os.path.join(ds, "results", args.mode + args.tag)
    wd = os.path.join(out, "colmap")
    if os.path.isdir(wd) and not args.keep:
        shutil.rmtree(wd)
    os.makedirs(wd, exist_ok=True)
    log = os.path.join(wd, "colmap.log")
    db = os.path.join(wd, "database.db")
    images = os.path.join(ds, "images")
    nominal = json.load(open(os.path.join(ds, "nominal", "cameras.json")))["cameras"]
    cams = sorted(c for c in os.listdir(images)
                  if len(os.listdir(os.path.join(images, c))) >= args.min_images)
    if args.ref not in cams:
        sys.exit(f"reference camera {args.ref} has too few images; cameras with data: {cams}")
    print(f"[calib:{args.mode}] cameras: {', '.join(f'{c} ({len(os.listdir(os.path.join(images, c)))})' for c in cams)}")

    # frames.csv -> stamp -> odometry pose; and a time-ordered frame list
    odom, frames = {}, []
    for row in csv.DictReader(open(os.path.join(ds, "frames.csv"))):
        s = int(row["stamp_ns"])
        odom[s] = np.array([float(row[k]) for k in ("x", "y", "z", "qx", "qy", "qz", "qw")])
        frames.append((s, [c for c in row["cameras"].split(";") if c in cams]))
    frames.sort()
    if args.stride > 1:  # every Nth frame in time (staggered recordings: pick N coprime to the group count)
        frames = frames[::args.stride]
    keep_names = {f"{c}/{st_}.jpg" for st_, cs in frames for c in cs}

    t0 = time.time()
    pristine = db + ".matched"  # features + matches, before rig_configurator rewrites the rigs/frames
    if args.keep and os.path.exists(pristine):
        shutil.copyfile(pristine, db)
    else:
        # 1. features, one run per camera (its own mask and camera)
        for c in cams:
            lst = os.path.join(wd, f"list_{c}.txt")
            with open(lst, "w") as f:
                f.writelines(f"{c}/{n}\n" for n in sorted(os.listdir(os.path.join(images, c))) if f"{c}/{n}" in keep_names)
            info = nominal.get(c, {})
            if args.mode == "fixed" and "K" in info:
                K = info["K"]
                params = colmap_params(K[0], K[4], K[2], K[5], info["D"][:4])
            else:
                w, h = info.get("width", 1920), info.get("height", 1200)
                # centred at (w/2, h/2), as the datasheet's 960, 600 at 1920 x 1200 (refine mode keeps it fixed)
                params = colmap_params(args.focal, args.focal, w / 2, h / 2, (0, 0, 0, 0))
            cmd = [COLMAP, "feature_extractor", "--database_path", db, "--image_path", images,
                   "--image_list_path", lst, "--ImageReader.single_camera", "1",
                   "--ImageReader.camera_model", "OPENCV_FISHEYE", "--ImageReader.camera_params", params,
                   "--SiftExtraction.max_num_features", str(args.max_features)]
            mask = os.path.join(ds, "masks", f"{c}.png")
            if os.path.exists(mask):
                cmd += ["--ImageReader.camera_mask_path", mask]
            run(cmd, log)
        # 2. time-window pairs across all cameras
        pairs = set()
        names = [[f"{c}/{s}.jpg" for c in cs] for s, cs in frames]
        for i in range(len(names)):
            for j in range(i, min(len(names), i + args.window + 1)):
                for a in names[i]:
                    for b in names[j]:
                        if a != b:
                            pairs.add(tuple(sorted((a, b))))
        pl = os.path.join(wd, "pairs.txt")
        with open(pl, "w") as f:
            f.writelines(f"{a} {b}\n" for a, b in sorted(pairs))
        # Relative poses (essential matrix through the fisheye model) for the global mapper; also verifies
        # fisheye pairs far better than a fundamental matrix on distorted pixels.
        run([COLMAP, "matches_importer", "--database_path", db, "--match_list_path", pl, "--match_type", "pairs",
             "--TwoViewGeometry.compute_relative_pose", "1"], log)
        shutil.copyfile(db, pristine)
        print(f"[calib:{args.mode}] features + {len(pairs)} matched pairs in {time.time() - t0:.0f} s")

    refine = "1" if args.mode == "refine" else "0"
    ba_flags = ["--Mapper.ba_refine_focal_length", refine, "--Mapper.ba_refine_extra_params", refine,
                "--Mapper.ba_refine_principal_point", "0"]

    # 3. stage A: cameras independent
    if args.init == "stageA":
        sa = os.path.join(wd, "sparse_A")
        os.makedirs(sa, exist_ok=True)
        mapper(args.mapper, db, images, sa, ba_flags, refine, rig=False, log=log)
        model_a, n_a = best_model(sa)
        if model_a is None:
            sys.exit(f"stage A reconstruction failed; see {log}")
        _, imgs_a, _ = read_model(model_a, log)
        print(f"[calib:{args.mode}] stage A: {n_a} images registered ({time.time() - t0:.0f} s)")

        # 4. rig init: cam_from_ref by interpolating the reference camera's poses in time
        by_cam = {}
        for name, cid, R, t in imgs_a.values():
            c, f = name.split("/")
            by_cam.setdefault(c, []).append((int(f[:-4]), T(R, t)))  # cam_from_world
        for c in by_cam:
            by_cam[c].sort(key=lambda x: x[0])
        ref = by_cam.get(args.ref, [])
        if len(ref) < 5:
            sys.exit(f"reference camera {args.ref} barely registered in stage A ({len(ref)} images)")
        ref_t = np.array([s for s, _ in ref])
        cam_from_ref = {args.ref: np.eye(4)}
        for c, lst in by_cam.items():
            if c == args.ref:
                continue
            Rs, ts = [], []
            for s, cw in lst:
                i = int(np.searchsorted(ref_t, s))
                if i == 0 or i >= len(ref_t):
                    continue
                if ref_t[i] - ref_t[i - 1] > 2e9:  # >2 s gap in the reference track
                    continue
                w = (s - ref_t[i - 1]) / (ref_t[i] - ref_t[i - 1])
                wa, wb = inv(ref[i - 1][1]), inv(ref[i][1])  # world_from_ref
                Rw = slerp_R(wa[:3, :3], wb[:3, :3], w)
                tw = wa[:3, 3] + w * (wb[:3, 3] - wa[:3, 3])
                m = cw @ T(Rw, tw)
                Rs.append(m[:3, :3])
                ts.append(m[:3, 3])
            if len(Rs) >= 3:
                cam_from_ref[c] = T(mean_R(Rs), np.median(np.array(ts), axis=0))
        # Translations: staggered pairs are poorly conditioned for them (the rotations above come out within ~1 deg,
        # the translations not), and a bad start makes the rig BA diverge. Start them from the design / nominal
        # mount positions, converted to model units with the scale of a first hand-eye on the reference camera.
        rig_init = {"rotation": "stage A", "translation": "stage A"}
        ref_nom = nominal.get(args.ref, {}).get("base_from_optical")
        if args.rig_translation == "nominal" and ref_nom is not None:
            ref_poses = {s: inv(cw) for s, cw in ref}  # world_from_ref
            he_a = hand_eye(ref_poses, odom, ref_nom)
            s_a = he_a["scale"]
            if s_a > 0 and he_a["summary"].get("trans_residual_m_rms", 1e9) < 0.5:
                for c in list(cam_from_ref):
                    nb = nominal.get(c, {}).get("base_from_optical")
                    if c != args.ref and nb is not None:
                        t_nom = (inv(np.array(nb)) @ np.array(ref_nom))[:3, 3]
                        cam_from_ref[c] = T(cam_from_ref[c][:3, :3], t_nom / s_a)
                rig_init["translation"] = f"nominal (scale {s_a:.4f} m/unit from a first hand-eye)"
            else:
                print(f"[calib:{args.mode}] first hand-eye unusable ({he_a['summary']}); keeping stage-A translations")
    else:  # rig and frame poses from learned_rig.py (metric, DA3 + odometry scale)
        ld = os.path.join(ds, "results", "learned")
        li = json.load(open(os.path.join(ld, "rig_init.json")))
        if li["ref_camera"] != args.ref:
            sys.exit(f"{ld}/rig_init.json is relative to {li['ref_camera']}, not {args.ref}")
        cam_from_ref = {c: np.array(m) for c, m in li["cam_from_ref"].items() if c in cams}
        learned_poses = {int(k): np.array(v) for k, v in json.load(open(os.path.join(ld, "poses.json")))["rig_from_world"].items()}
        rig_init = {"rotation": f"learned ({li['model']})", "translation": "learned (odometry scale)"}
        n_a = 0
    missing = [c for c in cams if c not in cam_from_ref]
    rig_cfg = [{"cameras": [{"image_prefix": f"{args.ref}/", "ref_sensor": True}] + [
        {"image_prefix": f"{c}/", "cam_from_rig_rotation": R_to_q(m[:3, :3]).tolist(),
         "cam_from_rig_translation": m[:3, 3].tolist()}
        for c, m in sorted(cam_from_ref.items()) if c != args.ref]}]
    rc = os.path.join(wd, "rig_config.json")
    json.dump(rig_cfg, open(rc, "w"), indent=1)
    if missing:
        print(f"[calib:{args.mode}] WARNING: no rig init for {missing} (not registered next to {args.ref}); left out")

    # 5. stage B: rig-constrained reconstruction + final bundle adjustment
    sb = os.path.join(wd, "sparse_B")
    os.makedirs(sb, exist_ok=True)
    tri = ["--Mapper.filter_max_reproj_error", "8", "--Mapper.tri_merge_max_reproj_error", "8",
           "--Mapper.tri_complete_max_reproj_error", "8"]  # the starting lens / poses are only approximate
    if args.init == "learned":
        # No mapping: pose every frame from the learned trajectory and triangulate the matches.
        run([COLMAP, "rig_configurator", "--database_path", db, "--rig_config_path", rc], log)
        known = os.path.join(wd, "known")
        n_known = write_known_model(db, cam_from_ref, learned_poses, args.ref, known)
        model_b = os.path.join(sb, "0")
        os.makedirs(model_b, exist_ok=True)
        # (its built-in global adjustment of every point is the slow part; capped, the rig BA below refines)
        run([COLMAP, "point_triangulator", "--database_path", db, "--image_path", images, "--input_path", known,
             "--output_path", model_b, "--clear_points", "1", "--refine_intrinsics", "0", *tri,
             "--Mapper.ba_global_max_num_iterations", "5", "--Mapper.ba_global_max_refinements", "1"], log)
        dec = os.path.join(sb, "dec")
        kept = decimate_model(model_b, dec, args.ba_points, 4, log)
        model_b, n_b = dec, n_known
        print(f"[calib:{args.mode}] triangulated from {n_known} learned-posed images, {kept} points kept for "
              f"the bundle adjustment ({time.time() - t0:.0f} s)")
    elif args.mapper == "incremental":
        run([COLMAP, "rig_configurator", "--database_path", db, "--rig_config_path", rc], log)
        mapper(args.mapper, db, images, sb, ba_flags, refine, rig=True, log=log)
        model_b, n_b = best_model(sb)
    else:
        # Apply the rig to the stage-A model and let bundle adjustment refine it. (global_mapper's own rig
        # path asserts on frames without a pose: rotation_averaging.cc "Frame(frame_id).HasPose()".)
        run([COLMAP, "rig_configurator", "--database_path", db, "--rig_config_path", rc,
             "--input_path", model_a, "--output_path", sb], log)
        model_b, n_b = best_model(sb)
    if model_b is None:
        sys.exit(f"stage B (rig) reconstruction failed; see {log}")
    # Final rig BA in two steps: rig + poses with the lenses held (the rig init only has rough translations;
    # refining everything at once diverged), then the lenses on top. Principal points stay unless asked.
    rigba = os.path.join(wd, "rig_ba")
    final = os.path.join(wd, "final")
    os.makedirs(rigba, exist_ok=True)
    os.makedirs(final, exist_ok=True)
    common = ["--BundleAdjustment.refine_sensor_from_rig", "1", "--BundleAdjustment.max_num_iterations", "200",
              "--BundleAdjustment.use_gpu", "1"]
    run([COLMAP, "bundle_adjuster", "--input_path", model_b, "--output_path", rigba,
         "--BundleAdjustment.refine_focal_length", "0", "--BundleAdjustment.refine_extra_params", "0",
         "--BundleAdjustment.refine_principal_point", "0", *common], log)
    run([COLMAP, "bundle_adjuster", "--input_path", rigba, "--output_path", final,
         "--BundleAdjustment.refine_focal_length", refine, "--BundleAdjustment.refine_extra_params", refine,
         "--BundleAdjustment.refine_principal_point", "1" if args.refine_principal_point and refine == "1" else "0",
         *common], log)
    cams_f, imgs_f, rigs_f = read_model(final, log)
    print(f"[calib:{args.mode}] stage B: {len(imgs_f)} images registered ({time.time() - t0:.0f} s)")

    # camera id -> name, reprojection stats from model_analyzer
    cam_name = {}
    for name, cid, _, _ in imgs_f.values():
        cam_name[cid] = name.split("/")[0]
    ana = subprocess.run([COLMAP, "model_analyzer", "--path", final], capture_output=True, text=True)
    stats = {}
    for line in (ana.stdout + ana.stderr).splitlines():
        msg = line.split("] ", 1)[-1]  # drop the glog prefix (its timestamp has colons too)
        key, _, val = msg.partition(": ")
        if key in ("Registered images", "Registered frames", "Points", "Observations", "Mean track length",
                   "Mean observations per image", "Mean reprojection error"):
            stats[key] = val.strip()
    # The adjustment's own final cost (px): unlike the model mean, not dominated by a few diverged points.
    costs = [line.split(":", 1)[1].strip() for line in open(log) if line.strip().startswith("Final cost")]
    if costs:
        stats["BA final cost"] = costs[-1]

    # 6. scale + base_link by hand-eye against odometry
    ref_id = next(cid for cid, n in cam_name.items() if n == args.ref)
    rig_poses = {}  # stamp -> world_from_rig (colmap units)
    for name, cid, R, t in imgs_f.values():
        s = int(name.split("/")[1][:-4])
        if s in rig_poses or cid not in rigs_f:
            continue
        rig_poses[s] = inv(inv(rigs_f[cid]) @ T(R, t))  # world_from_rig = (rig_from_cam cam_from_world)^-1
    he = hand_eye(rig_poses, odom, nominal.get(args.ref, {}).get("base_from_optical"))

    # results
    res = {"mode": args.mode, "ref_camera": args.ref, "rig_init": rig_init, "colmap_stats": stats,
           "stage_A_registered": n_a, "registered": len(imgs_f), "hand_eye": he["summary"], "cameras": {}}
    os.makedirs(os.path.join(out, "camera_info"), exist_ok=True)
    for cid, (model, w, h, p) in cams_f.items():
        c = cam_name.get(cid)
        if c is None:
            continue
        fx, fy, cx, cy = p[0], p[1], p[2] - 0.5, p[3] - 0.5
        k = p[4:8]
        rec = {"width": w, "height": h, "fx": fx, "fy": fy, "cx": cx, "cy": cy, "D": k,
               "images_registered": sum(1 for v in imgs_f.values() if v[1] == cid)}
        if cid in rigs_f:
            m = rigs_f[cid] @ inv(rigs_f[ref_id])  # cam_from_ref (colmap units)
            rec["cam_from_ref"] = T(m[:3, :3], m[:3, 3] * he["scale"]).tolist()
            if he.get("base_from_rig") is not None:
                rec["base_from_optical"] = (np.array(he["base_from_rig"]) @ inv(T(m[:3, :3], m[:3, 3] * he["scale"]))).tolist()
        res["cameras"][c] = rec
        with open(os.path.join(out, "camera_info", f"{c}.yaml"), "w") as f:
            f.write(f"image_width: {w}\nimage_height: {h}\ncamera_name: {c}\ndistortion_model: equidistant\n"
                    f"camera_matrix: {{rows: 3, cols: 3, data: [{fx}, 0, {cx}, 0, {fy}, {cy}, 0, 0, 1]}}\n"
                    f"distortion_coefficients: {{rows: 1, cols: 4, data: [{', '.join(map(str, k))}]}}\n")
    json.dump(res, open(os.path.join(out, "calibration.json"), "w"), indent=1)
    print(f"[calib:{args.mode}] done in {time.time() - t0:.0f} s: {len(res['cameras'])} cameras, "
          f"reprojection {stats.get('BA final cost', stats.get('Mean reprojection error', '?'))}, scale {he['scale']:.4f} m/unit -> {out}")


def hand_eye(rig_poses, odom, nominal_base_from_ref):
    """Solve s, W (colmap world -> odom) and X = base_from_rig from odom_from_base_i X = W S(world_from_rig_i).

    Rotation-in-place and turns make the lever arm observable; the height of X is not (planar motion) and
    is fixed to the nominal reference camera height when given."""
    common = sorted(set(rig_poses) & set(odom))
    if len(common) < 10:
        return {"scale": 1.0, "base_from_rig": None, "summary": {"error": f"only {len(common)} frames with odometry"}}
    B = []
    for s in common:
        o = odom[s]
        B.append(T(q_to_R(np.array([o[6], o[3], o[4], o[5]])), o[:3]))
    Rr = [rig_poses[s][:3, :3] for s in common]
    cr = np.array([rig_poses[s][:3, 3] for s in common])
    cb = np.array([b[:3, 3] for b in B])
    # Umeyama: odom positions ~ s R cr + t (ignoring the lever arm) -> initial W, s
    mu_r, mu_b = cr.mean(0), cb.mean(0)
    Xr, Xb = cr - mu_r, cb - mu_b
    U, S, Vt = np.linalg.svd(Xb.T @ Xr / len(common))
    D = np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))])
    RW = U @ D @ Vt
    s = float(np.trace(np.diag(S) @ D) / (Xr ** 2).sum(1).mean())
    tW = mu_b - s * RW @ mu_r
    RX = mean_R([b[:3, :3].T @ RW @ r for b, r in zip(B, Rr)])
    tz = float(np.array(nominal_base_from_ref)[2, 3]) if nominal_base_from_ref is not None else 0.0
    tX = np.array([0.0, 0.0, tz])

    def residuals(x):
        RW_, tW_, s_, RX_ = exp_R(x[0:3]) @ RW, x[3:6] + tW, s * math.exp(x[6]), exp_R(x[7:10]) @ RX
        tX_ = np.array([x[10], x[11], tz])
        r = []
        for b, R_r, c in zip(B, Rr, cr):
            r.extend(rotvec((b[:3, :3] @ RX_).T @ RW_ @ R_r))
            r.extend(b[:3, :3] @ tX_ + b[:3, 3] - (s_ * RW_ @ c + tW_))
        return np.array(r)

    x = np.zeros(12)
    try:
        from scipy.optimize import least_squares
        sol = least_squares(residuals, x, loss="huber", f_scale=0.05)
        x = sol.x
    except ImportError:  # Gauss-Newton fallback
        for _ in range(30):
            r0 = residuals(x)
            J = np.array([(residuals(x + e) - r0) / 1e-6 for e in np.eye(12) * 1e-6]).T
            x = x - np.linalg.lstsq(J, r0, rcond=None)[0]
    res = residuals(x).reshape(-1, 6)
    RX_f, s_f = exp_R(x[7:10]) @ RX, s * math.exp(x[6])
    tX_f = np.array([x[10], x[11], tz])
    return {"scale": s_f, "base_from_rig": T(RX_f, tX_f).tolist(),
            "summary": {"frames": len(common), "scale_m_per_unit": s_f,
                        "rot_residual_deg_rms": float(np.degrees(np.sqrt((res[:, :3] ** 2).sum(1).mean()))),
                        "trans_residual_m_rms": float(np.sqrt((res[:, 3:] ** 2).sum(1).mean())),
                        "height_fixed_to_nominal_m": tz}}


if __name__ == "__main__":
    main()
