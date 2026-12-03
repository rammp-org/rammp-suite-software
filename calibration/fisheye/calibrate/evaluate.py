#!/usr/bin/env python3
"""Compare COLMAP calibration results with the dataset's nominal calibration (ground truth in the sim).

Per camera:
  lens px     mean (max) pixel distance between the nominal and estimated fisheye models, over a grid of
              rays within --max-theta of the axis (one number for fx/fy/cx/cy/k1..k4 together)
  f, c        focal length and principal point deltas, px
  rel rot/tr  rotation (deg) / translation (mm) error of cam_from_ref (ref = the rig's reference camera)
  base rot/tr same for base_link <- optical, after the hand-eye scale (height fixed to nominal)

Writes <dataset>/results/report.md and report.png.
  python3 calibrate/evaluate.py --dataset <dataset>
"""
import argparse
import json
import math
import os

import numpy as np


def kb_project(d, fx, fy, cx, cy, k):
    x, y, z = d[:, 0], d[:, 1], d[:, 2]
    r = np.hypot(x, y)
    th = np.arctan2(r, z)
    t2 = th * th
    td = th * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
    s = np.where(r > 1e-12, td / np.maximum(r, 1e-12), 0)
    return np.stack([fx * x * s + cx, fy * y * s + cy], 1)


def kb_unproject(px, fx, fy, cx, cy, k):
    th = np.linspace(0, math.radians(120), 8000)
    t2 = th * th
    td = th * (1 + k[0] * t2 + k[1] * t2 ** 2 + k[2] * t2 ** 3 + k[3] * t2 ** 4)
    mx, my = (px[:, 0] - cx) / fx, (px[:, 1] - cy) / fy
    r = np.hypot(mx, my)
    theta = np.interp(r, td, th)
    s = np.where(r > 1e-12, np.sin(theta) / np.maximum(r, 1e-12), 0)
    return np.stack([mx * s, my * s, np.cos(theta)], 1), theta


def rot_err_deg(Ra, Rb):
    return math.degrees(math.acos(np.clip((np.trace(Ra.T @ Rb) - 1) / 2, -1, 1)))


def evaluate(nom, est, ref, max_theta):
    rows = {}
    Tref = np.array(nom[ref]["base_from_optical"]) if "base_from_optical" in nom.get(ref, {}) else None
    for c, e in sorted(est["cameras"].items()):
        n = nom.get(c, {})
        if "K" not in n:
            continue
        K, D = n["K"], n["D"][:4]
        w, h = n["width"], n["height"]
        g = np.stack(np.meshgrid(np.linspace(0, w - 1, 64), np.linspace(0, h - 1, 40)), -1).reshape(-1, 2)
        d, th = kb_unproject(g, K[0], K[4], K[2], K[5], D)
        ok = th <= math.radians(max_theta)
        p = kb_project(d[ok], e["fx"], e["fy"], e["cx"], e["cy"], e["D"])
        err = np.linalg.norm(p - g[ok], axis=1)
        row = {"lens_mean_px": float(err.mean()), "lens_max_px": float(err.max()),
               "df_px": float(((e["fx"] - K[0]) + (e["fy"] - K[4])) / 2),
               "dc_px": float(math.hypot(e["cx"] - K[2], e["cy"] - K[5])), "images": e.get("images_registered", 0)}
        if Tref is not None and "base_from_optical" in n and "cam_from_ref" in e:
            nom_rel = np.linalg.inv(np.array(n["base_from_optical"])) @ Tref
            er = np.array(e["cam_from_ref"])
            row["rel_rot_deg"] = rot_err_deg(nom_rel[:3, :3], er[:3, :3])
            row["rel_trans_mm"] = 1000 * float(np.linalg.norm(nom_rel[:3, 3] - er[:3, 3]))
        if "base_from_optical" in n and "base_from_optical" in e:
            nb, eb = np.array(n["base_from_optical"]), np.array(e["base_from_optical"])
            row["base_rot_deg"] = rot_err_deg(nb[:3, :3], eb[:3, :3])
            row["base_trans_mm"] = 1000 * float(np.linalg.norm(nb[:3, 3] - eb[:3, 3]))
        rows[c] = row
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset", required=True)
    ap.add_argument("--max-theta", type=float, default=85.0)
    args = ap.parse_args()
    ds = os.path.abspath(args.dataset)
    nom = json.load(open(os.path.join(ds, "nominal", "cameras.json")))["cameras"]
    modes = sorted(m for m in os.listdir(os.path.join(ds, "results")) if os.path.exists(os.path.join(ds, "results", m, "calibration.json")))
    if not modes:
        raise SystemExit("no results/<mode>/calibration.json yet")
    lines = [f"# Calibration report: {os.path.basename(ds)}", "",
             "Nominal = the dataset's camera_info + tf_static (ground truth in the sim). "
             f"Lens error over rays within {args.max_theta:.0f}° of the axis.", ""]
    allrows = {}
    for m in modes:
        est = json.load(open(os.path.join(ds, "results", m, "calibration.json")))
        rows = evaluate(nom, est, est["ref_camera"], args.max_theta)
        allrows[m] = rows
        st = est.get("colmap_stats", {})
        he = est.get("hand_eye", {})
        label = (" (target-based reference, Kalibr)" if m.startswith("kalibr") else
                 " (fully targetless)" if m.startswith("refine") else " (intrinsics fixed at nominal)")
        lines += [f"## Mode `{m}`" + label, "",
                  f"Registered images {est.get('registered')} (stage A {est.get('stage_A_registered')}), "
                  f"reprojection (bundle adjustment cost) {st.get('BA final cost', st.get('Mean reprojection error', '?'))}, "
                  f"mean track length {st.get('Mean track length', '?')}. Hand-eye: "
                  f"{he.get('frames', '?')} frames, scale {he.get('scale_m_per_unit', float('nan')):.4f} m/unit, "
                  f"residual {he.get('rot_residual_deg_rms', float('nan')):.2f}° / "
                  f"{1000 * he.get('trans_residual_m_rms', float('nan')):.0f} mm rms.", "",
                  "| camera | images | lens px mean (max) | Δf px | Δc px | rel rot ° | rel trans mm | base rot ° | base trans mm |",
                  "| --- | --- | --- | --- | --- | --- | --- | --- | --- |"]
        for c, r in rows.items():
            def f(k, fmt):
                return format(r[k], fmt) if k in r else "–"
            lines.append(f"| {c} | {r['images']} | {r['lens_mean_px']:.2f} ({r['lens_max_px']:.2f}) | {r['df_px']:+.2f} | "
                         f"{r['dc_px']:.2f} | {f('rel_rot_deg', '.3f')} | {f('rel_trans_mm', '.1f')} | "
                         f"{f('base_rot_deg', '.3f')} | {f('base_trans_mm', '.1f')} |")
        lines.append("")
    open(os.path.join(ds, "results", "report.md"), "w").write("\n".join(lines))
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        keys = [("lens_mean_px", "lens error, px"), ("rel_rot_deg", "rotation vs ref, °"),
                ("rel_trans_mm", "translation vs ref, mm"), ("base_trans_mm", "translation vs base_link, mm")]
        fig, axs = plt.subplots(1, 4, figsize=(18, 4.2))
        cams = sorted({c for rows in allrows.values() for c in rows})
        for ax, (k, title) in zip(axs, keys):
            for i, m in enumerate(modes):
                vals = [allrows[m].get(c, {}).get(k, np.nan) for c in cams]
                ax.bar(np.arange(len(cams)) + (i - 0.5 * (len(modes) - 1)) * 0.38, vals, 0.38, label=m)
            ax.set_xticks(range(len(cams)))
            pre = os.path.commonprefix(cams) if len(cams) > 1 else ""
            ax.set_xticklabels([c[len(pre):] or c for c in cams], rotation=30, fontsize=8)
            ax.set_title(title, fontsize=10)
            ax.grid(axis="y", alpha=0.3)
        axs[0].legend(fontsize=8)
        fig.suptitle(f"Targetless COLMAP calibration vs nominal: {os.path.basename(ds)}")
        fig.tight_layout()
        fig.savefig(os.path.join(ds, "results", "report.png"), dpi=110)
    except Exception as e:  # plotting is optional
        print("plot skipped:", e)
    print("\n".join(lines))


if __name__ == "__main__":
    main()
