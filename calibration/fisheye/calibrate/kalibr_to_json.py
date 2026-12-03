#!/usr/bin/env python3
"""Kalibr camchain.yaml -> calibration.json in colmap_calib.py's format (for evaluate.py) and per-camera
camera_info YAMLs. Kalibr's pixel convention (centre of the top-left pixel = 0, 0) is ROS's, so intrinsics
are taken as they are; cam_from_ref chains T_cn_cnm1 from cam0 (the reference camera).
  python3 calibrate/kalibr_to_json.py <dataset>/results/kalibr
"""
import json
import os
import sys

import numpy as np
import yaml


def main():
    out = sys.argv[1]
    names = open(os.path.join(out, "cameras.txt")).read().split()
    chain = yaml.safe_load(open(os.path.join(out, "camchain.yaml")))
    res = {"mode": "kalibr", "ref_camera": names[0], "cameras": {}, "colmap_stats": {}, "hand_eye": {}}
    T = np.eye(4)
    os.makedirs(os.path.join(out, "camera_info"), exist_ok=True)
    for i, name in enumerate(names):
        c = chain[f"cam{i}"]
        if i > 0:
            T = np.array(c["T_cn_cnm1"]) @ T
        fx, fy, cx, cy = c["intrinsics"]
        k = list(c["distortion_coeffs"])
        w, h = c["resolution"]
        res["cameras"][name] = {"width": w, "height": h, "fx": fx, "fy": fy, "cx": cx, "cy": cy, "D": k,
                                "cam_from_ref": T.tolist()}
        with open(os.path.join(out, "camera_info", f"{name}.yaml"), "w") as f:
            f.write(f"image_width: {w}\nimage_height: {h}\ncamera_name: {name}\ndistortion_model: equidistant\n"
                    f"camera_matrix: {{rows: 3, cols: 3, data: [{fx}, 0, {cx}, 0, {fy}, {cy}, 0, 0, 1]}}\n"
                    f"distortion_coefficients: {{rows: 1, cols: 4, data: [{', '.join(map(str, k))}]}}\n")
    for line in open(os.path.join(out, "kalibr.log"), errors="replace"):
        if "reprojection error" in line.lower():
            res["colmap_stats"]["Kalibr " + line.split(":")[0].strip()] = line.split(":", 1)[-1].strip()
    json.dump(res, open(os.path.join(out, "calibration.json"), "w"), indent=1)
    print(f"{len(names)} cameras -> {out}/calibration.json")


if __name__ == "__main__":
    main()
