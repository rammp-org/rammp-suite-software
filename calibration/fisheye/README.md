# Fisheye rig calibration

Targetless calibration of a rig of fisheye cameras (today: six TechNexion S191 on the chair):
intrinsics (OpenCV fisheye = ROS `equidistant`), camera-to-camera poses and each camera's mount in
`base_link`. It runs the same on the robot and in the RAMMS sim. The result is the chair's camera mounts
file for `rammp-deployments`.

Two steps:

1. **Collect** (`collect/`, on the robot or next to the sim): ROS 2 topics → a dataset folder.
2. **Calibrate** (`calibrate/`, offline on a GPU workstation): dataset folder → calibration, report, and
   the mounts file.

```bash
# 1. record while you drive; Ctrl+C to stop
collect/collect.sh ~/calib/lab_01
# 2. calibrate the recording
DA3_PYTHON=<python of a Depth Anything 3 env> calibrate/calibrate.sh ~/calib/lab_01
#    -> results/refine/calibration.json, camera_info/*.yaml, cameras.yaml (mounts), results/report.md
# 3. install the mounts
cp ~/calib/lab_01/results/refine/cameras.yaml \
   <rammp-deployments>/<deployment>/config/robots/<robot>/transforms/cameras.yaml
```

## The rig: `rig.yaml`

Every script reads `rig.yaml`. To use another file, pass `--rig <file>` or set `FISHEYE_RIG=<file>`. It
holds:

- the camera names;
- each camera's image and `camera_info` topic and optical frame (`{name}` is the camera's name);
- the reference camera, odometry topic and base frame;
- the frame each mount is exported to (`export_frame`, `export_axes`);
- the robot masks folder;
- the datasheet focal length.

`rig.yaml` is the chair's six GMSL cameras as the `gmsl` camera image publishes them:
`fisheye_<front|side|rear>_<left|right>` (left and right seen sitting in the chair; ports in
`gmsl/README.md`), images on `/<name>/image_raw/compressed`, frames `<name>_optical_frame`, exported as
`base_link → <name>` (link axes: the driver publishes `<name> → <name>_optical_frame` itself).
`odom_topic` (`/base/odom`) and `sync_tol` (half a frame at 30 fps) still need checking on the robot,
and `masks` once they exist.

`rig_sim.yaml` is the RAMMS sim's rig (`/mebot/cam/<name>/...`, odometry `/mebot/odom/ground_truth`): pass
`--rig rig_sim.yaml` or set `FISHEYE_RIG` to use it.

## 1. Collect

`collect/collect.sh <dataset> [--target] [record_rig.py options]` runs `collect/record_rig.py` (ROS 2
Humble, `python3 -s`). It subscribes to each camera's compressed images and `camera_info`, `/tf_static`
(the nominal `base_frame ← optical_frame` mounts: design values on the robot, ground truth in the sim)
and `odom_topic`, all from `rig.yaml`.

Options:

- `--cameras ...`: record only some of the rig's cameras.
- `--sync-tol 0.002`: images within this many seconds form one frame, for hardware-synced cameras whose
  stamps differ slightly.
- `--min-move 0.3` / `--min-turn 10`: the keyframe rule (m / deg of motion since the last kept frame).
- `--target`: keep a frame every 0.5 s instead, for Kalibr with the chair moving in front of a fixed
  AprilGrid.
- `--odom`, `--duration`.

The recorder warns while a camera has sent no images.

```
<dataset>/images/<cam>/<stamp_ns>.jpg   identical names across a frame's cameras
<dataset>/frames.csv                    stamp, cameras, odometry pose
<dataset>/nominal/cameras.json          camera_info + tf_static as recorded (written on Ctrl+C)
```

**How to drive** (targetless):

- 3–4 min, slowly (≤ 0.5 m/s).
- Loops and turns both ways, plus 2–3 spins in place.
- Stay close to textured walls, cars and signs.

Turns make the camera-to-base offset observable. An open plaza with only sky and asphalt gives few
features.

## 2. Calibrate

`calibrate/calibrate.sh <dataset> [--method da3|kalibr|colmap] [--stride N] [--modes "refine fixed"] [-- ...]`

| Step | Script | Environment |
| --- | --- | --- |
| Robot masks | `make_masks.py`: `rig.yaml` masks (white = robot), plus the image corners beyond 88° | `python3` with numpy, Pillow |
| Rig + trajectory start | `learned_rig.py`: Depth Anything 3 on 3 pinhole views per fisheye, scale from odometry | `DA3_PYTHON` (~23 GB GPU) |
| Bundle adjustment | `colmap_calib.py --init learned`: SIFT + matches, triangulation from the DA3 poses, two-step rig BA (poses, then lens), hand-eye against odometry | `python3` with numpy, scipy; COLMAP 3.14 CLI |
| Mounts | `export/mounts.py`: `calibration.json` → `cameras.yaml` | `python3` with numpy, PyYAML |
| Report | `evaluate.py`: calibration vs `nominal/` | `python3` with matplotlib |

- `--method kalibr`: a target-based reference with Kalibr (`kalibr_calib.sh`, Docker image `kalibr` built
  from [ethz-asl/kalibr](https://github.com/ethz-asl/kalibr) `Dockerfile_ros1_20_04`). It uses the target in
  `assets/target/`: a 6 × 6 AprilGrid, 13 cm tags, 0.3 spacing. Print `aprilgrid.pdf` at 100 %.
- `--method colmap`: COLMAP mapping from scratch, without DA3. Slow; kept for comparison.
- `--modes fixed`: hold the intrinsics at `nominal/` and solve only the extrinsics.
- **Planar driving cannot observe the rig height.** It is fixed to the reference camera's nominal height.
  On the robot, measure that lens centre's height above the floor and put it in the design `tf_static`.

**Outputs** per mode in `results/<mode>/`:

- `calibration.json`: fx fy cx cy, k1..k4, `cam_from_ref`, `base_from_optical`.
- `camera_info/<cam>.yaml`.
- `cameras.yaml`: the mounts.
- `colmap/`: the database, models and log.

`results/report.md` lists, per camera:

- the lens error (px), Δf and Δc;
- the rotation and translation errors relative to the reference camera and in `base_link`.

In the sim the nominal values are ground truth. On the robot the deltas are the as-built deviation from the
design.

**Check:** `calibrate/bev_view.py --dataset <dataset> --calib <calibration.json>` renders a bird's-eye view
of the floor from all cameras into `results/bev/`. Lines and kerbs must run straight across camera seams.

## Export: the mounts for rammp-deployments

`export/mounts.py <calibration.json> [--out cameras.yaml]` writes one transform per camera, from
`base_frame` to `export_frame`. The format is the one `static_tf` publishes from
`<deployment>/config/robots/<robot>/transforms/`, and the file replaces the robot's `cameras.yaml`
unchanged:

```yaml
mounts:
  ros__parameters:
    transforms: [fisheye_front_left, ...]
    fisheye_front_left: {parent: base_link, child: fisheye_front_left, xyz: [...], quat_xyzw: [...]}
```

Pick the child frame to match the camera driver:

- If the driver publishes the image frames itself below a root frame, attach that root. For example, the
  OAK image roots its tree at `<camera>`.
- If nothing else publishes the camera's frames, attach the optical frame directly.
- `export_axes: link` gives the child REP-103 body axes (x forward, y left, z up) instead of optical axes.

The header comment records the dataset, solve statistics and that the mounts were solved, not hand-measured.

## Results in the sim (RAMMS, ground truth known)

Marble/World Labs Telford scene, a 1 min drive (92 frames), DA3 + BA:

| Quantity | Error |
| --- | --- |
| Lens | 0.16–0.45 px mean |
| Camera to camera | ≤ 0.09° / 2 mm |
| Camera to `base_link` | ≤ 0.08° / 5 mm |

The sim has advantages the robot won't: perfect odometry, the exact lens model, and no image noise.
`test/data/sim_telford_01.json` is that result, used by the tests.

## Not done yet

- **Camera bringup:** the GMSL driver image comes on its own branch. `rig.yaml` then gets the real names.
- **Robot masks for the chair:** no masks ship here, because the sim's show the sim robot. Until the
  cameras are mounted and masks are made from their images, `make_masks.py` masks only the image corners
  and warns. The chair's own body can pull the solution, so don't use a calibration solved without masks.
- **Odometry:** metric scale and the base mounts come from odometry. On the chair, point `odom_topic` at
  the wheel odometry.

## Tests

```bash
python3 -m pytest calibration/fisheye/test   # rig config, mounts export, lens model; no ROS, GPU or COLMAP
```
