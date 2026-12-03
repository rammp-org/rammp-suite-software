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
- the datasheet focal length;
- the design mounts file (`design_mounts`), for cameras `/tf_static` has no mount for.

`rig.yaml` is the chair's six GMSL cameras as the `gmsl` camera image publishes them:
`fisheye_<front|side|rear>_<left|right>` (left and right seen sitting in the chair; ports in
`gmsl/README.md`), images on `/<name>/image_raw/compressed`, frames `<name>_optical_frame`, exported as
`base_link → <name>` (link axes: the driver publishes `<name> → <name>_optical_frame` itself).
`odom_topic` is `/base/odom` (checked on snorlax). `sync_tol` (half a frame at 30 fps) still needs
checking on recorded data, and `masks` once they exist.

**Design mounts (`design/`).** The robot's `transforms/cameras.yaml` has no fisheyes yet, so
`/tf_static` gives no `base_link → fisheye_*` mount. The recorder then takes each camera's from
`design_mounts` and records which in `nominal/cameras.json` (`base_from_optical_source`). The pipeline
needs these as a start: initial camera translations, the ground plane's "up", and the rig height.

| File | Side cameras | The rest (both) |
| --- | --- | --- |
| `design/rail_tail_balanced.yaml` (default) | yaw ±105°, 40° down | fronts (+3.2, ±26.5) cm, yaw 0°, 10° down; rears (−39.3, ±26.5) cm, yaw ±135°, 10° up; sides at (−35, ±31) cm; all lenses at z 41 cm |
| `design/rail_tail_beside.yaml` | yaw ±90°, 30° down | same |

- **Point `design_mounts` at the layout on the chair.** If it's unsure, the calibration tells: the
  report's side-camera rotation error against nominal is ~15° under the wrong one and small under the
  right one.
- **The poses are the RAMMS sim's** (ramms-sim `doc/mebot_camera_mounts_<layout>.{png,md}`), whose
  `base_link` has the floor at z = −5.5 cm. Check that the chair's `base_link` is the same, and measure
  `fisheye_front_left`'s lens height above the floor (46.5 cm by design): it is used as the rig height.
- Same format as the robot's `cameras.yaml`: append the six entries there, and add their names to
  `transforms`, to publish them on `/tf_static`. A recorded `/tf_static` mount beats the design file.
- Regenerate with `export/design_mounts.py <ramms-sim>/doc/mebot_camera_mounts_<layout>.yaml --out
  design/<layout>.yaml`.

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

**On the robot, record a bag instead** and make the dataset on the workstation, which keeps every
frame for later:

```bash
collect/record_bag.sh ~/calib_bags [--target] [--duration 300]   # Ctrl+C to stop
# workstation (pip install rosbags; no ROS needed):
#   python3 collect/record_rig.py --bag <bag dir> --out <dataset> [--every 0.5 for --target]
```

`record_bag.sh` records topic groups as MCAP:

- `fisheye`: the rig's images and `camera_info`;
- `arm`: joint states, TF and the URDF;
- `wrist`: raw colour;
- `scene`: JPEG colour;
- `base`: odometry and IMU;
- `depth`, with `--with depth`.

All but `depth` are on by default, which covers the fisheyes against each other, against the arm base,
and against the wrist and scene cameras. `--only fisheye base` records the fisheye drive alone, `--topic`
adds any other topic, and `--target` marks a parked robot. It first listens for 5 s and won't record if:

- a camera is below 25 fps (free-running cameras pair only within `sync_tol`);
- the odometry is silent on a drive;
- the disk can't hold `--duration`.

It warns below 1920 × 1200: start the cameras with `jpeg_scale 1.0` and `jpeg_quality 90` for
calibration. After Ctrl+C it prints each topic's count from the bag (`collect/bag_check.py`).

**From a bag.** The recorder reads live topics, so play the bag into it:
`collect/collect.sh ~/calib/lab_01 &`, then `ros2 bag play <bag>`, then Ctrl+C the recorder once the
bag has played. Record the bag at full resolution (`jpeg_scale:=1.0`; 15 fps is plenty) with:
`/fisheye_*/image_raw/compressed`, `/fisheye_*/camera_info`, `/base/odom`, `/tf_static` (plus `/tf`,
`/base/imu`).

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

**A clean view to look at:** `calibrate/bev_render.py --dataset <dataset> --calib <calibration.json> --chair
<rammp-deployments>/<deployment>/config/robots/<robot> [--bag <bag> --fps 10]`. It differs from the check view:

- camera exposures are matched from their floor overlaps;
- the chair is drawn from above where the cameras can't see (the planner's curobo layers, placed in
  `base_link`);
- small blind gaps are filled from the floor around them;
- the edge is faded, where upright objects smear.

With `--bag` it renders every frame, as a video.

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

- **Which layout is on the chair**, and the measured lens heights (see Design mounts above).
- **Robot masks for the chair:** no masks ship here, because the sim's show the sim robot. Until the
  cameras are mounted and masks are made from their images, `make_masks.py` masks only the image corners
  and warns. The chair's own body can pull the solution, so don't use a calibration solved without masks.
- **Odometry:** metric scale and the base mounts come from odometry. On the chair, point `odom_topic` at
  the wheel odometry.

## Tests

```bash
python3 -m pytest calibration/fisheye/test   # rig config, mounts export, lens model; no ROS, GPU or COLMAP
```
