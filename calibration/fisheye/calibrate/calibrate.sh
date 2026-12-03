#!/usr/bin/env bash
# Step 2: calibrate a dataset recorded by collect/collect.sh (offline; no ROS needed).
#   calibrate/calibrate.sh <dataset dir> [--method da3|kalibr|colmap] [--stride N] [--modes "refine fixed"]
#                                       [-- extra colmap_calib.py options]
# da3 (default, targetless): robot masks -> DA3 rig + trajectory (learned_rig.py) -> COLMAP triangulation +
#   rig bundle adjustment -> metric scale and base_link from odometry (colmap_calib.py --init learned)
# kalibr: AprilGrid recording (collect.sh --target) -> Kalibr in Docker (kalibr_calib.sh)
# colmap: COLMAP mapping from scratch (slow; kept for comparison)
# Writes <dataset>/results/<mode>/calibration.json + camera_info/*.yaml, the mounts for rammp-deployments
# (results/<mode>/cameras.yaml, export/mounts.py) and results/report.md (calibration vs the dataset's nominal
# values: ground truth in the sim, the design on the robot). Cameras, reference camera, frames and masks come
# from rig.yaml ($FISHEYE_RIG to use another).
# Environment: PYTHON (numpy, scipy, Pillow, PyYAML, matplotlib; default python3), DA3_PYTHON (the Python of
# a Depth Anything 3 environment; --method da3), COLMAP on PATH (or /usr/local/bin/colmap), Docker image
# "kalibr" for --method kalibr.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
ds="$(cd "${1:?usage: calibrate.sh <dataset dir> [--method da3|kalibr|colmap] [--stride N] [--modes ...]}" && pwd)"
shift
method=da3 stride=1 modes=refine extra=()
while [ $# -gt 0 ]; do
	case "$1" in
	--method) method="$2"; shift 2 ;;
	--stride) stride="$2"; shift 2 ;;
	--modes) modes="$2"; shift 2 ;;
	--) shift; extra=("$@"); break ;;
	*) echo "unknown option $1" >&2; exit 2 ;;
	esac
done
py="${PYTHON:-python3}"
ref=$("$py" "$here/rig_config.py" ref_camera)
masks=$("$py" "$here/rig_config.py" masks)
if [ "$method" = da3 ] && [ -z "${DA3_PYTHON:-}" ]; then
	echo "set DA3_PYTHON to the python of a Depth Anything 3 environment (see README)" >&2
	exit 2
fi

n=$(find -L "$ds/images" -name '*.jpg' 2>/dev/null | wc -l)
echo "== $ds: $n images"
[ "$n" -gt 60 ] || { echo "too few images to calibrate; record longer"; exit 1; }
[ -f "$ds/nominal/cameras.json" ] || { echo "no nominal/cameras.json (camera_info + tf_static); was the recording stopped with Ctrl+C?"; exit 1; }

if [ "$method" = kalibr ]; then
	"$here/kalibr_calib.sh" "$ds"
else
	echo "== robot masks"
	"$py" "$here/make_masks.py" --dataset "$ds" ${masks:+--robot-masks "$masks"}
	if [ "$method" = da3 ]; then
		echo "== DA3 rig + trajectory"
		"$DA3_PYTHON" "$here/learned_rig.py" --dataset "$ds" --ray-pose --ref "$ref"
		args=(--init learned --stride "$stride" --ref "$ref")
	else
		args=(--mapper incremental --stride "$stride" --ref "$ref")
	fi
	for mode in $modes; do
		echo "== COLMAP ($mode)"
		"$py" "$here/colmap_calib.py" --dataset "$ds" --mode "$mode" "${args[@]}" "${extra[@]}" ||
			echo "COLMAP $mode failed; see $ds/results/$mode/colmap/colmap.log"
	done
fi
echo "== mounts for rammp-deployments"
for res in "$ds"/results/*/calibration.json; do
	[ -f "$res" ] && "$py" "$(dirname "$here")/export/mounts.py" "$res"
done
echo "== report"
"$py" "$here/evaluate.py" --dataset "$ds"
echo "calibration: $ds/results/<mode>/calibration.json   mounts: $ds/results/<mode>/cameras.yaml   report: $ds/results/report.md"
