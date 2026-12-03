#!/usr/bin/env bash
# Step 1: record a calibration dataset from the fisheye cameras over ROS 2. Ctrl+C to stop.
#   collect/collect.sh <dataset dir> [--target] [record_rig.py options]
# Drive (targetless, default): frames are kept every 0.3 m / 10 deg of odometry motion. Drive 3-4 min,
#   slowly, loops and turns both ways, a few spins in place, past textured surfaces.
# --target (Kalibr): frames are kept every 0.5 s (--every); the AprilGrid stays put and the chair moves
#   in front of it until every camera, and every neighbouring pair together, has seen it near and far,
#   in the image corners too.
# Inputs, all named in rig.yaml (--rig <file> or $FISHEYE_RIG to use another): each camera's compressed
# images and camera_info, /tf_static (base_frame <- optical_frame: the nominal mounts) and odom_topic.
# Hardware-synced cameras whose stamps differ slightly: sync_tol in rig.yaml, or --sync-tol 0.002.
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:?usage: collect.sh <dataset dir> [--target] [record_rig.py options]}"
shift
extra=()
for a in "$@"; do
	if [ "$a" = --target ]; then extra+=(--every "${CALIB_EVERY:-0.5}"); else extra+=("$a"); fi
done
mkdir -p "$out"
echo "== recording into $out (Ctrl+C to stop)"
set +u  # ROS setup scripts read unset variables
source "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
set -u
# python3 -s: skip ~/.local site-packages (numpy 2 / OpenCV builds there clash with ROS 2 Humble's)
exec python3 -s "$here/record_rig.py" --out "$out" "${extra[@]}"
