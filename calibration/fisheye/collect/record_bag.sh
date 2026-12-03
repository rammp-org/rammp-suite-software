#!/usr/bin/env bash
# Record everything the fisheye calibration needs into one ROS 2 bag, on the robot. Ctrl+C to stop.
#
#   collect/record_bag.sh <out dir> [--target] [--duration 300] [--rig <file>]
#
# Records each rig camera's compressed images and camera_info, /tf_static and the odometry topic (all
# from rig.yaml) into <out dir>/<YYYY-MM-DD_HHMMSS>/, as MCAP (BAG_STORAGE=sqlite3 for rosbag2's
# default). A bag keeps every frame, so the dataset can be cut again later with other keyframe settings
# (record_rig.py, below).
#
# Before recording it checks, for 5 s, that every camera is at >= 25 fps, the odometry is flowing (not
# for --target), and the disk holds --duration s of it; it stops on a failure and warns below full
# resolution. After Ctrl+C (or --duration) it prints the bag's message counts.
#
# Before running:
#   - The cameras up at full size: jpeg_scale 1.0, jpeg_quality 90 (sheppy: a profile override or `p`
#     in the TUI; docker/gmsl/run_cameras.sh -p jpeg_scale:=1.0 -p jpeg_quality:=90 outside it).
#   - Nothing else heavy on the Jetson: at full load the cameras fell to ~9 fps (2026-12-03).
#   - The base powered, for a drive: odometry gives the scale and the mounts in base_link.
#
# How to move:
#   drive (default): 3-4 min, <= 0.5 m/s, loops and turns both ways, 2-3 spins in place, close to
#     textured walls, furniture and signs; not open floor.
#   --target (Kalibr, AprilGrid in assets/target/): the board stays still and the chair moves so that every
#     camera, and every neighbouring pair together, sees it near and far and in the image corners.
#
# Then, on the workstation, turn the bag into a dataset and calibrate (README.md):
#   python3 collect/record_rig.py --bag <bag> --out <dataset> [--every 0.5 for --target]   # pip install rosbags
#   calibrate/calibrate.sh <dataset>
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:?usage: record_bag.sh <out dir> [--target] [--duration S] [--rig <file>]}"
shift
check=() duration=0
while [ $# -gt 0 ]; do
	case "$1" in
	--target) check+=(--target) ;;
	--duration) duration=$2; shift ;;
	--rig) export FISHEYE_RIG=$2; shift ;;
	*) echo "unknown option $1" >&2; exit 2 ;;
	esac
	shift
done
set +u  # ROS setup scripts read unset variables
source "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
set -u
[ "${RMW_IMPLEMENTATION:-}" = rmw_cyclonedds_cpp ] && [ -n "${CYCLONEDDS_URI:-}" ] ||
	echo "WARN RMW_IMPLEMENTATION / CYCLONEDDS_URI not set as on the robot's shell: the cameras may be invisible" >&2
storage=${BAG_STORAGE:-mcap}
[ "$storage" != mcap ] || ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1 ||
	{ echo "no rosbag2_storage_mcap: sudo apt install ros-humble-rosbag2-storage-mcap" >&2; exit 1; }

mkdir -p "$out"
# python3 -s: skip ~/.local site-packages (numpy 2 / OpenCV builds there clash with ROS 2 Humble's)
py() { python3 -s "$here/bag_check.py" "$@"; }
py live --out "$out" --duration "$([ "$duration" = 0 ] && echo 300 || echo "$duration")" ${check[@]+"${check[@]}"} ||
	{ echo "== not recording: fix the FAIL lines above" >&2; exit 1; }

mapfile -t topics < <(py topics)
bag="$out/$(date +%F_%H%M%S)"
# --duration: SIGINT after that long, as Ctrl+C would (Humble's `record -d` splits the bag, it doesn't stop).
limit=()
[ "$duration" = 0 ] || limit=(timeout -s INT "$duration")
echo "== recording ${#topics[@]} topics into $bag (Ctrl+C to stop)"
# Ctrl+C goes to the recorder too, which closes the bag; the trap (a handler, not an ignore, so the
# recorder keeps the default) only stops this script from exiting before it checks the bag.
trap ':' INT
${limit[@]+"${limit[@]}"} ros2 bag record -s "$storage" -o "$bag" "${topics[@]}" || true
trap - INT
py bag "$bag" ${check[@]+"${check[@]}"} || { echo "== $bag is missing topics (above)" >&2; exit 1; }
echo "== done: $bag"
