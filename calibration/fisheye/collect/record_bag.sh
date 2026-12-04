#!/usr/bin/env bash
# Record what a calibration needs into one ROS 2 bag, on the robot. Ctrl+C to stop.
#
#   collect/record_bag.sh <out dir> [--target] [--duration S] [--min-fps N] [--only G ...] [--with G ...] [--topic T ...] [--rig F]
#
# Topic groups (collect/bag_check.py has the lists):
#   fisheye  the six GMSL fisheyes: images + camera_info (rig.yaml)
#   arm      /joint_states, /tf, /tf_static, the URDF (/arm/robot_description), end effector, gripper
#   wrist    wrist camera raw colour + camera_info      scene   scene camera JPEG colour + camera_info
#   base     wheel odometry, IMU, wheel joints           depth   wrist + scene depth (only with --with depth)
# Default: fisheye arm wrist scene base, enough to calibrate the fisheyes against each other, against
# the arm base (a target on the gripper, or the wrist camera at known poses), and the wrist and scene
# cameras against them. --only fisheye base: the fisheye drive alone. --topic adds any other topic.
# With full-size fisheyes at jpeg_quality 90 that is ~290 MB/s: ~70 GB for 4 min.
#
# Bag: <out dir>/<YYYY-MM-DD_HHMMSS>/, MCAP (BAG_STORAGE=sqlite3 for rosbag2's default). Before recording
# it listens 5 s and stops on a failure:
#   - a fisheye below 25 fps (--min-fps N to accept less: the cameras are free-running, so at a lower rate
#     their frames are further apart in time; drive slower);
#   - a selected camera or the joint states silent;
#   - odometry silent on a drive (not with --target: parked robot);
#   - too little disk for --duration.
# It warns below full fisheye resolution. After Ctrl+C (or --duration) it prints each topic's count.
#
# Before running:
#   - Reboot the Jetson if it has been up for hours: the GMSL capture slows to ~12 fps over uptime.
#   - Fisheyes at full size: jpeg_scale 1.0, jpeg_quality 90 (sheppy `p`, a profile override, or
#     docker/gmsl/run_cameras.sh -p jpeg_scale:=1.0 -p jpeg_quality:=90).
#
# Recordings:
#   drive (fisheye rig + base mounts): 3-4 min, <= 0.5 m/s, slow turns (~0.2 rad/s) both ways, 2-3 spins,
#     close to textured walls and furniture.
#   arm sweep (--target; fisheyes against the arm base): chair parked; a target on the gripper (an
#     AprilTag, flat), or the wrist camera looking at a board in front of the chair; the arm visits 20-30
#     poses across the fisheyes' views, near and far, and holds each still ~2 s (the cameras are not
#     synchronised with each other or the joint states).
#   board (--target; Kalibr): the board stays still and the chair moves so every camera, and every
#     neighbouring pair together, sees it near and far and in the image corners.
#   One bag can hold an arm sweep then a drive: record without --target, with the base powered.
#
# Then, on the workstation (README.md):
#   python3 collect/record_rig.py --bag <bag> --out <dataset> [--every 0.5 for --target]   # pip install rosbags
#   calibrate/calibrate.sh <dataset>
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
out="${1:?usage: record_bag.sh <out dir> [--target] [--duration S] [--min-fps N] [--only G ...] [--with G ...] [--topic T ...] [--rig F]}"
shift
check=() duration=0 groups=(fisheye arm wrist scene base) extra=()
while [ $# -gt 0 ]; do
	case "$1" in
	--target) check+=(--target); shift ;;
	--duration) duration=$2; shift 2 ;;
	--min-fps) check+=(--min-fps "$2"); shift 2 ;;
	--rig) export FISHEYE_RIG=$2; shift 2 ;;
	--only) groups=(); shift; while [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; do groups+=("$1"); shift; done ;;
	--with) shift; while [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; do groups+=("$1"); shift; done ;;
	--topic) shift; while [ $# -gt 0 ] && [ "${1#--}" = "$1" ]; do extra+=("$1"); shift; done ;;
	*) echo "unknown option $1" >&2; exit 2 ;;
	esac
done
[ ${#groups[@]} -gt 0 ] || { echo "--only needs at least one group" >&2; exit 2; }
check+=(--groups "${groups[@]}")
[ ${#extra[@]} -eq 0 ] || check+=(--topic "${extra[@]}")
set +u  # ROS setup scripts read unset variables
source "${ROS_SETUP:-/opt/ros/${ROS_DISTRO:-humble}/setup.bash}"
set -u
[ "${RMW_IMPLEMENTATION:-}" = rmw_cyclonedds_cpp ] && [ -n "${CYCLONEDDS_URI:-}" ] ||
	echo "WARN RMW_IMPLEMENTATION / CYCLONEDDS_URI not set as on the robot's shell: topics may be invisible" >&2
storage=${BAG_STORAGE:-mcap}
[ "$storage" != mcap ] || ros2 pkg prefix rosbag2_storage_mcap >/dev/null 2>&1 ||
	{ echo "no rosbag2_storage_mcap: sudo apt install ros-humble-rosbag2-storage-mcap" >&2; exit 1; }

mkdir -p "$out"
# python3 -s: skip ~/.local site-packages (numpy 2 / OpenCV builds there clash with ROS 2 Humble's)
py() { python3 -s "$here/bag_check.py" "$@"; }
py live --out "$out" --duration "$([ "$duration" = 0 ] && echo 300 || echo "$duration")" "${check[@]}" ||
	{ echo "== not recording: fix the FAIL lines above" >&2; exit 1; }

mapfile -t topics < <(py topics "${check[@]}")
bag="$out/$(date +%F_%H%M%S)"
# --duration: SIGINT after that long, as Ctrl+C would (Humble's `record -d` splits the bag, it doesn't stop).
# --foreground keeps the recorder in the terminal's foreground: without it, timeout runs it in a background
# process group, where Ctrl+C never reaches it and the kernel stops it (state T) as soon as it touches the
# terminal, so it records nothing and never ends.
limit=()
[ "$duration" = 0 ] || limit=(timeout --foreground -s INT "$duration")
echo "== recording ${#topics[@]} topics into $bag (Ctrl+C to stop)"
# Ctrl+C goes to the recorder too, which closes the bag; the trap (a handler, not an ignore, so the
# recorder keeps the default) only stops this script from exiting before it checks the bag.
trap ':' INT
${limit[@]+"${limit[@]}"} ros2 bag record -s "$storage" -o "$bag" "${topics[@]}" || true
trap - INT
py bag "$bag" "${check[@]}" || { echo "== $bag is missing topics (above)" >&2; exit 1; }
echo "== done: $bag"
