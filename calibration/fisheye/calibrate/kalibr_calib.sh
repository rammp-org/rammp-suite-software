#!/usr/bin/env bash
# Target-based reference calibration with Kalibr (Docker image "kalibr", built from ethz-asl/kalibr
# Dockerfile_ros1_20_04; see README) on a recording of an AprilGrid (collect.sh --target):
#   calibrate/kalibr_calib.sh <dataset> [target yaml]
# Writes <dataset>/results/kalibr/{camchain.yaml, report, calibration.json}; evaluate.py scores it with the
# other methods. Cameras: rig.yaml's, pinhole-equi (= OpenCV fisheye / ROS equidistant), ref_camera first
# (Kalibr's cam0, the reference).
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"
root="$(cd "$here/.." && pwd)"
ds="$(cd "${1:?dataset}" && pwd)"
target="${2:-$root/assets/target/aprilgrid.yaml}"
out="$ds/results/kalibr"
mkdir -p "$out/data"
cp "$target" "$out/target.yaml"

py="${PYTHON:-python3}"
ref=$("$py" "$here/rig_config.py" ref_camera)
f0=$("$py" "$here/rig_config.py" nominal_focal)
cams=()
for c in $ref $("$py" "$here/rig_config.py" cameras); do
	if [ -d "$ds/images/$c" ] && [[ " ${cams[*]} " != *" $c "* ]]; then cams+=("$c"); fi
done
topics=() models=()
for i in "${!cams[@]}"; do
	ln -sfn "../../../images/${cams[$i]}" "$out/data/cam$i"
	topics+=("/cam$i/image_raw")
	models+=(pinhole-equi)
done
printf '%s\n' "${cams[@]}" >"$out/cameras.txt"

# Kalibr's automatic focal guess fails on 190 deg fisheyes; it then reads one from stdin per camera: the
# datasheet focal length ($CALIB_F0, px; default rig.yaml nominal_focal)
kalibr() {
	yes "${CALIB_F0:-$f0}" | docker run -i --rm -u "$(id -u):$(id -g)" -e HOME=/tmp -e MPLBACKEND=Agg \
		-e KALIBR_MANUAL_FOCAL_LENGTH_INIT=1 -v "$ds:/data" --entrypoint bash kalibr \
		-c "source /catkin_ws/devel/setup.bash && cd /data/results/kalibr && $*"
}
echo "== bag (${#cams[@]} cameras)"
kalibr "rosrun kalibr kalibr_bagcreater --folder data --output-bag rig.bag" >"$out/bag.log" 2>&1
echo "== kalibr_calibrate_cameras (slow: tens of minutes)"
kalibr "rosrun kalibr kalibr_calibrate_cameras --bag rig.bag --target target.yaml --models ${models[*]} \
	--topics ${topics[*]} --dont-show-report" >"$out/kalibr.log" 2>&1 || { tail -20 "$out/kalibr.log"; exit 1; }
cp "$out"/rig-camchain.yaml "$out/camchain.yaml"
"$py" "$here/kalibr_to_json.py" "$out"
echo "kalibr: $out/calibration.json"
