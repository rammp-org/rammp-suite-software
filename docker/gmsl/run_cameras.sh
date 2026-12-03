#!/usr/bin/env bash
# TEST ONLY: start (or stop) the six GMSL fisheye containers on the robot, one per camera, outside
# sheppy, to try an image before it is in a deployment. Deployments run the cameras from their
# sheppy-manifest.yaml (the entry in gmsl.yaml), never from this script.
#
#   ROBOT=<rammp-deployments>/<deployment>/config/robots/current docker/gmsl/run_cameras.sh
#   ROBOT=... docker/gmsl/run_cameras.sh -p fps:=30 -p jpeg_scale:=0.667 -p max_exposure_us:=12000
#   docker/gmsl/run_cameras.sh stop
#
# Extra arguments are passed to every node. Topics: /fisheye_<pos>_<side>/image_raw/compressed, camera_info.
#
# The one place outside a manifest that sets CYCLONEDDS_URI (REVIEW_RULES.md D1): it copies the
# manifest's docker-node setting, the image's config plus the robot's interface file, so the test
# containers join the same DDS graph as the deployment.
set -euo pipefail

# Names: fisheye_<front|side|rear>_<left|right>; left/right as seen sitting in the chair, facing forward.
# Port = GMSL link, 4 * deserializer + link (gmsl/README.md). Snorlax, identified 2026-12-02.
declare -A CAMERA=(
	[1]=fisheye_rear_right
	[2]=fisheye_front_right
	[3]=fisheye_side_right
	[4]=fisheye_rear_left
	[5]=fisheye_front_left
	[6]=fisheye_side_left
)
IMAGE=${IMAGE:-ghcr.io/rammp-org/rammp-suite-software/gmsl:dev}
RENDER_GID=${RENDER_GID:-$(getent group render | cut -d: -f3)}   # NVIDIA's EGL opens /dev/dri/renderD128

stop() { docker rm -f "${CAMERA[@]}" >/dev/null 2>&1 || true; }
if [ "${1:-}" = stop ]; then stop; echo "stopped"; exit 0; fi

ROBOT=${ROBOT:?set ROBOT to <rammp-deployments>/<deployment>/config/robots/current}
[ -f "$ROBOT/cyclonedds.xml" ] || { echo "no $ROBOT/cyclonedds.xml" >&2; exit 1; }

stop
for port in $(printf '%s\n' "${!CAMERA[@]}" | sort -n); do
	name=${CAMERA[$port]}
	docker run -d --name "$name" --runtime nvidia --privileged --network host --ipc host \
		-v /dev:/dev -v "$ROBOT/cyclonedds.xml:/etc/cyclonedds/robot.xml:ro" \
		-u 1000:44 --group-add "$RENDER_GID" \
		-e ROS_DOMAIN_ID=0 -e HOME=/tmp \
		-e CYCLONEDDS_URI=file:///etc/cyclonedds/config.xml,file:///etc/cyclonedds/robot.xml \
		"$IMAGE" --ros-args -r __node:="$name" -p port:="$port" "$@" >/dev/null
	echo "port $port -> $name"
done
sleep 25
for port in $(printf '%s\n' "${!CAMERA[@]}" | sort -n); do
	name=${CAMERA[$port]}
	printf '%-20s %-22s %s\n' "$name" "$(docker ps -a --filter "name=^${name}$" --format '{{.Status}}')" \
		"$(docker logs "$name" 2>&1 | grep -E ' fps$|FATAL|\[rammp\]' | tail -1 | sed 's/.*\]: //')"
done
