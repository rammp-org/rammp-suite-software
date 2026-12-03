#!/usr/bin/env bash
# Stream every TEVS camera at once and report each one's frame rate. Run as your user; only a temp dir.
#
#   gmsl/stress.sh            # 120 s at 30 fps, 1920x1200 UYVY
#   gmsl/stress.sh 60 15      # 60 s at 15 fps
#
# Per camera it prints the frames captured, the time taken and the average fps (which includes the
# ~0.4 s a stream takes to start), and the lowest and highest of v4l2-ctl's once-a-second readings.
# With tegrastats on the machine it also logs CPU, GPU, memory and temperatures every 10 s.
# Snorlax, 2026-12-02, six cameras, 120 s at 30 fps: every reading 29.97-29.98 fps, CPU under 10%.
set -euo pipefail
SECS=${1:-120}
FPS=${2:-30}
N=$((SECS * FPS))

# A TEVS node with fewer than 4 modes panics the kernel on stream start (gmsl/fix_dts.py explains why).
for t in /proc/device-tree/bus@0/i2c@*/tevs@*; do
	[ -e "$t" ] || continue
	[ "$(ls -d "$t"/mode* 2>/dev/null | wc -l)" -ge 4 ] || { echo "refusing: $t has fewer than 4 modes; would panic" >&2; exit 1; }
done

videos=()
for d in /sys/class/video4linux/video*; do
	case "$(cat "$d/name")" in *tevs*) videos+=("$(basename "$d")") ;; esac
done
[ ${#videos[@]} -gt 0 ] || { echo "no TEVS video nodes" >&2; exit 1; }
busy=$(fuser /dev/video* 2>/dev/null || true)
[ -z "$busy" ] || { echo "a video device is in use (pids:$busy); stop it first" >&2; exit 1; }

# The VI node does not forward the frame rate: it is set on each sensor's subdev.
for s in /sys/class/video4linux/v4l-subdev*; do
	case "$(cat "$s/name")" in
	tevs*) v4l2-ctl -d "/dev/$(basename "$s")" --set-subdev-fps "pad=0,fps=$FPS" >/dev/null 2>&1 \
		|| echo "could not set $FPS fps on $(cat "$s/name")" >&2 ;;
	esac
done

out=$(mktemp -d)
trap 'kill ${ts:-} 2>/dev/null || true; rm -rf "$out"' EXIT
if command -v tegrastats >/dev/null; then
	tegrastats --interval 10000 | sed -u 's/^/  [tegrastats] /' &
	ts=$!
fi
echo "${#videos[@]} cameras, ${SECS} s at $FPS fps, 1920x1200 UYVY, all at once"
pids=()
for v in "${videos[@]}"; do
	(
		s=$(date +%s.%N)
		v4l2-ctl -d "/dev/$v" --set-fmt-video=width=1920,height=1200,pixelformat=UYVY \
			--stream-mmap=4 --stream-count=$N 2>&1 | tr '<' '\n' | grep -E 'fps|rror|fail' >"$out/$v" || true
		e=$(date +%s.%N)
		echo "$s $e" >"$out/$v.time"
	) &
	pids+=($!)
done
wait "${pids[@]}"

printf "\n%-8s %-22s %7s %8s %8s %13s\n" video camera frames seconds "avg fps" "min-max fps"
for v in "${videos[@]}"; do
	read -r s e <"$out/$v.time"
	got=$(grep -cE '[0-9.]+ fps' "$out/$v" || true)
	awk -v v="$v" -v fps="$FPS" -v name="$(cat /sys/class/video4linux/$v/name | sed 's/vi-output, //')" -v n=$N -v s="$s" -v e="$e" '
		/ fps/ { f = $1 + 0; k++; if (k == 1 || f < mn) mn = f; if (f > mx) mx = f }
		/rror|fail/ { err++ }
		END { short = (e - s) < 0.9 * n / fps
		      printf "%-8s %-22s %7d %8.2f %8.2f %6.2f-%-6.2f%s%s\n", v, name, n, e - s, n / (e - s), mn, mx,
		      err ? "  ERRORS" : "", short ? "  STOPPED EARLY (frames not all captured)" : "" }' "$out/$v"
	[ "$got" -gt 0 ] || echo "  $v: no fps readings (did it stream?)"
done
