#!/usr/bin/env bash
# Build the GMSL camera drivers and a device tree for the given ports, on the robot, as a normal user.
#
#   gmsl/build.sh 5          # one camera, on port 5
#   gmsl/build.sh 4 5        # two
#
# Ports are GMSL links, 0-7 = 4 * deserializer + link (see gmsl/overlay.py). Writes only under
# gmsl/build/:
#   build/src/        TechNexion driver and Seeed's camera headers, at the pinned revisions below
#   build/modules/    max_serdes_all_tn, max96712_tn, max96717_tn, tevs (.ko), for this kernel
#   build/dtb/        tevs-p<ports>.dts/.dtbo and the merged DTB to boot
# Then install with: sudo gmsl/install.sh --trial gmsl/build/dtb/<printed name>.dtb
set -euo pipefail

TN_REPO=${TN_REPO:-https://github.com/TechNexion-Vision/tn-jetson-camera-driver.git}
TN_REV=${TN_REV:-70761b362acb36b0a7d788befa83654baaf27074}       # tn_l4t-r36.4.ga_kernel-5.15, 2026-09-10
SEEED_REPO=${SEEED_REPO:-https://github.com/Seeed-Studio/Linux_for_Tegra.git}
SEEED_REV=${SEEED_REV:-def3d7ff8fbb34cea0b6b43c89a7aae1872651ef} # r36.4.4: the camera headers Seeed's image is built with
KREL=${KREL:-$(uname -r)}
BASE_DTB=${BASE_DTB:-/boot/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo.dtb}  # Seeed's stock DTB
# Camera MIPI clock (Hz; the TEVS ISP sends 2x this per lane). 280 MHz is what has run on snorlax: enough
# for 1920x1200 UYVY at 30 fps, not 60 (4 x 560 Mb/s < 60 fps' 2.2 Gb/s plus blanking). 400 MHz is
# TechNexion's AGX Orin value and the driver's default; untested here, and four such cameras on one
# deserializer at 60 fps would come close to its 4 x 2.5 Gb/s CSI output.
TEVS_LINK_FREQ=${TEVS_LINK_FREQ:-280000000}

here=$(cd "$(dirname "$0")" && pwd)
build=$here/build
[ $# -ge 1 ] || { sed -n '2,13p' "$0"; exit 2; }
[ "$(id -u)" != 0 ] || { echo "run as your user, not root (install.sh is the root part)" >&2; exit 1; }
for t in git make gcc dtc fdtoverlay fdtget readelf python3; do
	command -v $t >/dev/null || { echo "missing $t (apt install device-tree-compiler build-essential git)" >&2; exit 1; }
done
# Kernel build tree. On Seeed's image /lib/modules/<release>/build is a dangling link to their CI machine;
# the headers package (nvidia-l4t-kernel-headers) puts the tree here.
KDIR=${KDIR:-/usr/src/linux-headers-$KREL-ubuntu22.04_aarch64/3rdparty/canonical/linux-jammy/kernel-source}
[ -f "$KDIR/Makefile" ] || KDIR=/lib/modules/$KREL/build
[ -f "$KDIR/Makefile" ] || { echo "no kernel build tree for $KREL: install nvidia-l4t-kernel-headers, or set KDIR=" >&2; exit 1; }
[ -f "$BASE_DTB" ] || { echo "no base DTB $BASE_DTB (set BASE_DTB=)" >&2; exit 1; }

ports=$(python3 -c 'import sys; sys.path.insert(0, sys.argv[1]); import overlay; print(" ".join(map(str, overlay.parse_ports(sys.argv[2:]))))' "$here" "$@")
name=tevs-p$(echo $ports | tr -d ' ')
[ "$TEVS_LINK_FREQ" = 280000000 ] || name=$name-l$((TEVS_LINK_FREQ / 1000000))
mkdir -p "$build"/{src,modules,dtb}

# --- sources, at pinned revisions ---------------------------------------------------------------
fetch() {  # fetch <dir> <repo> <rev> [sparse path]
	local dir=$1 repo=$2 rev=$3 sparse=${4:-}
	if [ ! -d "$dir/.git" ]; then
		echo "== clone $repo"
		if [ -n "$sparse" ]; then
			git clone -q --filter=blob:none --no-checkout "$repo" "$dir"
			git -C "$dir" sparse-checkout set "$sparse"
		else
			git clone -q --no-checkout "$repo" "$dir"
		fi
	fi
	if [ "$(git -C "$dir" rev-parse HEAD 2>/dev/null)" != "$rev" ]; then
		git -C "$dir" cat-file -e "$rev^{commit}" 2>/dev/null || git -C "$dir" fetch -q origin
		git -C "$dir" checkout -q --detach "$rev"
	fi
}
fetch "$build/src/tn-jetson-camera-driver" "$TN_REPO" "$TN_REV"
fetch "$build/src/seeed-l4t" "$SEEED_REPO" "$SEEED_REV" source/nvidia-oot/include

# --- kernel modules (rebuilt when the kernel or a source revision changes) ------------------------
mods="max_serdes_all_tn max96712_tn max96717_tn tevs"
stamp="$KREL $TN_REV $SEEED_REV"
if [ "$(cat "$build/modules/STAMP" 2>/dev/null)" != "$stamp" ]; then
	echo "== modules for $KREL"
	src=$build/src/tn-jetson-camera-driver
	git -C "$src" clean -qfdx   # stale objects from another kernel
	python3 "$here/symvers.py" "/lib/modules/$KREL/updates" >"$build/modules/installed.symvers"
	make -C "$KDIR" M="$src" -j"$(nproc)" modules \
		KBUILD_EXTRA_SYMBOLS="$build/modules/installed.symvers" \
		KCFLAGS="-I$build/src/seeed-l4t/source/nvidia-oot/include -I/usr/src/nvidia/nvidia-oot/include" \
		>"$build/modules/build.log" 2>&1 || { tail -30 "$build/modules/build.log"; echo "module build failed: $build/modules/build.log" >&2; exit 1; }
	# a symbol modpost cannot resolve means the module will not load; better to fail here
	if grep -E "^(WARNING|ERROR): modpost" "$build/modules/build.log"; then
		echo "modpost problems above: $build/modules/build.log" >&2; exit 1
	fi
	for m in $mods; do
		cp "$(find "$src" -name "$m.ko" | head -1)" "$build/modules/"
	done
	echo "$stamp" >"$build/modules/STAMP"
fi
for m in $mods; do
	[ "$(modinfo -F vermagic "$build/modules/$m.ko" | cut -d' ' -f1)" = "$KREL" ] || { echo "$m.ko is not for $KREL" >&2; exit 1; }
done
echo "modules: $build/modules/{${mods// /,}}.ko"

# --- device tree ---------------------------------------------------------------------------------
rev=$(git -C "$here" rev-parse --short HEAD 2>/dev/null || echo nogit)
git -C "$here" diff --quiet HEAD -- . 2>/dev/null || rev="$rev+dirty"
tag="$rev $(date +%Y-%m-%dT%H:%M)"
out=$build/dtb/$name
python3 "$here/overlay.py" $ports --tag "$tag" --tevs-link-freq "$TEVS_LINK_FREQ" >"$out.dts"
dtc -@ -q -I dts -O dtb -o "$out.dtbo" "$out.dts"
dtb=$build/dtb/$(basename "${BASE_DTB%.dtb}")-$name.dtb
fdtoverlay -i "$BASE_DTB" -o "$dtb" "$out.dtbo"

# the merged tree must have exactly these cameras
got=$(fdtget -t s "$dtb" /tegra-camera-platform rammp,gmsl-ports)
[ "$got" = "$ports" ] || { echo "merged DTB has ports '$got', expected '$ports'" >&2; exit 1; }
n=$(fdtget "$dtb" /tegra-capture-vi num-channels)
[ "$n" = "$(echo $ports | wc -w)" ] || { echo "merged DTB has $n VI channels" >&2; exit 1; }

echo "DTB ($tag): $dtb"
echo
echo "next, as root:  sudo $here/install.sh --trial $dtb"
