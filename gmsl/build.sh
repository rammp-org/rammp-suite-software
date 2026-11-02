#!/usr/bin/env bash
# Build the TechNexion VLS-GM2 kernel modules and the J501 device tree. No root needed.
# Run on the Jetson itself (snorlax): it builds against the installed L4T kernel headers and
# merges the overlay onto the DTB this machine boots.
# Seeed's image ships a modified tegra-camera (new struct members in camera_common.h,
# tegra-v4l2-camera.h, mc_common.h), so the modules build against Seeed's headers and against
# symbol versions read from the installed modules, not NVIDIA's packaged ones.
#   gmsl/build.sh            -> gmsl/build/{*.ko, *.dtbo, *.dtb}
set -euo pipefail

TN_REPO=https://github.com/TechNexion-Vision/tn-jetson-camera-driver.git
TN_COMMIT=70761b362acb36b0a7d788befa83654baaf27074   # tn_l4t-r36.4.ga_kernel-5.15, supports L4T 36.4.4
SEEED_REPO=https://github.com/Seeed-Studio/Linux_for_Tegra.git
SEEED_COMMIT=def3d7ff8fbb34cea0b6b43c89a7aae1872651ef   # branch r36.4.4, the BSP this image was built from
MODULES="maxim-gmsl/max_serdes_all_tn.ko maxim-gmsl/max96712_tn.ko maxim-gmsl/max96717_tn.ko tevs/tevs.ko"

here=$(cd "$(dirname "$0")" && pwd)
out=$here/build
kdir=/usr/src/linux-headers-$(uname -r)-ubuntu22.04_aarch64/3rdparty/canonical/linux-jammy/kernel-source
oot=/usr/src/nvidia/nvidia-oot
base_dtb=$(ls /boot/dtb/kernel_tegra234-*.dtb | grep -v vls-gm2)
mkdir -p "$out"

# Seeed's modified nvidia-oot headers (the repo only carries the files Seeed changed)
seeed=$out/seeed-l4t
if [ ! -d "$seeed" ]; then
    git clone -q --filter=blob:none --no-checkout "$SEEED_REPO" "$seeed"
    git -C "$seeed" checkout -q "$SEEED_COMMIT" -- source/nvidia-oot/include
fi

# Symbol versions of the OOT modules actually installed. Skip media/i2c: Seeed's maxim-serdes
# drivers there export the same max_* names as TechNexion's serdes core built here.
for k in $(find /lib/modules/"$(uname -r)"/updates -name '*.ko' -not -path '*/media/i2c/*'); do
    nm "$k" | awk -v m="${k%.ko}" '$3 ~ /^__crc_/ {
        sub("__crc_", "", $3); printf "0x%s\t%s\t%s\tEXPORT_SYMBOL_GPL\t\n", substr($1, 9), $3, m }'
done >"$out/installed.symvers"

# Kernel modules
src=$out/tn-jetson-camera-driver
[ -d "$src" ] || git clone -q "$TN_REPO" "$src"
git -C "$src" fetch -q origin "$TN_COMMIT" 2>/dev/null || true
git -C "$src" checkout -q "$TN_COMMIT"
make -C "$kdir" M="$src" clean >/dev/null 2>&1
make -C "$kdir" M="$src" KBUILD_EXTRA_SYMBOLS="$out/installed.symvers" \
    "ccflags-y=-I$seeed/source/nvidia-oot/include -I$oot/include" CONFIG_MEDIA_SUPPORT=y \
    modules -j"$(nproc)" >"$out/modules.log" 2>&1 \
    || { tail -20 "$out/modules.log"; exit 1; }
for m in $MODULES; do cp "$src/$m" "$out/"; done

# Overlay, and the boot DTB with it applied
name=tegra234-j501-robo-vls-gm2-overlay
cpp -nostdinc -undef -x assembler-with-cpp -P "$here/$name.dts" >"$out/$name.pp.dts"
dtc -q -@ -I dts -O dtb -o "$out/$name.dtbo" "$out/$name.pp.dts"
fdtoverlay -i "$base_dtb" -o "$out/$(basename "$base_dtb" .dtb)-vls-gm2.dtb" "$out/$name.dtbo"

ls -1 "$out"/*.ko "$out"/*.dtbo "$out"/*.dtb
