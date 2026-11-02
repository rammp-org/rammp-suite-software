#!/usr/bin/env bash
# Install what gmsl/build.sh built. Needs root; takes effect on the next reboot.
#   sudo gmsl/install.sh
# - modules -> /opt/rammp/gmsl, loaded at boot by rammp-gmsl.service. They stay out of
#   /lib/modules on purpose: TechNexion's serdes core exports the same symbol names as the
#   maxim-serdes modules Seeed ships there, and depmod would mix the two up.
#   The unit only runs when the camera's device-tree node exists, i.e. on the "gmsl" entry.
# - the merged DTB -> /boot/dtb, booted by a new extlinux entry "gmsl". DEFAULT is left alone:
#   pick "gmsl" in the boot menu (needs a monitor or the serial console), so a bad device tree
#   costs one power cycle instead of a headless machine that won't boot.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

build=$(cd "$(dirname "$0")" && pwd)/build
dtb=$(ls "$build"/kernel_tegra234-*-vls-gm2.dtb)
conf=/boot/extlinux/extlinux.conf

install -d /opt/rammp/gmsl
install -m 644 "$build"/{max_serdes_all_tn,max96712_tn,max96717_tn,tevs}.ko /opt/rammp/gmsl/
cat >/etc/systemd/system/rammp-gmsl.service <<'UNIT'
[Unit]
Description=TechNexion VLS-GM2 GMSL camera drivers (rammp-suite-software/gmsl)
After=systemd-modules-load.service
ConditionPathExists=/proc/device-tree/bus@0/i2c@c250000/tevs@4a

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/modprobe -a videodev v4l2-fwnode tegra-camera
ExecStart=/bin/sh -c 'cd /opt/rammp/gmsl && for m in max_serdes_all_tn max96712_tn max96717_tn tevs; do grep -q "^$$m " /proc/modules || insmod $$m.ko; done'

[Install]
WantedBy=multi-user.target
UNIT
systemctl daemon-reload
systemctl enable rammp-gmsl.service

install -m 644 "$dtb" /boot/dtb/
if ! grep -q "^LABEL gmsl$" "$conf"; then
    cp "$conf" "$conf.bak-$(date +%Y%m%d-%H%M%S)"
    # Copy the primary entry as "gmsl", booting the merged DTB.
    awk -v fdt="/boot/dtb/$(basename "$dtb")" '
        /^LABEL /      { inprimary = ($2 == "primary") }
        inprimary      { block = block $0 "\n" }
        { print }
        END {
            sub(/^LABEL primary/, "LABEL gmsl", block)
            sub(/MENU LABEL [^\n]*/, "MENU LABEL primary kernel + TechNexion GMSL camera", block)
            sub(/(\n[ \t]*LINUX [^\n]*)/, "&\n      FDT " fdt, block)
            printf "\n%s", block
        }' "$conf" >"$conf.new"
    mv "$conf.new" "$conf"
fi
echo "installed; to test, reboot and pick the 'gmsl' entry in the L4T boot menu"
