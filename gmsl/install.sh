#!/usr/bin/env bash
# Install what gmsl/build.sh built. Root; takes effect on the next boot.
#
#   sudo gmsl/install.sh --trial   gmsl/build/dtb/<name>.dtb   # boot it once, then fall back
#   sudo gmsl/install.sh --default gmsl/build/dtb/<name>.dtb   # boot it from now on
#   sudo gmsl/install.sh           gmsl/build/dtb/<name>.dtb   # only add the boot entry
#
# - modules -> /opt/rammp/gmsl (the old ones are kept in /opt/rammp/gmsl.prev), loaded at boot by
#   rammp-gmsl.service. They stay out of /lib/modules on purpose: TechNexion's serdes core exports the
#   same symbol names as the maxim-serdes modules Seeed ships there, and depmod would mix them up.
#   The unit only runs when the booted device tree has a TEVS camera node.
# - the DTB -> /boot/dtb, booted by an extlinux entry named after it (e.g. "tevs-p5"), a copy of the
#   "primary" entry plus FDT. extlinux.conf is backed up first.
# - --trial makes that entry DEFAULT for one boot: early in that boot, before the camera drivers load,
#   gmsl-trial-revert.service puts the previous DEFAULT back. If the camera drivers then hang the
#   machine, a power cycle boots the previous entry. Once the trial works, rerun with --default.
set -euo pipefail
[ "$(id -u)" = 0 ] || { echo "run with sudo" >&2; exit 1; }

mode=add
case "${1:-}" in --trial|--default) mode=${1#--}; shift ;; esac
[ $# = 1 ] && [ -f "$1" ] || { sed -n '2,8p' "$0"; exit 2; }
dtb=$(readlink -f "$1")
here=$(cd "$(dirname "$0")" && pwd)
modules=$here/build/modules
conf=/boot/extlinux/extlinux.conf
label=$(basename "$dtb" .dtb | grep -o 'tevs-p[0-7]*\(-l[0-9]*\)\?$') || { echo "$dtb is not a gmsl/build.sh DTB (…-tevs-pNN.dtb or …-tevs-pNN-lNNN.dtb)" >&2; exit 1; }
mods="max_serdes_all_tn max96712_tn max96717_tn tevs"
krel=$(uname -r)

for m in $mods; do
	[ -f "$modules/$m.ko" ] || { echo "no $modules/$m.ko: run gmsl/build.sh first" >&2; exit 1; }
	[ "$(modinfo -F vermagic "$modules/$m.ko" | cut -d' ' -f1)" = "$krel" ] || { echo "$m.ko is not for $krel" >&2; exit 1; }
done
fdtget "$dtb" /tegra-camera-platform rammp,gmsl-ports >/dev/null || { echo "$dtb has no rammp,gmsl-ports" >&2; exit 1; }
grep -q "^LABEL primary$" "$conf" || { echo "no 'LABEL primary' entry in $conf to copy" >&2; exit 1; }

# --- modules -------------------------------------------------------------------------------------
changed=0
for m in $mods; do cmp -s "$modules/$m.ko" "/opt/rammp/gmsl/$m.ko" || changed=1; done
if [ $changed = 1 ]; then
	if [ -d /opt/rammp/gmsl ]; then
		rm -rf /opt/rammp/gmsl.prev
		cp -a /opt/rammp/gmsl /opt/rammp/gmsl.prev
		echo "modules: previous ones kept in /opt/rammp/gmsl.prev"
	fi
	install -d /opt/rammp/gmsl
	for m in $mods; do install -m 644 "$modules/$m.ko" /opt/rammp/gmsl/; done
	echo "modules: installed in /opt/rammp/gmsl (loaded on the next boot)"
else
	echo "modules: /opt/rammp/gmsl already up to date"
fi
cat >/etc/systemd/system/rammp-gmsl.service <<'UNIT'
[Unit]
Description=TechNexion VLS-GM2 GMSL camera drivers (rammp-suite-software/gmsl)
After=systemd-modules-load.service
ConditionPathExistsGlob=/proc/device-tree/bus@0/i2c@*/tevs@*

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=/sbin/modprobe -a videodev v4l2-fwnode tegra-camera
ExecStart=/bin/sh -c 'cd /opt/rammp/gmsl && for m in max_serdes_all_tn max96712_tn max96717_tn tevs; do grep -q "^$$m " /proc/modules || insmod $$m.ko; done'

[Install]
WantedBy=multi-user.target
UNIT

# --- DTB and boot entry --------------------------------------------------------------------------
install -m 644 "$dtb" /boot/dtb/
fdt=/boot/dtb/$(basename "$dtb")
cp "$conf" "$conf.bak-$(date +%Y%m%d-%H%M%S)"
# drop an older entry of this label, then append a copy of "primary" booting this DTB
awk -v label="$label" -v fdt="$fdt" -v ports="$(fdtget "$dtb" /tegra-camera-platform rammp,gmsl-ports)" '
	/^LABEL / { skip = ($2 == label); inprimary = ($2 == "primary") }
	inprimary { block = block $0 "\n" }
	!skip { out = out $0 "\n" }
	END {
		sub(/\n+$/, "\n", out)
		printf "%s", out
		sub(/^LABEL primary/, "LABEL " label, block)
		sub(/MENU LABEL [^\n]*/, "MENU LABEL primary kernel + TEVS GMSL cameras on ports " ports, block)
		sub(/\n[ \t]*LINUX [^\n]*/, "&\n      FDT " fdt, block)
		sub(/\n+$/, "\n", block)
		printf "\n%s", block
	}' "$conf" >"$conf.new"
grep -q "^LABEL $label$" "$conf.new" && grep -q "FDT $fdt$" "$conf.new" || { echo "failed to write the entry" >&2; rm -f "$conf.new"; exit 1; }
mv "$conf.new" "$conf"
echo "boot entry: $label -> $fdt"

prev=$(sed -n 's/^DEFAULT //p' "$conf")
unit=/etc/systemd/system/gmsl-trial-revert.service
case $mode in
trial)
	[ "$prev" != "$label" ] || { echo "$label is already DEFAULT; nothing to fall back to" >&2; exit 1; }
	cat >"$unit" <<UNIT
[Unit]
Description=Put extlinux DEFAULT back to $prev after one trial boot of $label (rammp-suite-software/gmsl)
DefaultDependencies=no
After=local-fs.target
Before=rammp-gmsl.service sysinit.target

[Service]
Type=oneshot
ExecStart=/bin/systemctl disable gmsl-trial-revert.service
ExecStart=/bin/sed -i 's/^DEFAULT $label\$\$/DEFAULT $prev/' $conf
ExecStart=/bin/sync

[Install]
WantedBy=sysinit.target
UNIT
	systemctl daemon-reload
	systemctl enable rammp-gmsl.service gmsl-trial-revert.service
	sed -i "s/^DEFAULT .*/DEFAULT $label/" "$conf"
	sync
	echo "trial: DEFAULT $label for the next boot only, then back to $prev. Reboot to test: sudo reboot"
	;;
default)
	systemctl disable gmsl-trial-revert.service 2>/dev/null || true
	rm -f "$unit"
	systemctl daemon-reload
	systemctl enable rammp-gmsl.service
	sed -i "s/^DEFAULT .*/DEFAULT $label/" "$conf"
	sync
	echo "default: DEFAULT $label (was $prev)"
	;;
add)
	systemctl daemon-reload
	systemctl enable rammp-gmsl.service
	echo "DEFAULT left at $prev. To try $label: rerun with --trial, or pick it in the boot menu (serial console)"
	;;
esac
grep -n '^DEFAULT' "$conf"
