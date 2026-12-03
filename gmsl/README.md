# GMSL fisheye cameras

Six TechNexion [VLS-GM2-AR0234-C-S191-IR](https://www.technexion.com/shop/serdes/gmsl/gmsl2/vls/uvls-gm2-ar0234-c-s191-ir/)
cameras (AR0234, 1920 × 1200, TEVS ISP, MAX96717 serializer) on the reComputer Robotics J501 (Jetson AGX
Orin 64 GB, Seeed's L4T R36.4.4 image). The carrier has two MAX96712 deserializers with four GMSL2
links each.

Working on snorlax since 2026-12-02: all six cameras streaming together at 1920 × 1200, 30 fps, for 2
minutes, every once-a-second reading 29.97–29.98 fps, CPU under 10 % (`stress.sh`).

## Ports

A port is one GMSL link: `port = 4 × deserializer + link`.

| Port | 0 | 1 | 2 | 3 | 4 | 5 | 6 | 7 |
|---|---|---|---|---|---|---|---|---|
| Deserializer | 0 | 0 | 0 | 0 | 1 | 1 | 1 | 1 |
| Link | A | B | C | D | A | B | C | D |
| On snorlax | — | camera | camera | camera | camera | camera | camera | — |
| `/dev/video` | | 0 | 1 | 2 | 3 | 4 | 5 | |
| Camera | | `fisheye_rear_right` | `fisheye_front_right` | `fisheye_side_right` | `fisheye_rear_left` | `fisheye_front_left` | `fisheye_side_left` | |

- **Deserializer 0** is on I2C bus 3 (`i2c@3190000`) and feeds CSI port C (`serial_c`, VI stream 2).
- **Deserializer 1** is on I2C bus 7 (`i2c@c250000`) and feeds CSI port G (`serial_g`, VI stream 5).
- **`/dev/videoN` numbers follow probe order,** not ports. They match the table only while the same
  six cameras are plugged in. `check.py` prints the mapping.
- **Each camera is a virtual channel** on its deserializer's 4-lane CSI output: VC = link.
- **Camera names:** `fisheye_<front|side|rear>_<left|right>`, left and right as seen sitting in the chair
  facing forward; the node name sets the topics and frames. Identified on 2026-12-02 by covering one lens at a time.

## Files

| File | Runs as | What it does |
|---|---|---|
| `build.sh <ports>` | user | Builds TechNexion's four modules for the running kernel, and a device tree for those ports: Seeed's stock DTB plus `overlay.py`'s overlay. |
| `install.sh [--trial\|--default] <dtb>` | root | Installs the modules in `/opt/rammp/gmsl` and `rammp-gmsl.service`, which loads them, plus the DTB and an extlinux entry for it. |
| `overlay.py <ports>` | — | The overlay for any subset of the 8 ports, used by `build.sh`. It reproduces the tested tree (see below). |
| `fix_dts.py <dts>` | user | Fixes a decompiled gm8 tree in place: the two fixes below. |
| `check.py [--links] [--grab] [--dmesg]` | user | Read-only, per port: deserializer → serializer → GPIO expander → sensor → `/dev/videoN`. It refuses `--grab` on a tree that would panic. |
| `stress.sh [secs] [fps]` | user | All cameras streaming at once; prints each camera's fps. |
| `symvers.py` | — | The symbol CRCs of the NVIDIA modules actually installed, which the modules link against. |

## Building it: the DTB by hand (what we did on snorlax)

This is the route that produced the working tree. It starts from the 8-camera gm8 DTB that was in
`/boot/dtb` and fixes it.

**1. A work folder and the source tree.**
```bash
mkdir -p ~/gmsl_dtb && cd ~/gmsl_dtb
cp /boot/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo-vls-gm8.dtb gm8.orig.dtb
dtc -q -I dtb -O dts -o recomputer-robo-vls-gm8.fixed.dts gm8.orig.dtb
```

**2. Fix it.** `fix_dts.py` sets `serial_c` on deserializer 0's cameras and gives every camera node the
AR0234's four modes. It then reports each node and exits 1 if any is still unsafe.
```bash
python3 ~/rammp-suite-software/gmsl/fix_dts.py recomputer-robo-vls-gm8.fixed.dts
```
Expected: `fixed 4 tevs nodes` on each bus, eight `ok` lines (640x480 1280x720 1920x1080 1920x1200;
serial_c on `i2c@3190000`, serial_g on `i2c@c250000`), and `all TEVS nodes are safe to stream`. Running
it again changes nothing. `--check` only reports.

**3. Compile and check the binary.**
```bash
dtc -q -I dts -O dtb -o recomputer-robo-vls-gm8.fixed.dtb recomputer-robo-vls-gm8.fixed.dts
D=recomputer-robo-vls-gm8.fixed.dtb
for b in i2c@3190000 i2c@c250000; do for n in $(fdtget -l $D /bus@0/$b | grep tevs); do
  echo "$b/$n: $(fdtget -l $D /bus@0/$b/$n | grep -c ^mode) modes, $(fdtget -t s $D /bus@0/$b/$n/mode3 active_w)x$(fdtget -t s $D /bus@0/$b/$n/mode3 active_h) $(fdtget -t s $D /bus@0/$b/$n/mode3 tegra_sinterface)"
done; done
```
Expected: eight lines with `4 modes, 1920x1200`, `serial_c` on `i2c@3190000` and `serial_g` on
`i2c@c250000`.

**4. Install it** in place of the DTB the `gmsl8` entry boots, keeping a backup:
```bash
D=/boot/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo-vls-gm8.dtb
sudo cp "$D" "$D.bak-$(date +%Y%m%d-%H%M)"
sudo cp recomputer-robo-vls-gm8.fixed.dtb "$D" && sync
```
The entry in `/boot/extlinux/extlinux.conf`, a copy of `primary` with an `FDT` line:
```
LABEL gmsl8
      MENU LABEL 6x TEVS GMSL2 (gm8)
      LINUX /boot/Image
      FDT /boot/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo-vls-gm8.dtb
      INITRD /boot/initrd
      APPEND ${cbootargs} root=PARTUUID=<as in primary> rw rootwait rootfstype=ext4 ... (as in primary)
```
Set `DEFAULT gmsl8` to boot it; `DEFAULT gmsl` (the one-camera tree) or `primary` goes back. The
modules and `rammp-gmsl.service` must already be installed: steps 1–2 of the next section, or
`sudo gmsl/install.sh` once.

**5. Reboot, then check** (give the cameras about 30 s to probe):
```bash
sudo sysctl -w kernel.panic=10                # if anything panics, reboot in 10 s instead of 2 min
python3 ~/rammp-suite-software/gmsl/check.py  # six rows ending in /dev/videoN; no DANGER line
gmsl/stress.sh                                # all six at once, 120 s
```

## Building it from scratch

`overlay.py` generates the same tree: for ports 0–7 its output, merged onto Seeed's stock DTB, matches
the fixed gm8 tree in every address, CSI, VI and mode setting. Only names differ (labels, badges, the
power-pin node), and the GPIO expanders' line names, which gm8 has garbled.

**1. Build** (as your user; needs `nvidia-l4t-kernel-headers`, `device-tree-compiler`, `git`):
```bash
cd ~/rammp-suite-software
gmsl/build.sh 0 1 2 3 4 5 6 7     # or only the ports with cameras: 1 2 3 4 5 6
```
This writes under `gmsl/build/` only:
- `src/`: the TechNexion driver and Seeed's camera headers, at the pinned revisions;
- `modules/`: the four `.ko` files and `build.log`;
- `dtb/…-tevs-p01234567.dtb`: the DTB to boot.

**2. Install, booting it once** (`--trial` puts the previous `DEFAULT` back early in that boot, before
the camera drivers load, so a hang costs one power cycle):
```bash
sudo gmsl/install.sh --trial gmsl/build/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo-tevs-p01234567.dtb
sudo reboot
```
Once it works, `sudo gmsl/install.sh --default <same dtb>` keeps it.

**3. Check**, as in step 5 above.

## Running the cameras: the `gmsl` image

Once `check.py` shows the cameras, `docker/gmsl/` captures them, one container per camera, picked by
`port`. It runs the C++ node `gmsl_camera_cpp`: nvv4l2camerasrc → nvjpegenc, publishing
`/<name>/image_raw/compressed` and `camera_info`.
```bash
docker/gmsl/run_cameras.sh -p fps:=30 -p jpeg_scale:=0.667 -p max_exposure_us:=12000   # all six, named
docker/gmsl/run_cameras.sh stop
```
`docker/gmsl/gmsl.yaml` has the parameters and a sheppy entry. Measured on snorlax at 30 fps: 5–10 ms
from capture to the host, about 3 % of the Jetson's CPU for all six.

## What broke, and the fixes

Two kernel panics on snorlax on 2026-12-02, both at stream start, both from the gm8 tree. The crash logs
(`/sys/fs/pstore`, root) showed `NULL pointer dereference at …0008` in `nvcsi_deskew_setup`, from
`tegra_csi_s_stream` ← `VIDIOC_STREAMON`. The reset reason was `BCCPLEXWDT` (the watchdog, 2 minutes
after the panic, because `kernel.panic` was 0).

1. **Too few sensor modes (the panic).**
   - On stream-on, NVIDIA's `camera_common.c` sets `mode_prop_idx` to the requested size's index in the
     TEVS driver's format list (4 for the AR0234; 1920 × 1200 is 3).
   - `csi.c` then reads `sensor_modes[mode_prop_idx]` from the device tree, including
     `deskew_initial_enable` and the pixel clock.
   - gm8 had one mode per camera, so that read ran past the array. The garbage turned deskew on, and on
     this L4T the deskew code's device pointer is never set up (`nvcsi_deskew_platform_setup` is never
     called), hence the NULL dereference.
   - The one-camera gm2 tree had six modes, which is why it worked. Only 640 × 480 (index 0) was safe on
     gm8.
   - **Fix:** exactly the AR0234's four formats, in the driver's order (`overlay.py`, `fix_dts.py`).
     `check.py`, `stress.sh` and the `gmsl` camera image refuse to stream a tree with fewer.
2. **`serial_g` on deserializer 0.**
   - gm8 had `tegra_sinterface = "serial_g"` on deserializer 0's cameras. That deserializer is on CSI port
     C (Seeed's `tegra234-seeed-gmsl-recomputer-robo` overlay agrees), so it should be `serial_c`.
   - It didn't cause the panic: deserializer 1 crashed too, and its setting was right. It's still wrong.
3. **`tegra-capture-vi` takes the NVCSI stream id, not the port** (port C → stream 2, port G → stream 5;
   the base DTB's `nvidia,vi-mapping`). Port index 6 there NULL-derefs at boot.
4. **`/lib/modules/5.15.148-tegra/build` dangles** on Seeed's image (it points at their CI machine). The
   kernel tree to build against is
   `/usr/src/linux-headers-<release>-ubuntu22.04_aarch64/3rdparty/canonical/linux-jammy/kernel-source`.

If the robot resets: `cat /sys/devices/platform/bus@0/c360000.pmc/reset_reason` says why
(`BCCPLEXWDT` = watchdog after a hang or panic, `MAINSWRST` = software reset). Before the next crash
overwrites it, save the log with
`sudo sh -c 'mkdir -p /tmp/pstore && cp /sys/fs/pstore/* /tmp/pstore/ && chmod -R a+rX /tmp/pstore'`.

## Pinned sources and the link rate

| Source | Revision |
|---|---|
| TechNexion `tn-jetson-camera-driver` | `70761b3` (`tn_l4t-r36.4.ga_kernel-5.15`) |
| Seeed `Linux_for_Tegra` camera headers (`source/nvidia-oot/include`) | `def3d7f` (`r36.4.4`) |

These are the revisions behind the modules running on snorlax. Override them with `TN_REV=` or
`SEEED_REV=` on `build.sh`, and the kernel tree with `KDIR=`.

**`TEVS_LINK_FREQ`** (default 280 MHz) is each camera's MIPI clock, which the driver writes into the
camera at boot.
- **280 MHz** is 4 lanes × 560 Mb/s: enough for 1920 × 1200 at 30 fps, not 60. This is what's tested.
- **400 MHz** is TechNexion's AGX Orin value, for 60 fps: `TEVS_LINK_FREQ=400000000 gmsl/build.sh …`. It
  is untested here, and its DTB is named `…-l400.dtb` so it can't be mistaken for the tested one.
