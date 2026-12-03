# GMSL fisheye cameras: bringup

Six TechNexion [VLS-GM2-AR0234-C-S191-IR](https://www.technexion.com/shop/serdes/gmsl/gmsl2/vls/uvls-gm2-ar0234-c-s191-ir/)
cameras (AR0234, 1920 × 1200, TEVS ISP, MAX96717 serializer) on the reComputer Robotics J501
(Jetson AGX Orin 64 GB, L4T R36.4.4, Seeed image). The carrier has two MAX96712 deserializers with four
GMSL2 links each. This directory builds TechNexion's drivers and a device tree for any subset of those
links, so the cameras can be brought up one at a time.

## Ports

A port is one GMSL link: `port = 4 × deserializer + link`.

| Port | Deserializer, link | Camera |
|---|---|---|
| 0 | 0, A | — |
| 1 | 0, B | `fisheye_rear_right` |
| 2 | 0, C | `fisheye_front_right` |
| 3 | 0, D | `fisheye_side_right` |
| 4 | 1, A | `fisheye_rear_left` |
| 5 | 1, B | `fisheye_front_left` |
| 6 | 1, C | `fisheye_side_left` |
| 7 | 1, D | — |

**Naming:** `fisheye_<front|side|rear>_<left|right>`, with left and right as seen sitting in the chair
facing forward. The name is the ROS node name, so it sets the topics (`/fisheye_front_left/image_raw/compressed`)
and the frames (`fisheye_front_left`, `fisheye_front_left_optical_frame`). Identified on snorlax on
2026-12-02, by covering one lens at a time. `docker/gmsl/run_cameras.sh` holds the same map.

- **Deserializer 0** is on I2C bus 3 (`i2c@3190000`) and feeds CSI port C. **Deserializer 1** is on I2C
  bus 7 (`i2c@c250000`) and feeds CSI port G.
- `/dev/videoN` numbers follow probe order, not ports; `check.py` prints the mapping.

`overlay.py` has the wiring and the I2C addresses, and where each value comes from.

## Files

| File | Runs as | What it does |
|---|---|---|
| `build.sh <ports>` | user | Fetches the pinned TechNexion driver and Seeed headers, builds the four modules for the running kernel, and writes `build/dtb/…-tevs-p<ports>.dtb`: Seeed's stock DTB plus the overlay for these ports. |
| `install.sh [--trial\|--default] <dtb>` | root | Installs the modules in `/opt/rammp/gmsl` (keeping the previous ones in `/opt/rammp/gmsl.prev`) and `rammp-gmsl.service`, which loads them. Copies the DTB to `/boot/dtb` and adds an extlinux entry `tevs-p<ports>`. |
| `check.py [--links] [--grab] [--dmesg]` | user | Shows what came up for each port (deserializer → serializer → GPIO expander → sensor → `/dev/videoN`). It can also read link lock, stream each camera, and show the camera lines of the kernel log. |
| `overlay.py <ports>` | — | The overlay generator `build.sh` uses. |
| `symvers.py` | — | Reads the symbol CRCs of the NVIDIA modules that are installed, so the drivers link against the right ones. |

**`install.sh` modes:**
- **`--trial`:** boots the new entry once. Early in that boot, before the camera drivers load, the previous `DEFAULT` is put back. If the drivers hang the machine, a power cycle boots the old entry.
- **`--default`:** keeps the new entry as `DEFAULT`.
- **No flag:** only adds the entry.

## One camera at a time

On the robot, from this repo:

```bash
git fetch && git checkout feature/fisheye-bringup-14

gmsl/build.sh 5                                    # the known-good camera first: proves the pipeline
sudo gmsl/install.sh --trial gmsl/build/dtb/kernel_tegra234-j501x-0000+p3701-0005-recomputer-robo-tevs-p5.dtb
sudo reboot
# after the reboot (give the cameras ~30 s to probe):
python3 gmsl/check.py --links --grab --dmesg
```

If the port's row ends in a `/dev/videoN` and `--grab` prints a frame rate, the camera works. The
frame is saved as `/tmp/gmsl-p<port>.png`. Then add one port and repeat, for example `build.sh 0 5`,
then `0 1 5`, and so on. Keep a port that worked in the list, so each round tests only one new
camera. When a set works, `sudo gmsl/install.sh --default <its dtb>` makes it the normal boot.

Deserializer 0 (ports 0–3) has never been tested on this robot, so the first camera there is the
real test of its wiring.

**Reading `check.py`:** the first `absent` or `UNBOUND` in a port's row is where it stops.
- **No deserializer:** its reset or power pin is wrong, or it isn't at that I2C address.
- **No serializer:** the link isn't locked. Check the cable, the connector and `--links`.
- **No sensor:** the camera's power or reset pins are wrong (the GPIO expander behind the serializer).
- **A sensor but no frames:** the CSI or VI mapping is wrong. `--dmesg` shows what the capture side reports.

`--links` only reads links that are in the device tree: the driver switches the others off.

**Back to the old boot:**

```bash
sudo sed -i 's/^DEFAULT .*/DEFAULT gmsl/' /boot/extlinux/extlinux.conf
```

The old modules stay in `/opt/rammp/gmsl.prev`.

## Pinned sources

| Source | Revision |
|---|---|
| TechNexion `tn-jetson-camera-driver` | `70761b3` (`tn_l4t-r36.4.ga_kernel-5.15`) |
| Seeed `Linux_for_Tegra` camera headers (`source/nvidia-oot/include`) | `def3d7f` (`r36.4.4`) |

These are the revisions behind the modules in `/opt/rammp/gmsl` today. Override them with `TN_REV=` or
`SEEED_REV=` on `build.sh`.

**Frame rate.** `TEVS_LINK_FREQ` (default 280 MHz, the rate tested on snorlax) sets each camera's MIPI
rate, which the driver writes into the camera at boot. 280 MHz carries 1920 × 1200 at 30 fps, not 60.
`TEVS_LINK_FREQ=400000000 gmsl/build.sh …` is TechNexion's AGX Orin value, for 60 fps. It is untested
here, and its DTB is named `…-l400.dtb` so it can't be mistaken for the tested one.
