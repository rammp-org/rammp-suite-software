"""Find a GMSL camera by port, and its lens: the parts of gmsl_camera.py that need no ROS.

Run the tests with: python3 -m pytest docker/gmsl/test
"""
import glob
import os
import re

import yaml

# The carrier's two MAX96712 deserializers: their I2C controllers (gmsl/overlay.py's DES table)
DES_BUS = ["3190000.i2c", "c250000.i2c"]
DT = "/proc/device-tree"
# TechNexion VLS-GM2-AR0234-C-S191: f 727 px at 1920x1200, centred, Kannala-Brandt fitted to the
# datasheet's 93.7 / 154 / 191 deg field of view. Nominal until a calibration file is given.
NOMINAL = dict(width=1920, height=1200, fx=727.0, fy=727.0, cx=960.0, cy=600.0,
               k=[0.031329, -0.027551, 0.0027694, 0.0])


class CameraNotFound(Exception):
    pass


def _read(path):
    with open(path, "rb") as f:
        return f.read()


def i2c_bus(controller, sysfs="/sys"):
    """Linux bus number of an SoC I2C controller ("c250000.i2c" -> 7)."""
    for d in glob.glob(f"{sysfs}/bus/i2c/devices/i2c-*"):
        try:
            if _read(f"{d}/name").decode().strip() == controller:
                return int(d.rsplit("-", 1)[1])
        except OSError:
            continue
    return None


# The TEVS driver's AR0234 formats. camera_common.c picks the DT mode by the format's index in that list,
# so a TEVS node with fewer modes makes stream-on read past them, turn deskew on from garbage and panic
# the kernel in nvcsi_deskew_setup (the gm8 tree had one mode).
TEVS_FORMATS = 4


def tevs_node(port, dt=DT):
    """Device-tree path of the TEVS node serving this port in the booted tree, or None."""
    des, link = divmod(port, 4)
    for node in sorted(glob.glob(f"{dt}/bus@0/i2c@{DES_BUS[des].split('.')[0]}/tevs@*")):
        try:
            if int.from_bytes(_read(f"{node}/technexion,gmsl-des-channel"), "big") == link:
                return node
        except (OSError, ValueError):
            continue
    return None


def tevs_address(port, dt=DT):
    """I2C address of the TEVS node serving this port in the booted device tree, or None."""
    node = tevs_node(port, dt)
    return int(node.rsplit("@", 1)[1], 16) if node else None


def tevs_entities(sysfs="/sys"):
    """{'tevs 7-004a': {'video': '/dev/video0', 'subdev': '/dev/v4l-subdev1'}} for every TEVS camera up."""
    out = {}
    for d in sorted(glob.glob(f"{sysfs}/class/video4linux/*")):
        try:
            name = _read(f"{d}/name").decode().strip()
        except OSError:
            continue
        m = re.search(r"(tevs \d+-[0-9a-f]{4})", name)
        if m:
            kind = "video" if os.path.basename(d).startswith("video") else "subdev"
            out.setdefault(m.group(1), {})[kind] = "/dev/" + os.path.basename(d)
    return out


def resolve(port, sysfs="/sys", dt=DT):
    """(video device, subdev, entity name) of the camera on this port; CameraNotFound says why not."""
    if not 0 <= port <= 7:
        raise CameraNotFound(f"port {port}: set the `port` parameter to the camera's GMSL port, 0-7 (4 * deserializer + link)")
    entities = tevs_entities(sysfs)
    up = ", ".join(f"{k} -> {v.get('video', '?')}" for k, v in entities.items()) or "none"
    addr, bus = tevs_address(port, dt), i2c_bus(DES_BUS[port // 4], sysfs)
    if addr is None:
        raise CameraNotFound(f"port {port}: the booted device tree has no camera on it "
                             f"(boot a gmsl/build.sh tree that includes port {port}). TEVS cameras up: {up}")
    modes = len(glob.glob(f"{tevs_node(port, dt)}/mode[0-9]*"))
    if modes < TEVS_FORMATS:
        raise CameraNotFound(f"port {port}: refusing to stream: its device-tree node has {modes} sensor mode(s), "
                             f"the driver {TEVS_FORMATS} formats, and stream-on would read past them and panic the "
                             "kernel (nvcsi_deskew_setup). Boot a gmsl/build.sh device tree.")
    name = f"tevs {bus}-{addr:04x}"
    if name not in entities or "video" not in entities[name]:
        raise CameraNotFound(f"port {port} ({name}): not probed: no camera on the link, or it failed to "
                             f"start (gmsl/check.py on the host shows where). TEVS cameras up: {up}")
    return entities[name]["video"], entities[name].get("subdev"), name


def load_intrinsics(url):
    """Intrinsics from a ROS camera_calibration yaml (file://...), or the nominal lens for ''."""
    if not url:
        return dict(NOMINAL)
    path = url[len("file://"):] if url.startswith("file://") else url
    with open(path) as f:
        c = yaml.safe_load(f)
    K = c["camera_matrix"]["data"]
    model = c.get("distortion_model", "equidistant")
    if model not in ("equidistant", "fisheye", "kannala_brandt"):
        raise ValueError(f"{path}: distortion_model {model}; this camera needs equidistant (Kannala-Brandt)")
    return dict(width=int(c["image_width"]), height=int(c["image_height"]), fx=K[0], fy=K[4], cx=K[2],
                cy=K[5], k=list(c["distortion_coefficients"]["data"])[:4])


def scaled(intr, width, height):
    """(fx, fy, cx, cy) for an image of this size, from the intrinsics' own size."""
    sx, sy = width / intr["width"], height / intr["height"]
    # the principal point, in pixel-centre coordinates, scales about the image edge (-0.5)
    return intr["fx"] * sx, intr["fy"] * sy, (intr["cx"] + 0.5) * sx - 0.5, (intr["cy"] + 0.5) * sy - 0.5
