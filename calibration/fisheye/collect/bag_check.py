#!/usr/bin/env python3
"""Topics and checks for record_bag.sh: what to record for a calibration, whether it is live and good
enough before recording, and whether the bag holds it after.

  python3 -s collect/bag_check.py topics [--groups ...] [--topic T ...]   # the topics, one per line
  python3 -s collect/bag_check.py live   [--groups ...] [--topic T ...] [--target] [--duration 300] [--out <dir>]
  python3 -s collect/bag_check.py bag <bag dir> [--groups ...] [--topic T ...] [--target]

Topic groups (record_bag.sh records fisheye arm wrist scene base by default):
  fisheye  the rig's cameras: images + camera_info (rig.yaml; the six GMSL fisheyes)
  arm      joint states, TF (the arm's links, every mount), the URDF, end effector and gripper state
  wrist    the wrist camera: raw colour (H.264 is lossy and needs a decoder) + camera_info
  scene    the scene camera: JPEG colour + camera_info
  base     wheel odometry (rig.yaml odom_topic), IMU, wheel joint states
  depth    the wrist and scene cameras' depth (compressedDepth) + camera_info; not by default
Together that calibrates the fisheyes against the arm base, the wrist and scene cameras against the
fisheyes or a target, and anything against odometry.

`live` listens --seconds and exits 1 on a problem that makes the recording useless (a fisheye below
--min-fps, a selected camera or the joint states silent, odometry silent for a drive, too little disk). It
warns about what makes it worse (fisheyes below full resolution, a latched topic not received yet).
"""
import argparse
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "calibrate"))
from rig_config import load as load_rig  # noqa: E402

FULL = (1920, 1200)  # the S191's full sensor: the lens is best fitted from full-size images
DEFAULT_GROUPS = ["fisheye", "arm", "wrist", "scene", "base"]
# Published once and latched (transient local): a recorder started later still gets them.
LATCHED = {"/tf_static", "/arm/robot_description"}


def group_topics(rig, group):
    """[(topic, required)]: a required topic silent before recording fails the check."""
    if group == "fisheye":
        out = []
        for c in rig.cameras:
            out += [(rig.image_topic(c), True), (rig.info_topic(c), True)]
        return out + [("/tf_static", False)]
    if group == "arm":
        return [("/joint_states", True), ("/tf", True), ("/tf_static", False), ("/arm/robot_description", False),
                ("/ee_state", False), ("/gripper_state", False)]
    if group == "wrist":
        return [("/wrist_camera/color/image_raw", True), ("/wrist_camera/color/camera_info", True)]
    if group == "scene":
        return [("/scene_camera/color/image_raw/compressed", True), ("/scene_camera/color/camera_info", True)]
    if group == "base":
        return [(rig.odom_topic, True), ("/base/imu", False), ("/base/joint_states", False)]
    if group == "depth":
        return [("/scene_camera/depth/image_rect_raw/compressedDepth", True), ("/scene_camera/depth/camera_info", True),
                ("/wrist_camera/depth/image_rect_raw/compressedDepth", True), ("/wrist_camera/depth/camera_info", True)]
    raise SystemExit(f"unknown group {group}; groups: fisheye arm wrist scene base depth")


def selection(rig, a):
    """{topic: required} for the chosen groups and extra topics, in a stable order."""
    sel = {}
    for g in a.groups:
        for t, req in group_topics(rig, g):
            sel[t] = sel.get(t, False) or req
    for t in a.topic or []:
        sel.setdefault(t, False)
    if a.target and rig.odom_topic in sel:
        sel[rig.odom_topic] = False  # a parked robot: odometry is not needed
    return sel


def live(rig, a):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rosidl_runtime_py.utilities import get_message

    sel = selection(rig, a)
    rclpy.init()
    node = rclpy.create_node("calib_bag_check")
    t0 = time.monotonic()
    types = {}
    while time.monotonic() - t0 < 2.0 and len(types) < len(sel):  # discovery
        rclpy.spin_once(node, timeout_sec=0.1)
        types = {t: ty[0] for t, ty in node.get_topic_names_and_types() if t in sel and ty}
    count, size, res = {t: 0 for t in sel}, {t: 0 for t in sel}, {}
    latched_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)

    def cb(t):
        def f(m):
            count[t] += 1
            try:  # image payloads; other messages count only towards the rate
                size[t] += len(m.data)
            except (AttributeError, TypeError):
                pass
            if hasattr(m, "width") and hasattr(m, "height") and t.endswith("camera_info"):
                res[t] = (m.width, m.height)
        return f

    for t, ty in types.items():
        node.create_subscription(get_message(ty), t, cb(t), latched_qos if t in LATCHED else qos_profile_sensor_data)
    print(f"== listening {a.seconds:g} s to {len(sel)} topics ({' '.join(a.groups)}"
          + (f" + {len(a.topic)} extra" if a.topic else "") + ")")
    t1 = time.monotonic()
    while time.monotonic() - t1 < 1.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    latched_seen = {t: count[t] for t in sel if t in LATCHED}
    for t in sel:
        count[t] = size[t] = 0
    t1 = time.monotonic()
    while time.monotonic() - t1 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    dt = time.monotonic() - t1
    node.destroy_node()
    rclpy.shutdown()

    bad, warn, rate = [], [], 0.0
    fisheye_images = {rig.image_topic(c): c for c in rig.cameras} if "fisheye" in a.groups else {}
    for t, req in sel.items():
        hz = count[t] / dt
        mb = size[t] / dt / 1e6
        rate += size[t] / dt
        extra = ""
        if t.endswith("camera_info") and t in res:
            extra = f"  {res[t][0]}x{res[t][1]}"
        if t in LATCHED:
            got = latched_seen.get(t, 0) + count[t]
            print(f"   {t:52s} latched: {'received' if got else 'NOT received'}")
            if not got and t in types:
                warn.append(f"{t}: latched but nothing received yet")
            elif t not in types:
                warn.append(f"{t}: no publisher")
            continue
        print(f"   {t:52s} {hz:6.1f} Hz  {mb:6.2f} MB/s{extra}")
        if t not in types:
            (bad if req else warn).append(f"{t}: no publisher")
        elif hz == 0:
            (bad if req else warn).append(f"{t}: no messages in {a.seconds:g} s")
        if t in fisheye_images and hz < a.min_fps:
            bad.append(f"{t}: {hz:.2f} Hz, below {a.min_fps:g}. Free-running cameras need a high rate for their "
                       f"frames to pair; check the camera's log, and what else loads the Jetson (or reboot it: "
                       "the GMSL capture slows down over uptime)")
    for c in rig.cameras if "fisheye" in a.groups else []:
        w, h = res.get(rig.info_topic(c), (0, 0))
        if (w, h) != (0, 0) and (w, h) != FULL:
            warn.append(f"{c}: {w}x{h}, not {FULL[0]}x{FULL[1]}. Lenses fit best at full size: jpeg_scale 1.0, "
                        "jpeg_quality 90")
    if rig.odom_topic in sel and sel[rig.odom_topic] and count.get(rig.odom_topic, 0) == 0:
        bad.append(f"{rig.odom_topic}: silent. A drive needs odometry: power the base, or --target for a parked robot")
    need = rate * a.duration * 1.1
    free = shutil.disk_usage(a.out).free
    print(f"   total {rate / 1e6:.1f} MB/s: {need / 1e9:.1f} GB for {a.duration:g} s, {free / 1e9:.0f} GB free")
    if need > free:
        bad.append(f"{need / 1e9:.1f} GB needed for {a.duration:g} s, {free / 1e9:.0f} GB free in {a.out}")
    for w in dict.fromkeys(warn):
        print(f"WARN {w}")
    for b in dict.fromkeys(bad):
        print(f"FAIL {b}")
    return 1 if bad else 0


def bag(rig, a):
    from rosbag2_py import Info

    sel = selection(rig, a)
    info = Info().read_metadata(a.bag, "")
    secs = info.duration.nanoseconds / 1e9
    counts = {t.topic_metadata.name: t.message_count for t in info.topics_with_message_count}
    print(f"== {a.bag}: {secs:.0f} s, {info.message_count} messages, {info.bag_size / 1e9:.1f} GB")
    bad = 0
    for t, req in sel.items():
        k = counts.get(t, 0)
        flag = ""
        if k == 0:
            if req:
                flag, bad = "  MISSING", 1
            else:
                flag = "  (none)"
        print(f"   {t:52s} {k:7d} {(k / secs if secs else 0):6.1f}/s{flag}")
    if counts.get("/tf_static", 0) == 0:
        print("   (no /tf_static: the fisheye recorder falls back on rig.yaml's design_mounts)")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["live", "topics", "bag"])
    ap.add_argument("bag", nargs="?")
    ap.add_argument("--rig", default=None)
    ap.add_argument("--groups", nargs="+", default=DEFAULT_GROUPS)
    ap.add_argument("--topic", nargs="+", default=[], help="extra topics to record (checked, not required)")
    ap.add_argument("--target", action="store_true", help="robot parked (target or arm sweep): odometry not required")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--min-fps", type=float, default=25.0, help="fisheye images")
    ap.add_argument("--duration", type=float, default=300.0, help="planned recording length, for the disk check")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    rig = load_rig(a.rig)
    if a.what == "topics":
        print("\n".join(selection(rig, a)))
        return 0
    if a.what == "bag":
        return bag(rig, a)
    return live(rig, a)


if __name__ == "__main__":
    sys.exit(main())
