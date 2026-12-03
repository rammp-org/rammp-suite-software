#!/usr/bin/env python3
"""Checks for record_bag.sh: before recording, that the rig's topics are live and good enough to
calibrate from; after, that the bag holds what it should.

  python3 -s collect/bag_check.py live  [--target] [--seconds 5] [--duration 300] [--out <dir>]
  python3 -s collect/bag_check.py topics          # the topics to record, one per line
  python3 -s collect/bag_check.py bag <bag dir> [--target]   # message counts and rates in a recorded bag

`live` exits 1 on a problem that makes the recording useless (a camera silent or below --min-fps, no
odometry for a drive, too little disk) and only warns about what makes it worse (below full resolution).
Topics, cameras and the odometry topic come from rig.yaml (--rig or $FISHEYE_RIG).
"""
import argparse
import os
import shutil
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "calibrate"))
from rig_config import load as load_rig  # noqa: E402

FULL = (1920, 1200)  # the S191's full sensor: the lens is best fitted from full-size images


def topics(rig):
    out = []
    for c in rig.cameras:
        out += [rig.image_topic(c), rig.info_topic(c)]
    return out + ["/tf_static", rig.odom_topic]


def live(rig, a):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CameraInfo, CompressedImage

    rclpy.init()
    node = rclpy.create_node("fisheye_bag_check")
    n = {c: 0 for c in rig.cameras}
    size = {c: 0 for c in rig.cameras}
    res = {}
    odom = [0]

    def on_image(c):
        def f(m):
            n[c] += 1
            size[c] += len(m.data)
        return f

    def on_info(c):
        def f(m):
            res[c] = (m.width, m.height)
        return f

    for c in rig.cameras:
        node.create_subscription(CompressedImage, rig.image_topic(c), on_image(c), qos_profile_sensor_data)
        node.create_subscription(CameraInfo, rig.info_topic(c), on_info(c), qos_profile_sensor_data)
    node.create_subscription(Odometry, rig.odom_topic, lambda m: odom.__setitem__(0, odom[0] + 1), 10)

    print(f"== listening {a.seconds:g} s to {len(rig.cameras)} cameras and {rig.odom_topic}")
    t0 = time.monotonic()
    while time.monotonic() - t0 < 1.0:  # discovery; then count from zero
        rclpy.spin_once(node, timeout_sec=0.1)
    for c in rig.cameras:
        n[c] = size[c] = 0
    odom[0] = 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < a.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)
    dt = time.monotonic() - t0
    node.destroy_node()
    rclpy.shutdown()

    bad, warn, rate = [], [], 0.0
    for c in rig.cameras:
        fps = n[c] / dt
        kb = size[c] / n[c] / 1e3 if n[c] else 0
        rate += size[c] / dt
        w, h = res.get(c, (0, 0))
        print(f"   {c:22s} {fps:5.1f} fps  {kb:6.0f} KB/frame  {w}x{h}")
        if fps < a.min_fps:
            bad.append(f"{c}: {fps:.2f} fps, below {a.min_fps:g}. Free-running cameras need a high rate for "
                       f"their frames to pair within sync_tol {rig.sync_tol:g} s; check the camera's log, and "
                       "what else is loading the Jetson (top)")
        if (w, h) != (0, 0) and (w, h) != FULL:
            warn.append(f"{c}: {w}x{h}, not {FULL[0]}x{FULL[1]}. The lens fits best at full size: restart "
                        "the cameras with jpeg_scale 1.0 (and jpeg_quality 90)")
        if (w, h) == (0, 0) and n[c]:
            warn.append(f"{c}: no camera_info received")
    hz = odom[0] / dt
    print(f"   {rig.odom_topic:22s} {hz:5.1f} Hz")
    if hz == 0 and not a.target:
        bad.append(f"{rig.odom_topic}: no messages. A drive needs odometry for scale and the base mounts: "
                   "power the base (or use --target with the AprilGrid)")
    need = rate * a.duration * 1.1
    free = shutil.disk_usage(a.out).free
    print(f"   images {rate / 1e6:.1f} MB/s: {need / 1e9:.1f} GB for {a.duration:g} s, {free / 1e9:.0f} GB free")
    if need > free:
        bad.append(f"{need / 1e9:.1f} GB needed for {a.duration:g} s, {free / 1e9:.0f} GB free in {a.out}")
    for w in warn:
        print(f"WARN {w}")
    for b in bad:
        print(f"FAIL {b}")
    return 1 if bad else 0


def bag(rig, path, target=False):
    from rosbag2_py import Info

    info = Info().read_metadata(path, "")
    secs = info.duration.nanoseconds / 1e9
    counts = {t.topic_metadata.name: t.message_count for t in info.topics_with_message_count}
    print(f"== {path}: {secs:.0f} s, {info.message_count} messages, {info.bag_size / 1e9:.1f} GB")
    bad = 0
    for t in topics(rig):
        k = counts.get(t, 0)
        rate = f"{k / secs:5.1f}/s" if secs else ""
        flag = ""
        if k == 0 and t != "/tf_static" and not (target and t == rig.odom_topic):
            flag, bad = "  MISSING", 1
        print(f"   {t:45s} {k:7d} {rate}{flag}")
    if counts.get("/tf_static", 0) == 0:
        print("   (no /tf_static: fine, the recorder takes rig.yaml's design_mounts)")
    return bad


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=["live", "topics", "bag"])
    ap.add_argument("bag", nargs="?")
    ap.add_argument("--rig", default=None)
    ap.add_argument("--target", action="store_true", help="AprilGrid run: odometry not required")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--min-fps", type=float, default=25.0)
    ap.add_argument("--duration", type=float, default=300.0, help="planned recording length, for the disk check")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    rig = load_rig(a.rig)
    if a.what == "topics":
        print("\n".join(topics(rig)))
        return 0
    if a.what == "bag":
        return bag(rig, a.bag, a.target)
    return live(rig, a)


if __name__ == "__main__":
    sys.exit(main())
