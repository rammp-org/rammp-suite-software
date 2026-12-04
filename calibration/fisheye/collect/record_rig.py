#!/usr/bin/env python3
"""Record a calibration dataset from the fisheye cameras over ROS 2 while you drive.

Subscribes to each camera's compressed images and camera_info, /tf_static and an odometry topic, all
named in rig.yaml (--rig; in the sim, start the bridge with compressed:=true). Images that share a stamp
form one frame (the sim stamps every camera of a capture kick alike; hardware-synced cameras whose
stamps differ slightly: sync_tol in rig.yaml or --sync-tol). A frame is
kept when its camera group has moved at least --min-move m or turned --min-turn degrees since the last
kept frame of that group, or with --every every that many seconds (parked robot, moving target).

Output (COLMAP rig layout: identical file names across a frame's cameras):
  <out>/images/<cam>/<stamp_ns>.jpg
  <out>/frames.csv            stamp_ns, cameras, odometry pose (x y z qx qy qz qw, odom frame)
  <out>/nominal/cameras.json  per camera: width, height, K, D, model, base_link <- optical (4x4)
                              (ground truth in the sim, design values on the real robot)

The mounts come from /tf_static. A camera /tf_static has no mount for (the chair's fisheyes, until the
robot's cameras.yaml has them) takes rig.yaml's design_mounts instead; the recorder logs which.
From a recorded bag (collect/record_bag.sh): --bag <bag dir>. That reads the bag directly with the rosbags
package (`pip install rosbags`; MCAP or sqlite3, no ROS needed), so it runs on any workstation.

Run with ROS 2's Python (python3 -s skips the clashing user site-packages):
  bash -c 'source /opt/ros/humble/setup.bash; python3 -s collect/record_rig.py --out <dir>'
Stop with Ctrl+C (or --duration).
"""
import argparse
import csv
import json
import math
import os
import signal
import threading
import time

import sys

import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "calibrate"))
from rig_config import design_base_from_optical, load as load_rig  # noqa: E402


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def tf_to_mat(t):
    m = np.eye(4)
    r = t.transform.rotation
    m[:3, :3] = quat_to_mat((r.x, r.y, r.z, r.w))
    m[:3, 3] = (t.transform.translation.x, t.transform.translation.y, t.transform.translation.z)
    return m


def stamp_ns(s):
    return s.sec * 1_000_000_000 + s.nanosec


class Recorder:
    """The dataset writer, without ROS: frames are grouped by stamp and kept by the motion (or --every)
    rule as messages arrive, from live topics (run_live) or a bag (run_bag). `now` is the arrival
    clock, wall time live and bag time from a bag; a frame is written once `settle` s have passed on it."""

    def __init__(self, args, log):
        self.a = args
        self.log = log
        self.rig = args.rig_obj
        self.cams = {}  # name -> {"info": CameraInfo}
        self.subs = []
        self.tf = {}  # child -> (parent, 4x4)
        self.odom = []  # (stamp_ns, pose7)
        self.pending = {}  # bucket stamp_ns -> {cam: bytes}
        self.bucket_seen = {}  # bucket stamp_ns -> wall time first seen
        self.last_kept = {}  # camera group -> pose7
        self.kept = {}  # cam -> count
        self.frames_kept = 0
        self.lock = threading.Lock()
        os.makedirs(os.path.join(args.out, "images"), exist_ok=True)
        os.makedirs(os.path.join(args.out, "nominal"), exist_ok=True)
        self.csv_f = open(os.path.join(args.out, "frames.csv"), "a", newline="")
        self.csv = csv.writer(self.csv_f)
        if self.csv_f.tell() == 0:
            self.csv.writerow(["stamp_ns", "cameras", "x", "y", "z", "qx", "qy", "qz", "qw"])
        for name in args.cameras or self.rig.cameras:
            self.add_camera(name)

    # ------------------------------------------------------------------ inputs
    def add_camera(self, name):
        self.cams[name] = {"info": None, "images": 0}
        self.kept[name] = 0
        os.makedirs(os.path.join(self.a.out, "images", name), exist_ok=True)
        self.log.info(f"recording {name} from {self.rig.image_topic(name)}")

    def on_info(self, name, msg):
        self.cams[name]["info"] = msg

    def on_tf(self, msg):
        for t in msg.transforms:
            self.tf[t.child_frame_id] = (t.header.frame_id, tf_to_mat(t))

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        with self.lock:
            self.odom.append((stamp_ns(msg.header.stamp), (p.x, p.y, p.z, q.x, q.y, q.z, q.w)))
            if len(self.odom) > 5000:
                del self.odom[:1000]

    def on_image(self, name, msg, now):
        t = stamp_ns(msg.header.stamp)
        tol = int(self.a.sync_tol * 1e9)
        with self.lock:
            self.cams[name]["images"] += 1
            key = next((b for b in self.pending if abs(b - t) <= tol), t)
            self.pending.setdefault(key, {})[name] = bytes(msg.data)
            self.bucket_seen.setdefault(key, now)

    # ------------------------------------------------------------------ frames
    def pose_at(self, t):
        """Odometry pose at stamp t: exact match (sim), else linear/slerp-free interpolation of neighbours."""
        if not self.odom:
            return None
        ts = [o[0] for o in self.odom]
        i = int(np.searchsorted(ts, t))
        for j in (i, i - 1):
            if 0 <= j < len(ts) and abs(ts[j] - t) < 2_000_000:  # 2 ms
                return self.odom[j][1]
        if i == 0 or i >= len(ts) or ts[i] - ts[i - 1] > 500_000_000:
            return None
        w = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
        a, b = np.array(self.odom[i - 1][1]), np.array(self.odom[i][1])
        if np.dot(a[3:], b[3:]) < 0:
            b[3:] = -b[3:]
        p = a + w * (b - a)
        p[3:] /= np.linalg.norm(p[3:])
        return tuple(p)

    @staticmethod
    def moved(a, b):
        d = math.dist(a[:3], b[:3])
        dq = abs(float(np.dot(a[3:], b[3:])))
        ang = math.degrees(2 * math.acos(min(1.0, dq)))
        return d, ang

    def flush(self, now, final=False):
        """Write the frames whose other cameras had `settle` s to arrive (every pending one if final)."""
        with self.lock:
            ready = [b for b, seen in self.bucket_seen.items() if final or now - seen > self.a.settle]
            for b in sorted(ready):
                imgs = self.pending.pop(b)
                del self.bucket_seen[b]
                pose = self.pose_at(b)
                if pose is None:
                    continue
                group = tuple(sorted(imgs))
                last = self.last_kept.get(group)
                if self.a.every > 0:  # time-based keyframes (e.g. a target moved around a parked robot)
                    if last is not None and b - last < self.a.every * 1e9:
                        continue
                    self.last_kept[group] = b
                else:
                    if last is not None:
                        d, ang = self.moved(last, pose)
                        if d < self.a.min_move and ang < self.a.min_turn:
                            continue
                    self.last_kept[group] = pose
                for cam, data in imgs.items():
                    with open(os.path.join(self.a.out, "images", cam, f"{b}.jpg"), "wb") as f:
                        f.write(data)
                    self.kept[cam] += 1
                self.csv.writerow([b, ";".join(group), *[f"{v:.6f}" for v in pose]])
                self.frames_kept += 1
        self.csv_f.flush()

    def status(self):
        silent = [n for n, c in self.cams.items() if not c["images"]]
        if silent:
            self.log.warn("no images yet from " + ", ".join(f"{n} ({self.rig.image_topic(n)})" for n in silent))
        self.log.info(f"{self.frames_kept} frames kept | " + ", ".join(f"{k} {v}" for k, v in sorted(self.kept.items()))
                               + ("" if self.odom else " | WAITING FOR ODOMETRY"))

    # ------------------------------------------------------------------ nominal calibration
    def base_from(self, frame, base="base_link"):
        m = np.eye(4)
        while frame != base:
            if frame not in self.tf:
                return None
            parent, t = self.tf[frame]
            m = t @ m
            frame = parent
        return m

    def write_nominal(self):
        out = {}
        design, from_design = design_base_from_optical(self.rig), []
        for name, c in self.cams.items():
            info = c["info"]
            rec = {}
            if info is not None:
                rec.update(width=info.width, height=info.height, model=info.distortion_model,
                           K=list(info.k), D=list(info.d), frame_id=info.header.frame_id)
            T = self.base_from(self.rig.optical_frame(name), self.a.base_frame)
            if T is None and name in design:
                T = design[name]
                rec["base_from_optical_source"] = self.rig.design_mounts
                from_design.append(name)
            elif T is not None:
                rec["base_from_optical_source"] = "/tf_static"
            if T is not None:
                rec["base_from_optical"] = T.tolist()
            else:
                self.log.warn(f"no mount for {name}: not on /tf_static and not in design_mounts")
            out[name] = rec
        with open(os.path.join(self.a.out, "nominal", "cameras.json"), "w") as f:
            json.dump({"base_frame": self.a.base_frame, "odom_topic": self.a.odom, "rig": self.rig.path,
                       "cameras": out}, f, indent=1)
        if from_design:
            self.log.info(f"mounts of {', '.join(from_design)} from {self.rig.design_mounts}")
        self.log.info(f"wrote nominal calibration for {len(out)} cameras; {self.frames_kept} frames kept")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--rig", help="rig description (default: $FISHEYE_RIG, else calibration/fisheye/rig.yaml)")
    ap.add_argument("--odom", help="odometry topic (default: rig.yaml odom_topic)")
    ap.add_argument("--base-frame", help="default: rig.yaml base_frame")
    ap.add_argument("--cameras", nargs="*", help="limit to these of rig.yaml's cameras")
    ap.add_argument("--min-move", type=float, default=0.3, help="m between kept frames of a camera group")
    ap.add_argument("--min-turn", type=float, default=10.0, help="deg between kept frames of a camera group")
    ap.add_argument("--every", type=float, default=0.0,
                    help="s between kept frames instead of the motion rule (robot parked, target moving)")
    ap.add_argument("--sync-tol", type=float, help="s; images within this of each other are one frame (default: rig.yaml)")
    ap.add_argument("--settle", type=float, default=0.5, help="s to wait for a frame's other cameras")
    ap.add_argument("--duration", type=float, default=0.0, help="s; 0 = until Ctrl+C")
    ap.add_argument("--bag", help="read this recorded bag (record_bag.sh) instead of live topics, with "
                    "rosbags (pip install rosbags) or, without it, ROS 2's rosbag2_py")
    args = ap.parse_args()
    args.rig_obj = load_rig(args.rig)
    args.odom = args.odom or args.rig_obj.odom_topic
    args.base_frame = args.base_frame or args.rig_obj.base_frame
    args.sync_tol = args.rig_obj.sync_tol if args.sync_tol is None else args.sync_tol
    unknown = set(args.cameras or ()) - set(args.rig_obj.cameras)
    if unknown:
        ap.error(f"not in {args.rig_obj.path}: {', '.join(sorted(unknown))}")
    if args.bag:
        run_bag(args)
    else:
        run_live(args)


class PrintLog:
    def info(self, m):
        print(m, flush=True)

    def warn(self, m):
        print("WARN " + m, flush=True)


def run_live(args):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CameraInfo, CompressedImage
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node("calib_recorder")
    rec = Recorder(args, node.get_logger())
    img_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Odometry, args.odom, rec.on_odom, QoSProfile(depth=200))
    node.create_subscription(TFMessage, "/tf_static", rec.on_tf,
                             QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    for name in rec.cams:
        node.create_subscription(CompressedImage, args.rig_obj.image_topic(name),
                                 lambda msg, n=name: rec.on_image(n, msg, time.time()), img_qos)
        node.create_subscription(CameraInfo, args.rig_obj.info_topic(name),
                                 lambda msg, n=name: rec.on_info(n, msg), img_qos)
    t0 = time.time()

    def tick():
        rec.flush(time.time())
        if args.duration and time.time() - t0 > args.duration:
            raise SystemExit
    node.create_timer(0.2, tick)
    node.create_timer(5.0, rec.status)

    def stop(*_):  # SIGTERM too: a recorder started in the background of a script ignores SIGINT
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass
    finally:
        rec.flush(time.time(), final=True)
        rec.write_nominal()
        rec.csv_f.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def bag_messages(path, topics, log):
    """(topic, message, receive time ns) for `topics` in a bag, in receive-time order. Read with the rosbags
    package (pip install rosbags; no ROS needed) when it is installed, else with ROS 2's own rosbag2_py (on
    the robot: then the dataset can be made there and only the keyframes copied)."""
    try:
        from rosbags.highlevel import AnyReader
        from rosbags.typesys import Stores, get_typestore
    except ImportError:
        AnyReader = None
    if AnyReader is not None:
        from pathlib import Path

        with AnyReader([Path(path)], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as r:
            conns = [c for c in r.connections if c.topic in topics]
            missing = sorted(set(topics) - {c.topic for c in conns})
            if missing:
                log.warn(f"{path} has none of: {', '.join(missing)}")
            for c, t, raw in r.messages(connections=conns):
                yield c.topic, r.deserialize(raw, c.msgtype), t
        return
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = rosbag2_py.Info().read_metadata(path, "")
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=path, storage_id=meta.storage_identifier),
           rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    present = sorted(set(topics) & set(types))
    missing = sorted(set(topics) - set(types))
    if missing:
        log.warn(f"{path} has none of: {', '.join(missing)}")
    r.set_filter(rosbag2_py.StorageFilter(topics=present))
    cls = {t: get_message(types[t]) for t in present}
    while r.has_next():
        topic, raw, t = r.read_next()
        yield topic, deserialize_message(raw, cls[topic]), t


def run_bag(args):
    """The same dataset from a recorded bag (record_bag.sh's MCAP, or sqlite3), without `ros2 bag play`
    (bag_messages: rosbags or rosbag2_py). Messages are replayed in the bag's receive-time order; frames
    settle in bag time."""
    rec = Recorder(args, PrintLog())
    rig = args.rig_obj
    route = {args.odom: ("odom", None), "/tf_static": ("tf", None)}
    for name in rec.cams:
        route[rig.image_topic(name)] = ("image", name)
        route[rig.info_topic(name)] = ("info", name)
    last_flush = None
    for topic, msg, t in bag_messages(args.bag, route, rec.log):
        kind, name = route[topic]
        now = t / 1e9
        if kind == "image":
            rec.on_image(name, msg, now)
        elif kind == "info":
            rec.on_info(name, msg)
        elif kind == "odom":
            rec.on_odom(msg)
        else:
            rec.on_tf(msg)
        if last_flush is None or now - last_flush >= 0.2:
            rec.flush(now)
            last_flush = now
    rec.flush(0.0, final=True)
    rec.status()
    rec.write_nominal()
    rec.csv_f.close()



if __name__ == "__main__":
    main()
