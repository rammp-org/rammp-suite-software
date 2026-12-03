#!/usr/bin/env python3
"""One TechNexion VLS-GM2 (TEVS) GMSL camera -> ROS 2, captured and encoded on the Jetson's hardware.

The camera is picked by GMSL `port` (0-7 = 4 * deserializer + link, as in gmsl/README.md), not by
/dev/videoN: video numbers follow probe order and move as cameras are added. If the port has no
camera, or no frame arrives within `ready_timeout` s, or frames stop for `stall_timeout` s, the node
exits 1, so sheppy shows this camera as crashed while the others keep running.

Publishes, under the node's name (rename with -r __node:=fisheye_front_left):
  ~/image_raw/compressed  sensor_msgs/CompressedImage, JPEG at the full capture size (nvjpegenc)
  ~/image_raw             sensor_msgs/Image bgr8, scaled by raw_scale on the VIC (0 = off)
  ~/camera_info           sensor_msgs/CameraInfo for each published size, equidistant (Kannala-Brandt)
  /tf_static              <node> -> <node>_optical_frame (REP 103); the mount <node> hangs from is the
                          deployment's (transforms/cameras.yaml)

Needs the NVIDIA container runtime (runtime: nvidia): it mounts the host's nvv4l2camerasrc,
nvvidconv and nvjpegenc, matched to the host's L4T.
"""
import os
import subprocess
import sys
import threading
import time

import gi

gi.require_version("Gst", "1.0")
from gi.repository import GLib, Gst  # noqa: E402

import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from geometry_msgs.msg import TransformStamped  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import qos_profile_sensor_data  # noqa: E402
from sensor_msgs.msg import CameraInfo, CompressedImage, Image  # noqa: E402
from tf2_ros import StaticTransformBroadcaster  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from gmsl_lookup import CameraNotFound, load_intrinsics, resolve, scaled  # noqa: E402

def camera_info(intr, width, height, frame_id):
    """CameraInfo for an image of this size, equidistant (Kannala-Brandt) model."""
    fx, fy, cx, cy = scaled(intr, width, height)
    m = CameraInfo(width=width, height=height, distortion_model="equidistant")
    m.header.frame_id = frame_id
    m.d = [float(v) for v in intr["k"]]
    m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


def even(v):
    return max(2, int(round(v / 2)) * 2)


class GmslCamera(Node):
    def __init__(self):
        super().__init__("gmsl_camera")
        p = lambda n, d: self.declare_parameter(n, d).value  # noqa: E731
        self.port = p("port", -1)
        self.device = p("device", "")
        self.width, self.height, self.fps = p("width", 1920), p("height", 1200), p("fps", 30)
        self.jpeg_quality = p("jpeg_quality", 75)
        # JPEG size as a fraction of the capture, scaled on the VIC before the encoder: less to encode,
        # copy and send. 1.0 = full size.
        self.jpeg_scale = float(p("jpeg_scale", 1.0))
        # Off by default: at 960x600 it took most of each node's CPU and arrived ~0.5 s late over DDS
        # (snorlax, 2026-12-02); JPEG only, all six cameras held 15 fps at ~50 ms.
        self.raw_scale = float(p("raw_scale", 0.0))
        # Auto exposure's upper limit in microseconds (the sensor's default is 33333). Lower = less delay
        # and motion blur, more noise in dim light. 0 = leave the sensor's setting.
        self.max_exposure_us = int(p("max_exposure_us", 0))
        self.camera_info_url = p("camera_info_url", "")
        name = self.get_name()
        self.base_frame = p("base_frame", "") or name
        self.frame_id = p("frame_id", "") or f"{name}_optical_frame"
        self.ready_timeout = float(p("ready_timeout", 20.0))
        self.stall_timeout = float(p("stall_timeout", 5.0))
        self.failed = None

        if self.device:
            dev, subdev, what = self.device, None, self.device
        else:
            dev, subdev, what = resolve(self.port)
        self.get_logger().info(f"port {self.port}: {what} at {dev}, {self.width}x{self.height} @ {self.fps} fps")
        if not 0 < self.jpeg_scale <= 1:
            raise CameraNotFound(f"jpeg_scale {self.jpeg_scale}: must be in (0, 1]")

        # The VI node does not forward S_PARM: the frame rate is set on the sensor's subdev before streaming.
        if subdev:
            r = subprocess.run(["v4l2-ctl", "-d", subdev, "--set-subdev-fps", f"pad=0,fps={self.fps}"],
                               capture_output=True, text=True)
            if r.returncode:
                self.get_logger().warn(f"setting {self.fps} fps on {subdev}: {r.stderr.strip()}")
            if self.max_exposure_us > 0:
                for ctrl in ("ae_exposure_max", "ae_exposure_upper"):
                    r = subprocess.run(["v4l2-ctl", "-d", subdev, "-c", f"{ctrl}={self.max_exposure_us}"],
                                       capture_output=True, text=True)
                    if r.returncode:
                        self.get_logger().warn(f"setting {ctrl}={self.max_exposure_us} on {subdev}: {r.stderr.strip()}")

        intr = load_intrinsics(self.camera_info_url)
        if not self.camera_info_url:
            self.get_logger().warn("no camera_info_url: publishing the nominal S191 lens, not a calibration")
        self.raw_w, self.raw_h = (even(self.width * self.raw_scale), even(self.height * self.raw_scale)) \
            if self.raw_scale > 0 else (0, 0)
        self.jpeg_w, self.jpeg_h = even(self.width * self.jpeg_scale), even(self.height * self.jpeg_scale)
        self.info_full = camera_info(intr, self.jpeg_w, self.jpeg_h, self.frame_id)
        self.info_raw = camera_info(intr, self.raw_w, self.raw_h, self.frame_id) if self.raw_w else None

        qos = qos_profile_sensor_data
        self.pub_jpeg = self.create_publisher(CompressedImage, "~/image_raw/compressed", qos)
        self.pub_info = self.create_publisher(CameraInfo, "~/camera_info", qos)
        self.pub_raw = self.create_publisher(Image, "~/image_raw", qos) if self.raw_w else None
        self.static_tf()

        Gst.init(None)
        src = (f"nvv4l2camerasrc device={dev} ! video/x-raw(memory:NVMM),format=UYVY,width={self.width},"
               f"height={self.height},framerate={self.fps}/1 ! tee name=t ")
        # max-buffers=1 drop=true: a busy node publishes the newest frame, never one that waited in line
        jpeg = (f"t. ! queue max-size-buffers=1 leaky=downstream ! nvvidconv ! video/x-raw(memory:NVMM),format=I420,"
                f"width={self.jpeg_w},height={self.jpeg_h} ! nvjpegenc quality={self.jpeg_quality} ! "
                f"appsink name=jpeg emit-signals=true sync=false max-buffers=1 drop=true ")
        raw = (f"t. ! queue max-size-buffers=1 leaky=downstream ! nvvidconv ! video/x-raw,format=BGRx,"
               f"width={self.raw_w},height={self.raw_h} ! appsink name=raw emit-signals=true sync=false max-buffers=1 drop=true "
               if self.raw_w else "")
        try:
            self.pipeline = Gst.parse_launch(src + jpeg + raw)
        except GLib.Error as e:
            raise CameraNotFound(f"capture pipeline: {e.message}. nvv4l2camerasrc, nvvidconv and nvjpegenc come "
                                 "from the host through the NVIDIA runtime: run the container with runtime: nvidia")
        self.pipeline.get_by_name("jpeg").connect("new-sample", self.on_jpeg)
        if raw:
            self.pipeline.get_by_name("raw").connect("new-sample", self.on_raw)
        self.started = time.monotonic()
        self.last_frame = None
        self.frames = 0
        bus = self.pipeline.get_bus()
        self.pipeline.set_state(Gst.State.PLAYING)
        threading.Thread(target=self.watch_bus, args=(bus,), daemon=True).start()
        self.create_timer(1.0, self.watchdog)
        self.create_timer(10.0, self.report)

    def static_tf(self):
        # REP 103 optical frame (z forward, x right, y down) under the body frame (x forward, z up)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id, t.child_frame_id = self.base_frame, self.frame_id
        t.transform.rotation.x, t.transform.rotation.y = -0.5, 0.5
        t.transform.rotation.z, t.transform.rotation.w = -0.5, 0.5
        self.tf = StaticTransformBroadcaster(self)
        self.tf.sendTransform(t)

    def fail(self, why):
        if self.failed is None:
            self.failed = why
            self.get_logger().fatal(why)
            rclpy.shutdown()

    def watch_bus(self, bus):
        while self.failed is None and rclpy.ok():
            m = bus.timed_pop_filtered(Gst.SECOND, Gst.MessageType.ERROR | Gst.MessageType.EOS)
            if m:
                self.fail(f"capture pipeline: {m.parse_error()[0].message if m.type == Gst.MessageType.ERROR else 'end of stream'}")

    def watchdog(self):
        now = time.monotonic()
        if self.last_frame is None and now - self.started > self.ready_timeout > 0:
            self.fail(f"port {self.port}: no frame within {self.ready_timeout:g} s")
        elif self.last_frame is not None and now - self.last_frame > self.stall_timeout > 0:
            self.fail(f"port {self.port}: no frame for {now - self.last_frame:.1f} s")

    def report(self):
        if self.frames:
            self.get_logger().info(f"{self.frames / 10.0:.1f} fps")
        self.frames = 0

    def stamp(self, buf):
        # Capture time = ROS now minus how long ago (in pipeline running time) the buffer started.
        age = self.pipeline.get_clock().get_time() - self.pipeline.get_base_time() - buf.pts
        t = self.get_clock().now().nanoseconds - max(0, age)
        return t // 1_000_000_000, t % 1_000_000_000

    def on_jpeg(self, sink):
        buf = sink.emit("pull-sample").get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.OK
        msg = CompressedImage(format="jpeg")
        msg.header.stamp.sec, msg.header.stamp.nanosec = self.stamp(buf)
        msg.header.frame_id = self.frame_id
        msg.data = bytes(info.data)
        buf.unmap(info)
        self.pub_jpeg.publish(msg)
        self.info_full.header.stamp = msg.header.stamp
        if not self.pub_raw:
            self.pub_info.publish(self.info_full)
        self.last_frame = time.monotonic()
        self.frames += 1
        return Gst.FlowReturn.OK

    def on_raw(self, sink):
        buf = sink.emit("pull-sample").get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if not ok:
            return Gst.FlowReturn.OK
        bgrx = np.frombuffer(info.data, np.uint8)[: self.raw_w * self.raw_h * 4].reshape(self.raw_h, self.raw_w, 4)
        msg = Image(height=self.raw_h, width=self.raw_w, encoding="bgr8", step=self.raw_w * 3)
        msg.header.stamp.sec, msg.header.stamp.nanosec = self.stamp(buf)
        msg.header.frame_id = self.frame_id
        msg.data = np.ascontiguousarray(bgrx[:, :, :3]).tobytes()
        buf.unmap(info)
        self.pub_raw.publish(msg)
        # camera_info matches image_raw (the topic image_proc and friends pair it with)
        self.info_raw.header.stamp = msg.header.stamp
        self.pub_info.publish(self.info_raw)
        return Gst.FlowReturn.OK


def main():
    rclpy.init()
    try:
        node = GmslCamera()
    except CameraNotFound as e:
        print(f"[rammp] {e}", file=sys.stderr, flush=True)
        sys.exit(1)
    try:
        rclpy.spin(node)
    except Exception:  # shutdown from fail() while spinning
        pass
    finally:
        node.pipeline.set_state(Gst.State.NULL)
    sys.exit(1 if node.failed else 0)


if __name__ == "__main__":
    main()
