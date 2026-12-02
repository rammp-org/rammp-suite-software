"""Port lookup and lens scaling on a fake sysfs and device tree (no ROS or camera needed).
Run: python3 -m pytest docker/gmsl/test"""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import gmsl_lookup as gl  # noqa: E402


def write(path, data):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
        f.write(data if isinstance(data, bytes) else data.encode())


@pytest.fixture
def robot(tmp_path):
    """snorlax on the gm2 tree today: one camera, deserializer 1 link B (port 5), tevs@4a on i2c-7."""
    sysfs, dt = tmp_path / "sys", tmp_path / "dt"
    for n, ctrl in [(3, "3190000.i2c"), (7, "c250000.i2c"), (9, "i2c-7-mux (chan_id 1)")]:
        write(f"{sysfs}/bus/i2c/devices/i2c-{n}/name", ctrl + "\n")
    write(f"{dt}/bus@0/i2c@c250000/tevs@4a/technexion,gmsl-des-channel", (1).to_bytes(4, "big"))
    for m in range(6):  # the gm2 tree's six modes
        write(f"{dt}/bus@0/i2c@c250000/tevs@4a/mode{m}/num_lanes", "4")
    write(f"{sysfs}/class/video4linux/video0/name", "vi-output, tevs 7-004a\n")
    write(f"{sysfs}/class/video4linux/v4l-subdev0/name", "13e00000.host1x:nvcsi@15a00000-\n")
    write(f"{sysfs}/class/video4linux/v4l-subdev1/name", "tevs 7-004a\n")
    return str(sysfs), str(dt)


def test_port_5_is_the_camera_up_today(robot):
    sysfs, dt = robot
    assert gl.resolve(5, sysfs, dt) == ("/dev/video0", "/dev/v4l-subdev1", "tevs 7-004a")


def test_port_not_in_device_tree(robot):
    sysfs, dt = robot
    with pytest.raises(gl.CameraNotFound, match="no camera on it.*tevs 7-004a -> /dev/video0"):
        gl.resolve(4, sysfs, dt)


def test_port_in_device_tree_but_not_probed(robot):
    sysfs, dt = robot
    # gmsl/overlay.py's addressing: link A of deserializer 0 is tevs@4a on i2c@3190000
    write(f"{dt}/bus@0/i2c@3190000/tevs@4a/technexion,gmsl-des-channel", (0).to_bytes(4, "big"))
    for m in range(4):
        write(f"{dt}/bus@0/i2c@3190000/tevs@4a/mode{m}/num_lanes", "4")
    with pytest.raises(gl.CameraNotFound, match=r"port 0 \(tevs 3-004a\): not probed"):
        gl.resolve(0, sysfs, dt)


def test_video_numbers_follow_probe_order_not_ports(robot):
    sysfs, dt = robot
    write(f"{dt}/bus@0/i2c@c250000/tevs@4b/technexion,gmsl-des-channel", (2).to_bytes(4, "big"))
    for m in range(4):
        write(f"{dt}/bus@0/i2c@c250000/tevs@4b/mode{m}/num_lanes", "4")
    # port 6 probed first and took video0; port 5 is now video1
    write(f"{sysfs}/class/video4linux/video0/name", "vi-output, tevs 7-004b\n")
    write(f"{sysfs}/class/video4linux/video1/name", "vi-output, tevs 7-004a\n")
    assert gl.resolve(5, sysfs, dt)[0] == "/dev/video1"
    assert gl.resolve(6, sysfs, dt)[0] == "/dev/video0"


def test_too_few_modes_refuses_to_stream(robot):
    """The gm8 tree: one mode per camera. Streaming it panicked the kernel twice on 2026-12-02."""
    sysfs, dt = robot
    import shutil
    for m in range(1, 6):
        shutil.rmtree(f"{dt}/bus@0/i2c@c250000/tevs@4a/mode{m}")
    with pytest.raises(gl.CameraNotFound, match="refusing to stream.*1 sensor mode"):
        gl.resolve(5, sysfs, dt)


def test_bad_port():
    with pytest.raises(gl.CameraNotFound, match="0-7"):
        gl.resolve(8)


def test_nominal_lens_scales_with_the_image():
    intr = gl.load_intrinsics("")
    assert gl.scaled(intr, 1920, 1200) == (727.0, 727.0, 960.0, 600.0)
    fx, fy, cx, cy = gl.scaled(intr, 960, 600)
    assert (fx, fy) == (363.5, 363.5)
    assert (cx, cy) == pytest.approx((479.75, 299.75))


def test_calibration_file(tmp_path):
    f = tmp_path / "cal.yaml"
    f.write_text("image_width: 1920\nimage_height: 1200\ncamera_name: fisheye_front_left\n"
                 "camera_matrix: {rows: 3, cols: 3, data: [730.1, 0, 955.2, 0, 729.8, 603.4, 0, 0, 1]}\n"
                 "distortion_model: equidistant\n"
                 "distortion_coefficients: {rows: 1, cols: 4, data: [0.03, -0.02, 0.003, 0.0]}\n")
    intr = gl.load_intrinsics(f"file://{f}")
    assert (intr["fx"], intr["fy"], intr["cx"], intr["cy"]) == (730.1, 729.8, 955.2, 603.4)
    assert intr["k"] == [0.03, -0.02, 0.003, 0.0]


def test_pinhole_calibration_is_refused(tmp_path):
    f = tmp_path / "cal.yaml"
    f.write_text("image_width: 1920\nimage_height: 1200\n"
                 "camera_matrix: {data: [1, 0, 0, 0, 1, 0, 0, 0, 1]}\ndistortion_model: plumb_bob\n"
                 "distortion_coefficients: {data: [0, 0, 0, 0, 0]}\n")
    with pytest.raises(ValueError, match="equidistant"):
        gl.load_intrinsics(str(f))
