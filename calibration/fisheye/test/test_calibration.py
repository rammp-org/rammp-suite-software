"""Unit tests for the fisheye calibration tools: rig config, mounts export, lens model (no ROS, GPU or COLMAP).
Run: python3 -m pytest calibration/fisheye/test"""
import importlib.util
import json
import math
import os

import numpy as np
import pytest
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
FIXTURE = os.path.join(HERE, "data", "sim_telford_01.json")  # a solved sim calibration (colmap_calib.py, refine)


def module(rel):
    spec = importlib.util.spec_from_file_location(os.path.splitext(os.path.basename(rel))[0], os.path.join(ROOT, rel))
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    return m


rig_config = module("calibrate/rig_config.py")
mounts = module("export/mounts.py")
evaluate = module("calibrate/evaluate.py")
make_masks = module("calibrate/make_masks.py")


def quat_to_mat(q):
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def write_rig(tmp_path, **changes):
    d = yaml.safe_load(open(rig_config.SIM))  # the fixture's cameras
    d.update(changes)
    p = tmp_path / "rig.yaml"
    p.write_text(yaml.safe_dump(d))
    return str(p)


# ---------------------------------------------------------------------------- rig.yaml
def test_default_rig_loads():
    rig = rig_config.load(rig_config.DEFAULT)
    assert rig.ref_camera in rig.cameras
    assert len(set(rig.cameras)) == len(rig.cameras) == 6
    assert rig.image_topic("fisheye_front_left") == "/fisheye_front_left/image_raw/compressed"
    assert rig.optical_frame("fisheye_front_left") == "fisheye_front_left_optical_frame"
    sim = rig_config.load(rig_config.SIM)
    assert sim.image_topic("A") == "/mebot/cam/A/image_raw/compressed" and sim.optical_frame("A") == "A_optical"


def test_rig_rejects_repeats_and_unknown_ref(tmp_path):
    with pytest.raises(ValueError, match="repeat"):
        rig_config.load(write_rig(tmp_path, cameras=["A", "A"], ref_camera="A"))
    with pytest.raises(ValueError, match="ref_camera"):
        rig_config.load(write_rig(tmp_path, cameras=["A", "B"], ref_camera="C"))
    with pytest.raises(ValueError, match="export_axes"):
        rig_config.load(write_rig(tmp_path, export_axes="body"))


def test_rig_env_override(tmp_path, monkeypatch):
    monkeypatch.setenv("FISHEYE_RIG", write_rig(tmp_path, cameras=["X", "Y"], ref_camera="Y"))
    assert rig_config.load().cameras == ["X", "Y"]


# ---------------------------------------------------------------------------- mounts export
@pytest.mark.parametrize("R", [np.eye(3), quat_to_mat([1, 0, 0, 0]), quat_to_mat([0, 0.6, 0, 0.8]),
                               quat_to_mat(np.array([0.3, -0.5, 0.7, -0.1]) / np.linalg.norm([0.3, -0.5, 0.7, -0.1]))])
def test_quat_round_trip(R):
    q = mounts.quat_xyzw(R)
    assert q[3] >= 0 and abs(np.linalg.norm(q) - 1) < 1e-12
    assert np.allclose(quat_to_mat(q), R, atol=1e-9)


@pytest.mark.parametrize("axes", ["optical", "link"])
def test_mounts_match_calibration(tmp_path, axes):
    rig = rig_config.load(write_rig(tmp_path, export_axes=axes,
                                    export_frame="{name}_optical" if axes == "optical" else "{name}_link"))
    calib = json.load(open(FIXTURE))
    doc = yaml.safe_load(mounts.render(calib, rig, FIXTURE))
    p = doc["mounts"]["ros__parameters"]
    assert p["transforms"] == rig.cameras
    for name in rig.cameras:
        m = p[name]
        assert set(m) == {"parent", "child", "xyz", "quat_xyzw"}
        assert m["parent"] == "base_link" and m["child"] == rig.export_frame(name)
        T = np.array(calib["cameras"][name]["base_from_optical"])
        R = quat_to_mat(m["quat_xyzw"])
        if axes == "link":
            R = R @ mounts.OPTICAL_FROM_LINK.T  # back to base_from_optical
        assert np.allclose(m["xyz"], T[:3, 3], atol=1e-6)
        assert np.allclose(R, T[:3, :3], atol=1e-7)


def test_link_axes_are_rep103():
    # a camera looking straight ahead: its link frame is base_link's axes
    base_from_optical = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    assert np.allclose(base_from_optical @ mounts.OPTICAL_FROM_LINK, np.eye(3))


def test_mounts_skip_unsolved_camera(tmp_path):
    rig = rig_config.load(rig_config.SIM)
    calib = json.load(open(FIXTURE))
    del calib["cameras"]["TN_Rear_R"]["base_from_optical"]
    names = [m[0] for m in mounts.mounts(calib, rig)]
    assert "TN_Rear_R" not in names and len(names) == len(rig.cameras) - 1


# ---------------------------------------------------------------------------- lens model and fixture
def test_kb_project_unproject_round_trip():
    fx, fy, cx, cy, k = 727.0, 728.5, 959.3, 601.2, [0.031329, -0.027551, 0.0027694, 0.0]
    th = np.radians(np.linspace(0, 95, 40))
    ph = np.radians(np.linspace(0, 350, 36))
    T, P = np.meshgrid(th, ph)
    d = np.stack([np.sin(T) * np.cos(P), np.sin(T) * np.sin(P), np.cos(T)], -1).reshape(-1, 3)
    px = evaluate.kb_project(d, fx, fy, cx, cy, k)
    back, theta = evaluate.kb_unproject(px, fx, fy, cx, cy, k)
    assert np.max(np.abs(back - d)) < 1e-3
    assert np.max(np.abs(theta - T.ravel())) < 1e-3


def test_corner_mask_follows_theta():
    k = [0.031329, -0.027551, 0.0027694, 0.0]
    m = make_masks.theta_mask(1920, 1200, 727.0, 727.0, 959.5, 599.5, k, 88.0)
    assert m[600, 960] and not m[0, 0] and not m[-1, -1]
    # the 88 deg circle (radius ~1069 px, wider than the image) cuts only the corners: find it on the diagonal
    th = math.radians(88.0)
    r = 727.0 * th * (1 + k[0] * th ** 2 + k[1] * th ** 4 + k[2] * th ** 6)
    s = np.arange(900, 1130)
    u, v = (959.5 + s * 960 / math.hypot(960, 600)).astype(int), (599.5 + s * 600 / math.hypot(960, 600)).astype(int)
    edge = s[np.nonzero(~m[np.clip(v, 0, 1199), np.clip(u, 0, 1919)])[0][0]]
    assert abs(edge - r) < 2.0


def test_fixture_rig_is_consistent():
    calib = json.load(open(FIXTURE))
    ref = calib["ref_camera"]
    Tref = np.array(calib["cameras"][ref]["base_from_optical"])
    for name, c in calib["cameras"].items():
        T = np.array(c["base_from_optical"])
        assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-9)
        cam_from_ref = np.linalg.inv(T) @ Tref
        assert np.allclose(cam_from_ref[:3, :3], np.array(c["cam_from_ref"])[:3, :3], atol=1e-6), name


# ---------------------------------------------------------------------------- design mounts
design_mounts = module("export/design_mounts.py")
SIM_DOC = "/mnt/xwing/Software/ramms-sim/doc"  # optional: the sim's mount reports, when checked out here


@pytest.mark.parametrize("layout", ["rail_tail_balanced", "rail_tail_beside"])
def test_design_mounts_are_the_rig(layout):
    rig = rig_config.load(rig_config.DEFAULT)
    m = rig_config.read_mounts(os.path.join(ROOT, "design", f"{layout}.yaml"))
    assert sorted(m) == sorted(rig.cameras)
    for name, (parent, child, T) in m.items():
        assert parent == rig.base_frame and child == rig.export_frame(name)
        assert np.allclose(T[:3, :3] @ T[:3, :3].T, np.eye(3), atol=1e-8)
        assert abs(T[2, 3] - 0.41) < 1e-9  # all lenses at one height
        assert np.sign(T[1, 3]) == (1 if name.endswith("_left") else -1)


def test_design_mounts_match_sim_optical_quats():
    """The rpy -> link -> optical chain reproduces the sim report's own base_link <- optical quaternions,
    plus the chair's roll about the optical axis (z of the optical frame)."""
    path = os.path.join(SIM_DOC, "mebot_camera_mounts_rail_tail_balanced.yaml")
    if not os.path.exists(path):
        pytest.skip("ramms-sim not checked out")
    report = yaml.safe_load(open(path))
    rig = rig_config.load(rig_config.DEFAULT)
    rig.design_mounts = os.path.join(ROOT, "design", "rail_tail_balanced.yaml")
    T = rig_config.design_base_from_optical(rig)
    for sim, cam in report["design"].items():
        c, s = math.cos(math.radians(design_mounts.CHAIR_ROLL_DEG)), math.sin(math.radians(design_mounts.CHAIR_ROLL_DEG))
        want = quat_to_mat(cam["quat_base_from_optical_xyzw"]) @ np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
        assert np.allclose(T[design_mounts.NAMES[sim]][:3, :3], want, atol=1e-6), sim
        assert np.allclose(T[design_mounts.NAMES[sim]][:3, 3], cam["xyz_m"])


@pytest.mark.parametrize("layout", ["rail_tail_balanced", "rail_tail_beside"])
def test_design_files_are_regenerated(layout):
    path = os.path.join(SIM_DOC, f"mebot_camera_mounts_{layout}.yaml")
    if not os.path.exists(path):
        pytest.skip("ramms-sim not checked out")
    text = design_mounts.render(yaml.safe_load(open(path)), layout, os.path.basename(path), design_mounts.CHAIR_ROLL_DEG)
    assert text == open(os.path.join(ROOT, "design", f"{layout}.yaml")).read()


def test_design_front_cameras_look_forward_and_down():
    rig = rig_config.load(rig_config.DEFAULT)
    T = rig_config.design_base_from_optical(rig)
    z = T["fisheye_front_left"][:3, 2]  # optical axis in base_link
    assert z[0] > 0.98 and abs(math.degrees(math.asin(-z[2])) - 10) < 1e-6
    # mounted upside down: the image's down axis (optical y) points up
    assert T["fisheye_front_left"][2, 1] > 0.98


def test_no_design_mounts(tmp_path):
    assert rig_config.design_base_from_optical(rig_config.load(write_rig(tmp_path))) == {}
