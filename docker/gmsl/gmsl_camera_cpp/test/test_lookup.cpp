// Port lookup, the device-tree safety check and lens scaling, on a fake sysfs and device tree (no ROS
// or camera needed). Built and run in the image build (Dockerfile), or: colcon test --packages-select
// gmsl_camera_cpp.
#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>

#include "gmsl_camera_cpp/lookup.hpp"

namespace fs = std::filesystem;
using gmsl::CameraNotFound;

namespace {

void write(const fs::path &p, const std::string &data) {
  fs::create_directories(p.parent_path());
  std::ofstream(p, std::ios::binary) << data;
}

std::string be32(uint32_t v) {
  return {char(v >> 24), char((v >> 16) & 0xff), char((v >> 8) & 0xff), char(v & 0xff)};
}

// The message of the CameraNotFound that f throws, or "" if it throws nothing.
template <class F>
std::string error_of(F f) {
  try {
    f();
  } catch (const CameraNotFound &e) {
    return e.what();
  }
  return "";
}

// One camera: deserializer 1 link B (port 5), tevs@4a on i2c-7, probed as /dev/video0.
class Robot : public ::testing::Test {
 protected:
  void SetUp() override {
    char tmpl[] = "/tmp/gmsl_lookup_XXXXXX";
    root_ = mkdtemp(tmpl);
    sysfs_ = root_ / "sys", dt_ = root_ / "dt";
    write(sysfs_ / "bus/i2c/devices/i2c-3/name", "3190000.i2c\n");
    write(sysfs_ / "bus/i2c/devices/i2c-7/name", "c250000.i2c\n");
    write(sysfs_ / "bus/i2c/devices/i2c-9/name", "i2c-7-mux (chan_id 1)\n");
    camera(1, "4a", 1, 4);
    write(sysfs_ / "class/video4linux/video0/name", "vi-output, tevs 7-004a\n");
    write(sysfs_ / "class/video4linux/v4l-subdev0/name", "13e00000.host1x:nvcsi@15a00000-\n");
    write(sysfs_ / "class/video4linux/v4l-subdev1/name", "tevs 7-004a\n");
  }
  void TearDown() override { fs::remove_all(root_); }

  // A TEVS device-tree node on deserializer `des` serving `link`, with `modes` sensor modes.
  void camera(int des, const std::string &addr, int link, int modes) {
    const fs::path node = gmsl::des_dir(des, dt_) / ("tevs@" + addr);
    write(node / "technexion,gmsl-des-channel", be32(link));
    for (int m = 0; m < modes; ++m) write(node / ("mode" + std::to_string(m)) / "num_lanes", "4");
  }

  fs::path root_, sysfs_, dt_;
};

TEST_F(Robot, PortFiveIsTheCameraUp) {
  EXPECT_EQ(gmsl::resolve(5, sysfs_, dt_), (gmsl::Resolved{"/dev/video0", "/dev/v4l-subdev1", "tevs 7-004a"}));
}

TEST_F(Robot, PortNotInDeviceTree) {
  const auto e = error_of([&] { gmsl::resolve(4, sysfs_, dt_); });
  EXPECT_NE(e.find("no camera on it"), std::string::npos) << e;
  EXPECT_NE(e.find("tevs 7-004a -> /dev/video0"), std::string::npos) << e;
}

TEST_F(Robot, PortInDeviceTreeButNotProbed) {
  camera(0, "4a", 0, 4);  // gmsl/overlay.py: link A of deserializer 0 is tevs@4a on i2c@3190000
  const auto e = error_of([&] { gmsl::resolve(0, sysfs_, dt_); });
  EXPECT_NE(e.find("port 0 (tevs 3-004a): not probed"), std::string::npos) << e;
}

TEST_F(Robot, VideoNumbersFollowProbeOrderNotPorts) {
  camera(1, "4b", 2, 4);
  // port 6 probed first and took video0; port 5 is now video1
  write(sysfs_ / "class/video4linux/video0/name", "vi-output, tevs 7-004b\n");
  write(sysfs_ / "class/video4linux/video1/name", "vi-output, tevs 7-004a\n");
  EXPECT_EQ(gmsl::resolve(5, sysfs_, dt_).video, "/dev/video1");
  EXPECT_EQ(gmsl::resolve(6, sysfs_, dt_).video, "/dev/video0");
}

// The gm8 tree: one mode per camera. Streaming it panicked the kernel twice on 2026-12-02.
TEST_F(Robot, TooFewModesRefusesToStream) {
  fs::remove_all(gmsl::des_dir(1, dt_) / "tevs@4a");
  camera(1, "4a", 1, 1);
  const auto e = error_of([&] { gmsl::resolve(5, sysfs_, dt_); });
  EXPECT_NE(e.find("refusing to stream"), std::string::npos) << e;
  EXPECT_NE(e.find("has 1 sensor mode"), std::string::npos) << e;
}

// `device` skips the port lookup, so every node is checked: one bad one refuses them all.
TEST_F(Robot, DeviceChecksEveryNode) {
  EXPECT_EQ(error_of([&] { gmsl::check_all_modes("/dev/video0", dt_); }), "");
  camera(0, "4b", 1, 1);
  const auto e = error_of([&] { gmsl::check_all_modes("/dev/video0", dt_); });
  EXPECT_NE(e.find("i2c@3190000/tevs@4b has 1 sensor mode"), std::string::npos) << e;
}

TEST(Lookup, BadPort) {
  EXPECT_NE(error_of([] { gmsl::resolve(8); }).find("0-7"), std::string::npos);
  EXPECT_NE(error_of([] { gmsl::resolve(-1); }).find("0-7"), std::string::npos);
}

TEST(Lens, NominalScalesWithTheImage) {
  const auto in = gmsl::load_intrinsics("");
  const auto full = gmsl::scaled(in, 1920, 1200);
  EXPECT_DOUBLE_EQ(full.fx, 727.0);
  EXPECT_DOUBLE_EQ(full.cx, 960.0);
  EXPECT_DOUBLE_EQ(full.cy, 600.0);
  const auto half = gmsl::scaled(in, 960, 600);
  EXPECT_DOUBLE_EQ(half.fx, 363.5);
  EXPECT_DOUBLE_EQ(half.fy, 363.5);
  EXPECT_DOUBLE_EQ(half.cx, 479.75);
  EXPECT_DOUBLE_EQ(half.cy, 299.75);
  EXPECT_NO_THROW(gmsl::scaled(in, 1280, 800));  // jpeg_scale 0.667, rounded to even pixels
  EXPECT_NO_THROW(gmsl::scaled(in, 634, 396));   // jpeg_scale 0.33: 0.06% off after rounding
}

// 1920x1080 and 640x480 are other fields of view: no scale of the 1920x1200 lens describes them.
TEST(Lens, OtherAspectRatioIsRefused) {
  const auto in = gmsl::load_intrinsics("");
  for (auto [w, h] : {std::pair{1920, 1080}, {1280, 720}, {640, 480}}) {
    const auto e = error_of([&, w = w, h = h] { gmsl::scaled(in, w, h); });
    EXPECT_NE(e.find("different aspect ratio"), std::string::npos) << w << "x" << h << ": " << e;
  }
}

TEST_F(Robot, CalibrationFile) {
  write(root_ / "cal.yaml",
        "image_width: 1920\nimage_height: 1200\ncamera_name: fisheye_front_left\n"
        "camera_matrix: {rows: 3, cols: 3, data: [730.1, 0, 955.2, 0, 729.8, 603.4, 0, 0, 1]}\n"
        "distortion_model: equidistant\n"
        "distortion_coefficients: {rows: 1, cols: 4, data: [0.03, -0.02, 0.003, 0.0]}\n");
  const auto in = gmsl::load_intrinsics("file://" + (root_ / "cal.yaml").string());
  EXPECT_DOUBLE_EQ(in.fx, 730.1);
  EXPECT_DOUBLE_EQ(in.fy, 729.8);
  EXPECT_DOUBLE_EQ(in.cx, 955.2);
  EXPECT_DOUBLE_EQ(in.cy, 603.4);
  EXPECT_EQ(in.k, (std::vector<double>{0.03, -0.02, 0.003, 0.0}));
}

TEST_F(Robot, PinholeCalibrationIsRefused) {
  write(root_ / "cal.yaml",
        "image_width: 1920\nimage_height: 1200\ncamera_matrix: {data: [1, 0, 0, 0, 1, 0, 0, 0, 1]}\n"
        "distortion_model: plumb_bob\ndistortion_coefficients: {data: [0, 0, 0, 0, 0]}\n");
  const auto e = error_of([&] { gmsl::load_intrinsics((root_ / "cal.yaml").string()); });
  EXPECT_NE(e.find("equidistant"), std::string::npos) << e;
}

// A camera that failed after stream-on stays refused (until a reboot empties /dev/shm); others don't.
TEST_F(Robot, FailedCameraIsRefusedUntilReboot) {
  const fs::path dir = root_ / "shm";
  EXPECT_EQ(error_of([&] { gmsl::check_not_failed("port5", dir); }), "");
  gmsl::mark_failed("port5", "port 5: no frame for 5.0 s", dir);
  const auto e = error_of([&] { gmsl::check_not_failed("port5", dir); });
  EXPECT_NE(e.find("port5 failed earlier in this boot (port 5: no frame for 5.0 s)"), std::string::npos) << e;
  EXPECT_NE(e.find("reboot"), std::string::npos) << e;
  EXPECT_EQ(error_of([&] { gmsl::check_not_failed("port4", dir); }), "");
}

}  // namespace
