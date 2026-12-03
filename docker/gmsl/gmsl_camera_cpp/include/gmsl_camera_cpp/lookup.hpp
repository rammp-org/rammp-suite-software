// Finding a GMSL camera by port, the device-tree safety check, and the lens: the parts of the node that
// need no ROS or camera, so test/test_lookup.cpp can run them on a fake sysfs and device tree.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <map>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

namespace gmsl {

namespace fs = std::filesystem;

// The carrier's two MAX96712 deserializers: their I2C controllers (gmsl/overlay.py's DES table).
inline const char *const DES_BUS[2] = {"3190000.i2c", "c250000.i2c"};
// The TEVS driver's AR0234 formats. camera_common.c picks the DT mode by the format's index in that
// list, so a node with fewer modes makes stream-on read past them and panic the kernel (gmsl/README.md).
constexpr int TEVS_FORMATS = 4;

// The camera can't be streamed: the node exits 1 with this message, without opening the device.
struct CameraNotFound : std::runtime_error {
  using std::runtime_error::runtime_error;
};

inline std::string read_file(const fs::path &p) {
  std::ifstream f(p, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read " + p.string());
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

inline std::string trim(std::string s) {
  while (!s.empty() && (s.back() == '\n' || s.back() == '\0' || s.back() == ' ')) s.pop_back();
  return s;
}

inline std::vector<fs::path> sorted_entries(const fs::path &dir) {
  std::vector<fs::path> out;
  std::error_code ec;
  for (const auto &e : fs::directory_iterator(dir, ec)) out.push_back(e.path());
  std::sort(out.begin(), out.end());
  return out;
}

// Linux bus number of an SoC I2C controller ("c250000.i2c" -> 7), or -1.
inline int i2c_bus(const std::string &controller, const fs::path &sysfs = "/sys") {
  for (const auto &d : sorted_entries(sysfs / "bus/i2c/devices")) {
    const std::string n = d.filename().string();
    if (n.rfind("i2c-", 0) != 0) continue;
    try {
      if (trim(read_file(d / "name")) == controller) return std::stoi(n.substr(4));
    } catch (const std::exception &) {
    }
  }
  return -1;
}

// The device-tree directory of a deserializer's I2C controller (/bus@0/i2c@c250000).
inline fs::path des_dir(int des, const fs::path &dt) {
  const std::string ctrl = DES_BUS[des];
  return dt / "bus@0" / ("i2c@" + ctrl.substr(0, ctrl.find('.')));
}

inline std::vector<fs::path> tevs_nodes(int des, const fs::path &dt) {
  std::vector<fs::path> out;
  for (const auto &node : sorted_entries(des_dir(des, dt)))
    if (node.filename().string().rfind("tevs@", 0) == 0) out.push_back(node);
  return out;
}

// The TEVS device-tree node serving this port, or "".
inline fs::path tevs_node(int port, const fs::path &dt = "/proc/device-tree") {
  for (const auto &node : tevs_nodes(port / 4, dt)) {
    try {
      const std::string v = read_file(node / "technexion,gmsl-des-channel");
      if (v.size() == 4) {
        const uint32_t ch = (uint32_t(uint8_t(v[0])) << 24) | (uint32_t(uint8_t(v[1])) << 16) |
                            (uint32_t(uint8_t(v[2])) << 8) | uint8_t(v[3]);
        if (int(ch) == port % 4) return node;
      }
    } catch (const std::exception &) {
    }
  }
  return {};
}

inline int mode_count(const fs::path &node) {
  static const std::regex mode("mode[0-9]+");
  int n = 0;
  for (const auto &e : sorted_entries(node))
    if (std::regex_match(e.filename().string(), mode)) ++n;
  return n;
}

inline std::string too_few_modes(const std::string &what, const fs::path &node, int modes) {
  return what + ": refusing to stream: device-tree node " + node.string() + " has " + std::to_string(modes) +
         " sensor mode(s), the driver " + std::to_string(TEVS_FORMATS) +
         " formats, and stream-on would read past them and panic the kernel (nvcsi_deskew_setup). Boot a "
         "gmsl/build.sh device tree.";
}

// Throws if any TEVS node in the booted tree would panic on stream-on. For `device`, where the node
// behind the path isn't looked up.
inline void check_all_modes(const std::string &what, const fs::path &dt = "/proc/device-tree") {
  for (int des = 0; des < 2; ++des)
    for (const auto &node : tevs_nodes(des, dt))
      if (const int modes = mode_count(node); modes < TEVS_FORMATS) throw CameraNotFound(too_few_modes(what, node, modes));
}

struct Entity {
  std::string video, subdev;
};

// {"tevs 7-004a": {/dev/video0, /dev/v4l-subdev1}} for every TEVS camera up.
inline std::map<std::string, Entity> tevs_entities(const fs::path &sysfs = "/sys") {
  static const std::regex re("(tevs [0-9]+-[0-9a-f]{4})");
  std::map<std::string, Entity> out;
  for (const auto &d : sorted_entries(sysfs / "class/video4linux")) {
    std::string name;
    try {
      name = trim(read_file(d / "name"));
    } catch (const std::exception &) {
      continue;
    }
    std::smatch m;
    if (!std::regex_search(name, m, re)) continue;
    const std::string base = d.filename().string();
    (base.rfind("video", 0) == 0 ? out[m[1]].video : out[m[1]].subdev) = "/dev/" + base;
  }
  return out;
}

struct Resolved {
  std::string video, subdev, name;
  bool operator==(const Resolved &o) const { return video == o.video && subdev == o.subdev && name == o.name; }
};

// The camera on a GMSL port: its /dev/videoN, sensor subdev and driver name. Throws CameraNotFound when
// the port is out of range, not in the booted device tree, unsafe to stream, or not probed.
inline Resolved resolve(int port, const fs::path &sysfs = "/sys", const fs::path &dt = "/proc/device-tree") {
  const std::string what = "port " + std::to_string(port);
  if (port < 0 || port > 7)
    throw CameraNotFound(what + ": set the `port` parameter to the camera's GMSL port, 0-7 (4 * deserializer + link)");
  const auto entities = tevs_entities(sysfs);
  std::string up;
  for (const auto &[k, v] : entities) up += (up.empty() ? "" : ", ") + k + " -> " + (v.video.empty() ? "?" : v.video);
  if (up.empty()) up = "none";
  const fs::path node = tevs_node(port, dt);
  if (node.empty())
    throw CameraNotFound(what + ": the booted device tree has no camera on it (boot a gmsl/build.sh tree that "
                         "includes port " + std::to_string(port) + "). TEVS cameras up: " + up);
  if (const int modes = mode_count(node); modes < TEVS_FORMATS) throw CameraNotFound(too_few_modes(what, node, modes));
  char name[32];
  snprintf(name, sizeof name, "tevs %d-%04lx", i2c_bus(DES_BUS[port / 4], sysfs),
           std::stoul(node.filename().string().substr(5), nullptr, 16));
  const auto it = entities.find(name);
  if (it == entities.end() || it->second.video.empty())
    throw CameraNotFound(what + " (" + name + "): not probed: no camera on the link, or it failed to start "
                         "(gmsl/check.py on the host shows where). TEVS cameras up: " + up);
  return {it->second.video, it->second.subdev, name};
}

// A camera that failed after stream-on (stalled, pipeline error, no first frame) is refused until the
// host reboots. A failed stream-on can leave NVIDIA's VI channel holding freed buffers, and the next
// stream-on on it panicked the Jetson (rammp-suite-software#22). The marker lives in /dev/shm, a tmpfs
// (empty after a reboot) that the container shares with the host (`ipc: host`), so a new container
// sees it too. `key` is "port5", or the device's name for `device`.
inline const char *const FAILED_DIR = "/dev/shm/rammp-gmsl";

inline fs::path failed_marker(const std::string &key, const fs::path &dir = FAILED_DIR) {
  return dir / (key + ".failed");
}

inline void mark_failed(const std::string &key, const std::string &why, const fs::path &dir = FAILED_DIR) {
  std::error_code ec;
  fs::create_directories(dir, ec);
  std::ofstream(failed_marker(key, dir)) << why << "\n";
}

// Throws if `key` failed earlier in this boot.
inline void check_not_failed(const std::string &key, const fs::path &dir = FAILED_DIR) {
  const fs::path m = failed_marker(key, dir);
  if (!fs::exists(m)) return;
  std::string why;
  try {
    why = trim(read_file(m));
  } catch (const std::exception &) {
  }
  throw CameraNotFound(key + " failed earlier in this boot (" + why + "), and streaming it again can panic the "
                       "Jetson: refusing. Check the camera (gmsl/check.py --links on the host), then reboot the "
                       "Jetson, which clears " + m.string() + ". Only if the failure was configuration, not the "
                       "camera (e.g. EGL: the render group), delete that file instead.");
}

struct Intrinsics {
  int width = 1920, height = 1200;
  double fx = 727.0, fy = 727.0, cx = 960.0, cy = 600.0;  // TechNexion S191, nominal (datasheet FOV fit)
  std::vector<double> k{0.031329, -0.027551, 0.0027694, 0.0};
};

// A ROS camera_calibration yaml (equidistant, 4 coefficients), or the nominal S191 lens for "".
inline Intrinsics load_intrinsics(const std::string &url) {
  Intrinsics in;
  if (url.empty()) return in;
  const std::string path = url.rfind("file://", 0) == 0 ? url.substr(7) : url;
  const YAML::Node c = YAML::LoadFile(path);
  const std::string model = c["distortion_model"] ? c["distortion_model"].as<std::string>() : "equidistant";
  if (model != "equidistant" && model != "fisheye" && model != "kannala_brandt")
    throw CameraNotFound(path + ": distortion_model " + model + "; this camera needs equidistant (Kannala-Brandt)");
  const auto K = c["camera_matrix"]["data"].as<std::vector<double>>();
  in.width = c["image_width"].as<int>();
  in.height = c["image_height"].as<int>();
  in.fx = K.at(0), in.fy = K.at(4), in.cx = K.at(2), in.cy = K.at(5);
  in.k = c["distortion_coefficients"]["data"].as<std::vector<double>>();
  in.k.resize(4, 0.0);
  return in;
}

// Throws unless a w x h capture has the intrinsics' aspect ratio. Another aspect (1920x1080 or 640x480
// against 1920x1200) is a different field of view, which no per-axis scale of fx, fy, cx, cy describes.
// 1% covers the even-pixel rounding of jpeg_scale and raw_scale.
inline void check_aspect(const Intrinsics &in, int w, int h) {
  if (std::abs(double(w) * in.height / (double(h) * in.width) - 1.0) > 0.01) {
    char b[256];
    snprintf(b, sizeof b,
             "a %dx%d capture has a different aspect ratio from the intrinsics' %dx%d, so its camera_info would "
             "be wrong: capture at %dx%d (or a scale of it) or calibrate at this size",
             w, h, in.width, in.height, in.width, in.height);
    throw CameraNotFound(b);
  }
}

struct Pinhole {
  double fx, fy, cx, cy;
};

// The intrinsics for the same view scaled to w x h. The principal point, in pixel-centre coordinates,
// scales about the image edge (-0.5).
inline Pinhole scaled(const Intrinsics &in, int w, int h) {
  check_aspect(in, w, h);
  const double sx = double(w) / in.width, sy = double(h) / in.height;
  return {in.fx * sx, in.fy * sy, (in.cx + 0.5) * sx - 0.5, (in.cy + 0.5) * sy - 0.5};
}

}  // namespace gmsl
