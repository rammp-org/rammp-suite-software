// One TechNexion VLS-GM2 (TEVS) GMSL camera -> ROS 2, captured and encoded on the Jetson's hardware.
//
// The C++ port of ../gmsl_camera.py, with the same parameters, topics and behaviour; the frames never
// pass through Python, which on snorlax cost ~60% of a core per camera at 30 fps.
//
// The camera is picked by GMSL `port` (0-7 = 4 * deserializer + link, gmsl/README.md), not /dev/videoN:
// video numbers follow probe order. If the port has no camera, its device-tree node would panic the
// kernel on stream-on (fewer than 4 modes), no frame arrives within `ready_timeout` s, or frames stop for
// `stall_timeout` s, the node exits 1 so sheppy shows this camera as crashed and the others keep running.
//
// Publishes, under the node's name (rename with -r __node:=fisheye_front_left):
//   ~/image_raw/compressed  sensor_msgs/CompressedImage, JPEG (NVJPG), the capture scaled by jpeg_scale
//   ~/image_raw             sensor_msgs/Image bgr8, scaled by raw_scale on the VIC (0 = off, the default)
//   ~/camera_info           for image_raw's size when it is on, else the JPEG's; equidistant (Kannala-Brandt)
//   /tf_static              <node> -> <node>_optical_frame (REP 103)
//
// Needs the NVIDIA container runtime (nvv4l2camerasrc, nvvidconv, nvjpegenc come from the host) and, as a
// non-root user, the host's render group (EGL opens /dev/dri/renderD128).

#include <gst/app/gstappsink.h>
#include <gst/gst.h>
#include <spawn.h>
#include <sys/wait.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <yaml-cpp/yaml.h>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

namespace fs = std::filesystem;
extern char **environ;

namespace {

// The carrier's two MAX96712 deserializers: their I2C controllers (gmsl/overlay.py's DES table).
const char *const DES_BUS[2] = {"3190000.i2c", "c250000.i2c"};
const char *const DT = "/proc/device-tree";
// The TEVS driver's AR0234 formats. camera_common.c picks the DT mode by the format's index in that
// list, so a node with fewer modes makes stream-on read past them and panic the kernel (gmsl/README.md).
constexpr int TEVS_FORMATS = 4;

struct CameraNotFound : std::runtime_error {
  using std::runtime_error::runtime_error;
};

std::string read_file(const fs::path &p) {
  std::ifstream f(p, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read " + p.string());
  std::ostringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

std::string trim(std::string s) {
  while (!s.empty() && (s.back() == '\n' || s.back() == '\0' || s.back() == ' ')) s.pop_back();
  return s;
}

std::vector<fs::path> sorted_entries(const fs::path &dir) {
  std::vector<fs::path> out;
  std::error_code ec;
  for (const auto &e : fs::directory_iterator(dir, ec)) out.push_back(e.path());
  std::sort(out.begin(), out.end());
  return out;
}

// Linux bus number of an SoC I2C controller ("c250000.i2c" -> 7), or -1.
int i2c_bus(const std::string &controller) {
  for (const auto &d : sorted_entries("/sys/bus/i2c/devices")) {
    const std::string n = d.filename().string();
    if (n.rfind("i2c-", 0) != 0) continue;
    try {
      if (trim(read_file(d / "name")) == controller) return std::stoi(n.substr(4));
    } catch (...) {
    }
  }
  return -1;
}

// The TEVS device-tree node serving this port, or "".
fs::path tevs_node(int port) {
  const std::string ctrl = DES_BUS[port / 4];
  const fs::path dir = fs::path(DT) / "bus@0" / ("i2c@" + ctrl.substr(0, ctrl.find('.')));
  for (const auto &node : sorted_entries(dir)) {
    if (node.filename().string().rfind("tevs@", 0) != 0) continue;
    try {
      const std::string v = read_file(node / "technexion,gmsl-des-channel");
      if (v.size() == 4) {
        const uint32_t ch = (uint8_t(v[0]) << 24) | (uint8_t(v[1]) << 16) | (uint8_t(v[2]) << 8) | uint8_t(v[3]);
        if (int(ch) == port % 4) return node;
      }
    } catch (...) {
    }
  }
  return {};
}

int mode_count(const fs::path &node) {
  int n = 0;
  for (const auto &e : sorted_entries(node))
    if (std::regex_match(e.filename().string(), std::regex("mode[0-9]+"))) ++n;
  return n;
}

struct Entity {
  std::string video, subdev;
};

// {"tevs 7-004a": {/dev/video0, /dev/v4l-subdev1}} for every TEVS camera up.
std::map<std::string, Entity> tevs_entities() {
  std::map<std::string, Entity> out;
  const std::regex re("(tevs [0-9]+-[0-9a-f]{4})");
  for (const auto &d : sorted_entries("/sys/class/video4linux")) {
    std::string name;
    try {
      name = trim(read_file(d / "name"));
    } catch (...) {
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
};

Resolved resolve(int port) {
  if (port < 0 || port > 7)
    throw CameraNotFound("port " + std::to_string(port) +
                         ": set the `port` parameter to the camera's GMSL port, 0-7 (4 * deserializer + link)");
  const auto entities = tevs_entities();
  std::string up;
  for (const auto &[k, v] : entities) up += (up.empty() ? "" : ", ") + k + " -> " + (v.video.empty() ? "?" : v.video);
  if (up.empty()) up = "none";
  const fs::path node = tevs_node(port);
  if (node.empty())
    throw CameraNotFound("port " + std::to_string(port) + ": the booted device tree has no camera on it (boot a "
                         "gmsl/build.sh tree that includes port " + std::to_string(port) + "). TEVS cameras up: " + up);
  const int modes = mode_count(node);
  if (modes < TEVS_FORMATS)
    throw CameraNotFound("port " + std::to_string(port) + ": refusing to stream: its device-tree node has " +
                         std::to_string(modes) + " sensor mode(s), the driver " + std::to_string(TEVS_FORMATS) +
                         " formats, and stream-on would read past them and panic the kernel "
                         "(nvcsi_deskew_setup). Boot a gmsl/build.sh device tree.");
  const int bus = i2c_bus(DES_BUS[port / 4]);
  char name[32];
  snprintf(name, sizeof name, "tevs %d-%04x", bus, unsigned(std::stoul(node.filename().string().substr(5), nullptr, 16)));
  const auto it = entities.find(name);
  if (it == entities.end() || it->second.video.empty())
    throw CameraNotFound("port " + std::to_string(port) + " (" + name + "): not probed: no camera on the link, or it "
                         "failed to start (gmsl/check.py on the host shows where). TEVS cameras up: " + up);
  return {it->second.video, it->second.subdev, name};
}

// Runs a program (no shell) and returns its exit status; its output goes to the container log.
int run(const std::vector<std::string> &args) {
  std::vector<char *> argv;
  for (const auto &a : args) argv.push_back(const_cast<char *>(a.c_str()));
  argv.push_back(nullptr);
  pid_t pid;
  if (posix_spawnp(&pid, argv[0], nullptr, nullptr, argv.data(), environ) != 0) return -1;
  int status = 0;
  waitpid(pid, &status, 0);
  return WIFEXITED(status) ? WEXITSTATUS(status) : -1;
}

struct Intrinsics {
  int width = 1920, height = 1200;
  double fx = 727.0, fy = 727.0, cx = 960.0, cy = 600.0;  // TechNexion S191, nominal (datasheet FOV fit)
  std::vector<double> k{0.031329, -0.027551, 0.0027694, 0.0};
};

Intrinsics load_intrinsics(const std::string &url) {
  Intrinsics in;
  if (url.empty()) return in;
  const std::string path = url.rfind("file://", 0) == 0 ? url.substr(7) : url;
  const YAML::Node c = YAML::LoadFile(path);
  const std::string model = c["distortion_model"] ? c["distortion_model"].as<std::string>() : "equidistant";
  if (model != "equidistant" && model != "fisheye" && model != "kannala_brandt")
    throw std::runtime_error(path + ": distortion_model " + model + "; this camera needs equidistant (Kannala-Brandt)");
  const auto K = c["camera_matrix"]["data"].as<std::vector<double>>();
  in.width = c["image_width"].as<int>();
  in.height = c["image_height"].as<int>();
  in.fx = K.at(0), in.fy = K.at(4), in.cx = K.at(2), in.cy = K.at(5);
  in.k = c["distortion_coefficients"]["data"].as<std::vector<double>>();
  in.k.resize(4, 0.0);
  return in;
}

sensor_msgs::msg::CameraInfo camera_info(const Intrinsics &in, int w, int h, const std::string &frame) {
  const double sx = double(w) / in.width, sy = double(h) / in.height;
  // the principal point, in pixel-centre coordinates, scales about the image edge (-0.5)
  const double fx = in.fx * sx, fy = in.fy * sy, cx = (in.cx + 0.5) * sx - 0.5, cy = (in.cy + 0.5) * sy - 0.5;
  sensor_msgs::msg::CameraInfo m;
  m.header.frame_id = frame;
  m.width = w, m.height = h;
  m.distortion_model = "equidistant";
  m.d = in.k;
  m.k = {fx, 0, cx, 0, fy, cy, 0, 0, 1};
  m.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  m.p = {fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0};
  return m;
}

int even(double v) { return std::max(2, int(std::lround(v / 2)) * 2); }

}  // namespace

class GmslCamera : public rclcpp::Node {
 public:
  GmslCamera() : Node("gmsl_camera") {
    port_ = int_param("port", -1);
    const std::string device = str_param("device", "");
    width_ = int_param("width", 1920), height_ = int_param("height", 1200), fps_ = int_param("fps", 30);
    const int quality = int_param("jpeg_quality", 75);
    const double jpeg_scale = num_param("jpeg_scale", 1.0);
    const double raw_scale = num_param("raw_scale", 0.0);
    const int max_exposure_us = int_param("max_exposure_us", 0);
    const std::string info_url = str_param("camera_info_url", "");
    base_frame_ = str_param("base_frame", "");
    frame_id_ = str_param("frame_id", "");
    if (base_frame_.empty()) base_frame_ = get_name();
    if (frame_id_.empty()) frame_id_ = std::string(get_name()) + "_optical_frame";
    ready_timeout_ = num_param("ready_timeout", 20.0);
    stall_timeout_ = num_param("stall_timeout", 5.0);

    Resolved r;
    if (!device.empty())
      r = {device, "", device};
    else
      r = resolve(port_);
    RCLCPP_INFO(get_logger(), "port %d: %s at %s, %dx%d @ %d fps", port_, r.name.c_str(), r.video.c_str(), width_,
                height_, fps_);
    if (!(jpeg_scale > 0 && jpeg_scale <= 1)) throw CameraNotFound("jpeg_scale must be in (0, 1]");

    // The VI node does not forward S_PARM: the frame rate (and exposure cap) go on the sensor's subdev.
    if (!r.subdev.empty()) {
      if (run({"v4l2-ctl", "-d", r.subdev, "--set-subdev-fps", "pad=0,fps=" + std::to_string(fps_)}) != 0)
        RCLCPP_WARN(get_logger(), "setting %d fps on %s failed", fps_, r.subdev.c_str());
      if (max_exposure_us > 0)
        for (const char *ctrl : {"ae_exposure_max", "ae_exposure_upper"})
          if (run({"v4l2-ctl", "-d", r.subdev, "-c", std::string(ctrl) + "=" + std::to_string(max_exposure_us)}) != 0)
            RCLCPP_WARN(get_logger(), "setting %s=%d on %s failed", ctrl, max_exposure_us, r.subdev.c_str());
    }

    const Intrinsics intr = load_intrinsics(info_url);
    if (info_url.empty())
      RCLCPP_WARN(get_logger(), "no camera_info_url: publishing the nominal S191 lens, not a calibration");
    jpeg_w_ = even(width_ * jpeg_scale), jpeg_h_ = even(height_ * jpeg_scale);
    if (raw_scale > 0) raw_w_ = even(width_ * raw_scale), raw_h_ = even(height_ * raw_scale);
    info_jpeg_ = camera_info(intr, jpeg_w_, jpeg_h_, frame_id_);
    if (raw_w_) info_raw_ = camera_info(intr, raw_w_, raw_h_, frame_id_);

    const auto qos = rclcpp::SensorDataQoS();
    pub_jpeg_ = create_publisher<sensor_msgs::msg::CompressedImage>("~/image_raw/compressed", qos);
    pub_info_ = create_publisher<sensor_msgs::msg::CameraInfo>("~/camera_info", qos);
    if (raw_w_) pub_raw_ = create_publisher<sensor_msgs::msg::Image>("~/image_raw", qos);
    static_tf();

    gst_init(nullptr, nullptr);
    std::ostringstream desc;
    desc << "nvv4l2camerasrc device=" << r.video << " ! video/x-raw(memory:NVMM),format=UYVY,width=" << width_
         << ",height=" << height_ << ",framerate=" << fps_ << "/1 ! tee name=t "
         // max-buffers=1 drop=true: a busy node publishes the newest frame, never one that waited in line
         << "t. ! queue max-size-buffers=1 leaky=downstream ! nvvidconv ! video/x-raw(memory:NVMM),format=I420,width="
         << jpeg_w_ << ",height=" << jpeg_h_ << " ! nvjpegenc quality=" << quality
         << " ! appsink name=jpeg sync=false max-buffers=1 drop=true ";
    if (raw_w_)
      desc << "t. ! queue max-size-buffers=1 leaky=downstream ! nvvidconv ! video/x-raw,format=BGRx,width=" << raw_w_
           << ",height=" << raw_h_ << " ! appsink name=raw sync=false max-buffers=1 drop=true ";
    GError *err = nullptr;
    pipeline_ = gst_parse_launch(desc.str().c_str(), &err);
    if (err) {
      const std::string msg = err->message;
      g_error_free(err);
      throw CameraNotFound("capture pipeline: " + msg +
                           ". nvv4l2camerasrc, nvvidconv and nvjpegenc come from the host through the NVIDIA "
                           "runtime: run the container with runtime: nvidia");
    }
    connect("jpeg", &GmslCamera::on_jpeg_cb);
    if (raw_w_) connect("raw", &GmslCamera::on_raw_cb);

    started_ = now_ns();
    gst_element_set_state(pipeline_, GST_STATE_PLAYING);
    bus_thread_ = std::thread([this] { watch_bus(); });
    watchdog_ = create_wall_timer(std::chrono::seconds(1), [this] { watchdog(); });
    report_ = create_wall_timer(std::chrono::seconds(10), [this] {
      const int n = frames_.exchange(0);
      if (n) RCLCPP_INFO(get_logger(), "%.1f fps", n / 10.0);
    });
  }

  ~GmslCamera() override { stop(); }

  void stop() {
    stopping_ = true;
    if (pipeline_) {
      gst_element_set_state(pipeline_, GST_STATE_NULL);
    }
    if (bus_thread_.joinable()) bus_thread_.join();
    if (pipeline_) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
  }

  bool failed() const { return failed_; }

 private:
  // Parameters accept an int or a double for numbers (a params file may write 1 for 1.0).
  rclcpp::ParameterValue param(const std::string &name, const rclcpp::ParameterValue &def) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.dynamic_typing = true;
    return declare_parameter(name, def, d);
  }
  double num_param(const std::string &name, double def) {
    const auto v = param(name, rclcpp::ParameterValue(def));
    return v.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER ? double(v.get<int64_t>()) : v.get<double>();
  }
  int int_param(const std::string &name, int def) {
    const auto v = param(name, rclcpp::ParameterValue(def));
    return v.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE ? int(std::lround(v.get<double>()))
                                                                     : int(v.get<int64_t>());
  }
  std::string str_param(const std::string &name, const std::string &def) {
    return param(name, rclcpp::ParameterValue(def)).get<std::string>();
  }

  static int64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
        .count();
  }

  void static_tf() {
    // REP 103 optical frame (z forward, x right, y down) under the body frame (x forward, z up)
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = base_frame_, t.child_frame_id = frame_id_;
    t.transform.rotation.x = -0.5, t.transform.rotation.y = 0.5;
    t.transform.rotation.z = -0.5, t.transform.rotation.w = 0.5;
    tf_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);
    tf_->sendTransform(t);
  }

  using SampleFn = GstFlowReturn (*)(GstAppSink *, gpointer);
  void connect(const char *name, SampleFn fn) {
    GstElement *sink = gst_bin_get_by_name(GST_BIN(pipeline_), name);
    GstAppSinkCallbacks cb{};
    cb.new_sample = fn;
    gst_app_sink_set_callbacks(GST_APP_SINK(sink), &cb, this, nullptr);
    gst_object_unref(sink);
  }
  static GstFlowReturn on_jpeg_cb(GstAppSink *s, gpointer self) { return static_cast<GmslCamera *>(self)->on_jpeg(s); }
  static GstFlowReturn on_raw_cb(GstAppSink *s, gpointer self) { return static_cast<GmslCamera *>(self)->on_raw(s); }

  // Capture time = ROS now minus how long ago (in pipeline running time) the buffer started.
  builtin_interfaces::msg::Time stamp(GstBuffer *buf) {
    int64_t age = 0;
    if (GST_BUFFER_PTS_IS_VALID(buf)) {
      if (GstClock *clock = gst_element_get_clock(pipeline_)) {
        age = int64_t(gst_clock_get_time(clock)) - int64_t(gst_element_get_base_time(pipeline_)) -
              int64_t(GST_BUFFER_PTS(buf));
        gst_object_unref(clock);
      }
    }
    return rclcpp::Time(now().nanoseconds() - std::max<int64_t>(0, age), RCL_ROS_TIME);
  }

  GstFlowReturn on_jpeg(GstAppSink *sink) {
    GstSample *sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_OK;
    GstBuffer *buf = gst_sample_get_buffer(sample);
    GstMapInfo map;
    if (buf && gst_buffer_map(buf, &map, GST_MAP_READ)) {
      auto msg = std::make_unique<sensor_msgs::msg::CompressedImage>();
      msg->header.stamp = stamp(buf);
      msg->header.frame_id = frame_id_;
      msg->format = "jpeg";
      msg->data.assign(map.data, map.data + map.size);
      gst_buffer_unmap(buf, &map);
      if (!raw_w_) {
        info_jpeg_.header.stamp = msg->header.stamp;
        pub_info_->publish(info_jpeg_);
      }
      pub_jpeg_->publish(std::move(msg));
      last_frame_ = now_ns();
      ++frames_;
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
  }

  GstFlowReturn on_raw(GstAppSink *sink) {
    GstSample *sample = gst_app_sink_pull_sample(sink);
    if (!sample) return GST_FLOW_OK;
    GstBuffer *buf = gst_sample_get_buffer(sample);
    GstMapInfo map;
    if (buf && gst_buffer_map(buf, &map, GST_MAP_READ)) {
      auto msg = std::make_unique<sensor_msgs::msg::Image>();
      msg->header.stamp = stamp(buf);
      msg->header.frame_id = frame_id_;
      msg->width = raw_w_, msg->height = raw_h_, msg->encoding = "bgr8", msg->step = raw_w_ * 3;
      const size_t n = size_t(raw_w_) * raw_h_;
      msg->data.resize(n * 3);
      if (map.size >= n * 4) {
        const uint8_t *src = map.data;
        uint8_t *dst = msg->data.data();
        for (size_t i = 0; i < n; ++i, src += 4, dst += 3) dst[0] = src[0], dst[1] = src[1], dst[2] = src[2];
      }
      gst_buffer_unmap(buf, &map);
      // camera_info matches image_raw (the topic image_proc and friends pair it with)
      info_raw_.header.stamp = msg->header.stamp;
      pub_info_->publish(info_raw_);
      pub_raw_->publish(std::move(msg));
    }
    gst_sample_unref(sample);
    return GST_FLOW_OK;
  }

  void fail(const std::string &why) {
    bool expected = false;
    if (!failed_.compare_exchange_strong(expected, true)) return;
    RCLCPP_FATAL(get_logger(), "%s", why.c_str());
    rclcpp::shutdown();
  }

  void watch_bus() {
    GstBus *bus = gst_element_get_bus(pipeline_);
    while (!stopping_ && !failed_) {
      GstMessage *m = gst_bus_timed_pop_filtered(bus, GST_SECOND,
                                                 GstMessageType(GST_MESSAGE_ERROR | GST_MESSAGE_EOS));
      if (!m) continue;
      std::string why = "end of stream";
      if (GST_MESSAGE_TYPE(m) == GST_MESSAGE_ERROR) {
        GError *e = nullptr;
        gst_message_parse_error(m, &e, nullptr);
        why = e ? e->message : "error";
        if (e) g_error_free(e);
      }
      gst_message_unref(m);
      if (!stopping_) fail("capture pipeline: " + why);
    }
    gst_object_unref(bus);
  }

  void watchdog() {
    const int64_t now = now_ns(), last = last_frame_;
    if (!last && ready_timeout_ > 0 && now - started_ > ready_timeout_ * 1e9) {
      char b[96];
      snprintf(b, sizeof b, "port %d: no frame within %g s", port_, ready_timeout_);
      fail(b);
    } else if (last && stall_timeout_ > 0 && now - last > stall_timeout_ * 1e9) {
      char b[96];
      snprintf(b, sizeof b, "port %d: no frame for %.1f s", port_, (now - last) / 1e9);
      fail(b);
    }
  }

  int port_ = -1, width_ = 0, height_ = 0, fps_ = 0, jpeg_w_ = 0, jpeg_h_ = 0, raw_w_ = 0, raw_h_ = 0;
  double ready_timeout_ = 20, stall_timeout_ = 5;
  std::string base_frame_, frame_id_;
  sensor_msgs::msg::CameraInfo info_jpeg_, info_raw_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr pub_jpeg_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr pub_info_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_raw_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> tf_;
  rclcpp::TimerBase::SharedPtr watchdog_, report_;
  GstElement *pipeline_ = nullptr;
  std::thread bus_thread_;
  std::atomic<bool> stopping_{false}, failed_{false};
  std::atomic<int64_t> last_frame_{0};
  std::atomic<int> frames_{0};
  int64_t started_ = 0;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<GmslCamera> node;
  try {
    node = std::make_shared<GmslCamera>();
  } catch (const std::exception &e) {
    fprintf(stderr, "[rammp] %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::spin(node);
  const bool failed = node->failed();
  node->stop();
  if (rclcpp::ok()) rclcpp::shutdown();
  return failed ? 1 : 0;
}
