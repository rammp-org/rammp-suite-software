# TechNexion VLS-GM2 (TEVS) GMSL camera, one per container. The kernel side (drivers and device tree)
# is the host's: gmsl/README.md. This image only captures from the camera's /dev/videoN.
#
# The node is C++ (gmsl_camera_cpp/): a Python version took ~60% of a core per camera at 30 fps on
# snorlax, nearly all of it moving frames through the interpreter; this one takes ~4%.
FROM ghcr.io/rammp-org/rammp-base:2.4.0-jp6 AS base

# Stock GStreamer. NVIDIA's elements (nvv4l2camerasrc, nvvidconv, nvjpegenc) and the libraries under
# them are not installed here: the NVIDIA container runtime mounts the host's, which match the host's L4T
# and kernel (/etc/nvidia-container-runtime/host-files-for-container.d). It mounts nothing unless
# NVIDIA_VISIBLE_DEVICES is set (NVIDIA's own L4T images set it; rammp-base does not). libegl1 and
# libgles2 are the glvnd loaders: the runtime brings only NVIDIA's vendor halves
# (tegra-egl/libEGL_nvidia.so.0, 10_nvidia.json), and nvbufsurftransform needs EGL even headless
# ("Could not get EGL display connection" without them). A non-root container user also needs the host's
# render group for /dev/dri/renderD128 (--group-add <gid>, gmsl.yaml). Tested on snorlax 2026-12-02.
ENV NVIDIA_VISIBLE_DEVICES=all NVIDIA_DRIVER_CAPABILITIES=all
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
    gstreamer1.0-tools gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    libegl1 libgles2 libyaml-cpp0.7 v4l-utils \
 && rm -rf /var/lib/apt/lists/*

FROM base AS build
RUN apt-get update \
 && apt-get install -y --no-install-recommends libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev libyaml-cpp-dev \
    ros-humble-ament-cmake-gtest \
 && rm -rf /var/lib/apt/lists/*
COPY gmsl_camera_cpp /ws/src/gmsl_camera_cpp
# The lookup tests (fake sysfs and device tree) run here, so a failing one fails the image build in CI.
RUN . /opt/ros/humble/setup.sh \
 && cd /ws \
 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release \
 && colcon test --packages-select gmsl_camera_cpp --event-handlers console_direct+ \
 && colcon test-result --verbose

FROM base
COPY --from=build /ws/install/gmsl_camera_cpp/ /opt/ros/humble/
COPY gmsl.yaml /etc/rammp/gmsl/gmsl.yaml

# The whole default invocation is the entrypoint, so a bare `docker run` brings a camera up at
# /gmsl_camera/... and anything a deployment appends is an override: sheppy adds
# `--ros-args --params-file` for its `params:` block (`port` picks the camera), and a `command:` of
# `--ros-args -r __node:=fisheye_front_left` moves the topics and names the frames.
ENTRYPOINT ["/ros_entrypoint.sh", "/opt/ros/humble/lib/gmsl_camera_cpp/gmsl_camera_node", \
            "--ros-args", "--params-file", "/etc/rammp/gmsl/gmsl.yaml"]
