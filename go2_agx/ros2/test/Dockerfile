# Test images for go2_agx_ros2 (ROS 2 port of the Go2 perception/command nodes, safety gate) and go2_leg_bridge.
# Two stages, always name one with --target. test comes first: the classic (non-BuildKit) builder builds every
# stage up to the target, so --target test never touches the arm64-only sdk stage.
# Build from the repository root (go2_agx/ros2/test/run_test.sh does all of this):
#   test: the nodes and the fake-SDK leg bridge, run with inside_test.sh; any host, Jazzy or Humble
#     docker build -f go2_agx/ros2/test/Dockerfile --target test --build-arg ROS_DISTRO=humble -t go2-agx-ros2-test:humble .
#   sdk: go2_leg_bridge against the REAL Unitree SDK2 (aarch64 libraries: build it on arm64, e.g. the Go2's Orin);
#     smoke-tested without a robot (--network none, enable_motion false: no motion call is made)
#     docker build -f go2_agx/ros2/test/Dockerfile --target sdk --build-arg ROS_DISTRO=humble -t go2-leg-bridge-sdk:humble .
#     docker run --rm --network none go2-leg-bridge-sdk:humble
ARG ROS_DISTRO=jazzy

FROM ros:${ROS_DISTRO}-ros-base AS test
ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-${ROS_DISTRO}-vision-msgs ros-${ROS_DISTRO}-cv-bridge ros-${ROS_DISTRO}-tf2-ros \
      ros-${ROS_DISTRO}-tf2-geometry-msgs ros-${ROS_DISTRO}-visualization-msgs ros-${ROS_DISTRO}-rosbridge-server \
      python3-opencv python3-numpy python3-yaml python3-pytest python3-websocket python3-pil git curl \
    && rm -rf /var/lib/apt/lists/*
# Manifold Odin-perception (Apache-2.0): its ROS 2 frame server (adapters/ros2_capture.py) is the :8730 server
ARG ODIN_PERCEPTION_REV=9bc24a0
RUN git clone -q --depth 1 https://github.com/ManifoldTechLtd/Odin-perception.git /opt/odin-perception \
    && test "$(git -C /opt/odin-perception rev-parse --short=7 HEAD)" = "${ODIN_PERCEPTION_REV}"
WORKDIR /ws
COPY ros2_ws/src/nav_interfaces src/nav_interfaces
COPY ros2_ws/src/atomic_move src/atomic_move
COPY ros2_ws/src/go2_agx_ros2 src/go2_agx_ros2
COPY ros2_ws/src/go2_leg_bridge src/go2_leg_bridge
# go2_leg_bridge without Unitree SDK2: only the fake-SDK node (the real one: stage sdk).
# MAKEFLAGS=-j2: the compiler runs out of memory in an 8 GB Docker VM with more.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && MAKEFLAGS=-j2 colcon build --packages-select nav_interfaces atomic_move go2_agx_ros2 go2_leg_bridge \
       --event-handlers console_cohesion+ 2>&1 | tail -n 30 \
    && test -x install/go2_leg_bridge/lib/go2_leg_bridge/go2_leg_bridge_fake
COPY go2_agx/ros2/test /test
CMD ["bash", "/test/inside_test.sh"]

FROM ros:${ROS_DISTRO}-ros-base AS sdk
ARG ROS_DISTRO
ENV DEBIAN_FRONTEND=noninteractive
# rmw_cyclonedds_cpp is installed on purpose: it puts a second libddsc.so.0 in /opt/ros/<distro>/lib, the clash
# the node's DT_RPATH must win (checked in sdk_smoke.sh).
RUN apt-get update && apt-get install -y --no-install-recommends git cmake build-essential binutils \
      ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
# github.com/unitreerobotics/unitree_sdk2 (BSD-3-Clause), pinned
ARG UNITREE_SDK2_REV=b7fec60
RUN git clone -q https://github.com/unitreerobotics/unitree_sdk2.git /tmp/unitree_sdk2 \
    && git -C /tmp/unitree_sdk2 checkout -q ${UNITREE_SDK2_REV} \
    && cmake -S /tmp/unitree_sdk2 -B /tmp/unitree_sdk2/build -DBUILD_EXAMPLES=OFF \
       -DCMAKE_INSTALL_PREFIX=/opt/unitree_robotics \
    && cmake --build /tmp/unitree_sdk2/build --target install -j2 \
    && rm -rf /tmp/unitree_sdk2
WORKDIR /ws
COPY ros2_ws/src/go2_leg_bridge src/go2_leg_bridge
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && MAKEFLAGS=-j2 colcon build --packages-select go2_leg_bridge --cmake-args -DGO2_LEG_BRIDGE_REQUIRE_SDK=ON \
       --event-handlers console_cohesion+ 2>&1 | tail -n 30 \
    && test -x install/go2_leg_bridge/lib/go2_leg_bridge/go2_leg_bridge_node
COPY go2_agx/ros2/test/sdk_smoke.sh /test/sdk_smoke.sh
CMD ["bash", "/test/sdk_smoke.sh"]
