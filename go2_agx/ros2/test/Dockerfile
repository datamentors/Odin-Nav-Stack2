# Test image for go2_agx_ros2 (ROS 2 port of the Go2 perception/command nodes).
# Build from the repository root:
#   docker build -f go2_agx/ros2/test/Dockerfile --build-arg ROS_DISTRO=jazzy -t go2-agx-ros2-test:jazzy .
#   docker build -f go2_agx/ros2/test/Dockerfile --build-arg ROS_DISTRO=humble -t go2-agx-ros2-test:humble .
ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base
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
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
    && colcon build --packages-select nav_interfaces atomic_move go2_agx_ros2 --event-handlers console_cohesion+ \
       2>&1 | tail -n 30
COPY go2_agx/ros2/test /test
CMD ["bash", "/test/inside_test.sh"]
