# Odin1 ROS 2 driver (Manifold odin_ros_driver, Humble) for the Go2's Orin. No GPU needed.
# The driver is the submodule ros2_ws/src/odin_ros_driver (commit f51051f). Check it out, then build with it as the context:
#   git submodule update --init ros2_ws/src/odin_ros_driver
#   docker build -f go2_agx/ros2/driver/Dockerfile -t odin-ros2-driver:humble ros2_ws/src/odin_ros_driver
# Start it with go2_agx/ros2/driver/start_odin_ros2.sh (it mounts the site config and the headless launch file).
FROM ros:humble-ros-base-jammy
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake pkg-config libusb-1.0-0-dev libssl-dev libyaml-cpp-dev libeigen3-dev libopencv-dev libpcl-dev \
      ros-humble-cv-bridge ros-humble-image-transport ros-humble-pcl-conversions ros-humble-pcl-ros ros-humble-message-filters \
      ros-humble-tf2 ros-humble-tf2-ros ros-humble-tf2-geometry-msgs ros-humble-tf2-eigen ros-humble-tf2-sensor-msgs \
      ros-humble-ament-index-cpp ros-humble-visualization-msgs ros-humble-rosidl-default-generators ros-humble-rosidl-default-runtime \
      python3-yaml usbutils \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY . src/odin_ros_driver
# The repository has a ROS 1 and a ROS 2 manifest: package_ros2.xml is the ROS 2 one.
# MAKEFLAGS=-j2: the compiler runs out of memory with more on 8 GB.
RUN cd src/odin_ros_driver && cp package_ros2.xml package.xml \
 && cd /ws && . /opt/ros/humble/setup.sh \
 && MAKEFLAGS=-j2 colcon build --packages-select odin_ros_driver --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_SYSTEM=ROS2 2>&1 | tail -n 40 \
 && test -x install/odin_ros_driver/lib/odin_ros_driver/host_sdk_sample \
 && test -x install/odin_ros_driver/lib/odin_ros_driver/pcd2depth_ros2_node
