"""Odin1 ROS 2 driver for the Go2, headless. The driver's own launch_ROS2/odin1_ros2.launch.py also starts rviz2 and the
reprojection and overlay nodes, which the robot does not need. This one starts:

  host_sdk_sample       the driver. It ignores its config_file parameter and always reads config/control_command.yaml of
                        its source folder: start_odin_ros2.sh mounts the site config there.
  pcd2depth_ros2_node   /odin1/depth_img_competetion (1600x1296, 32FC1 metres), with the same parameters as the driver's
                        launch builds them (the config file plus the calibration the driver writes on connect).
  two static TFs        odin1_base_link -> lidar_link -> camera_link: the Odin1 optical frame that YOLO, the Florence relay
                        and cloud_status use. In ROS 1 they came from Manifold's yolo_ros tf_relay_node.py, not from the
                        driver; the values are copied from it (extrinsics measured on the Odin1 O1-N090100030, as in ROS 1).
                        odin1_base_link itself comes from the ONS2 bringup (imu -> odin1_base_link).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def _static_tf(name, parent, child, xyz, q=(0.0, 0.0, 0.0, 1.0)):
    args = ["--x", str(xyz[0]), "--y", str(xyz[1]), "--z", str(xyz[2]),
            "--qx", str(q[0]), "--qy", str(q[1]), "--qz", str(q[2]), "--qw", str(q[3]),
            "--frame-id", parent, "--child-frame-id", child]
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, arguments=args, output="log")


def generate_launch_description():
    share = get_package_share_directory("odin_ros_driver")
    with open(os.path.join(share, "config", "control_command.yaml")) as f:
        depth = yaml.safe_load(f)
    depth["calib_file_path"] = os.path.join(os.environ.get("HOME", "/root"), ".ros", "odin_ros_driver", "calib.yaml")
    return LaunchDescription([
        Node(package="odin_ros_driver", executable="host_sdk_sample", name="host_sdk_sample", output="screen"),
        Node(package="odin_ros_driver", executable="pcd2depth_ros2_node", name="pcd2depth_ros2_node", output="screen",
             parameters=[depth]),
        _static_tf("odin1_to_lidar_link", "odin1_base_link", "lidar_link", (0.00347, 0.03447, 0.02174)),
        _static_tf("lidar_link_to_camera_link", "lidar_link", "camera_link", (0.04354, -0.01748, -0.02099),
                   (-0.5063, 0.4978, -0.4978, 0.5063)),
    ])
