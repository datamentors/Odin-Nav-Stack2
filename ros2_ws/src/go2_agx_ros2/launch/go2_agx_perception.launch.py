"""Go2 perception + command nodes on ROS 2 (Humble or Jazzy).

  ros2 launch go2_agx_ros2 go2_agx_perception.launch.py use_sim_time:=true
      [yolo_url:=http://127.0.0.1:8750] [florence_url:=http://127.0.0.1:8740]
      [camera_frame:=camera_link] [calib_file:=/calib.yaml] [camera_info_topic:=]
      [fx:=0.0 fy:=0.0 cx:=0.0 cy:=0.0] [cloud_config:=<share>/config/cloud_status_sim.yaml] [map_name:=]
      [frame_server:=false odin_perception_dir:=/opt/odin-perception]

Starts yolo_detector, yolo_cmd_bridge, florence_relay, object_tracker (tracks + semantic map), cloud_status. The model services (YOLOv5 :8750,
Florence-2 :8740) are separate, ROS-free processes. frame_server:=true also starts the frame server :8730
from Manifold Odin-perception (its ROS 2 adapter), full resolution, so Florence-2 boxes match the depth image.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def S(name):
    """String launch argument as a string parameter (an empty value stays an empty string)."""
    return ParameterValue(LC(name), value_type=str)


def generate_launch_description():
    share = get_package_share_directory("go2_agx_ros2")
    args = [
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("yolo_url", default_value="http://127.0.0.1:8750"),
        DeclareLaunchArgument("florence_url", default_value="http://127.0.0.1:8740"),
        DeclareLaunchArgument("rgb_topic", default_value="/odin1/image/undistorted"),
        DeclareLaunchArgument("depth_topic", default_value="/odin1/depth_img_competetion"),
        DeclareLaunchArgument("camera_frame", default_value="camera_link"),
        DeclareLaunchArgument("calib_file", default_value="/calib.yaml"),
        DeclareLaunchArgument("camera_info_topic", default_value=""),
        DeclareLaunchArgument("fx", default_value="0.0"),
        DeclareLaunchArgument("fy", default_value="0.0"),
        DeclareLaunchArgument("cx", default_value="0.0"),
        DeclareLaunchArgument("cy", default_value="0.0"),
        DeclareLaunchArgument("conf_thres", default_value="0.25"),
        DeclareLaunchArgument("cloud_config", default_value=os.path.join(share, "config", "cloud_status_sim.yaml")),
        DeclareLaunchArgument("map_name", default_value=""),
        DeclareLaunchArgument("log_dir", default_value=os.path.expanduser("~/ons2/logs")),
        DeclareLaunchArgument("their_console_tmux", default_value=""),
        DeclareLaunchArgument("cmd_bridge", default_value="true",
                              description="yolo_cmd_bridge: go/follow/mission commands (it can start missions: false on the G1)"),
        DeclareLaunchArgument("cloud", default_value="true", description="cloud_status: JSON events for the cloud link"),
        DeclareLaunchArgument("florence", default_value="true", description="florence_relay (needs the Florence-2 service)"),
        DeclareLaunchArgument("lidar_depth", default_value="false",
                              description="lidar_depth: depth image from the raw lidar cloud (when the vendor depth completion is off)"),
        DeclareLaunchArgument("tracks", default_value="true", description="object_tracker: /tracks and the semantic map"),
        DeclareLaunchArgument("track_min_hits", default_value="3",
                              description="object_tracker: detections before an object counts as tracked"),
        DeclareLaunchArgument("track_min_conf", default_value="0.3",
                              description="object_tracker: detections below this confidence are not tracked"),
        DeclareLaunchArgument("track_rate_hz", default_value="2.0",
                              description="object_tracker: how often /tracks and the semantic map are published"),
        DeclareLaunchArgument("track_ttl_s", default_value="900.0",
                              description="object_tracker: seconds a tracked object stays in the map after it was last seen"),
        DeclareLaunchArgument("frame_server", default_value="false"),
        DeclareLaunchArgument("frame_server_port", default_value="8730"),
        DeclareLaunchArgument("odin_perception_dir", default_value="/opt/odin-perception"),
    ]
    sim = {"use_sim_time": ParameterValue(LC("use_sim_time"), value_type=bool)}
    cam = {
        "camera_frame": S("camera_frame"),
        "calib_file": S("calib_file"),
        "camera_info_topic": S("camera_info_topic"),
        "fx": ParameterValue(LC("fx"), value_type=float),
        "fy": ParameterValue(LC("fy"), value_type=float),
        "cx": ParameterValue(LC("cx"), value_type=float),
        "cy": ParameterValue(LC("cy"), value_type=float),
    }
    nodes = [
        Node(package="go2_agx_ros2", executable="yolo_detector", name="yolo_detector", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[sim, cam, {"yolo_url": S("yolo_url"), "rgb_topic": S("rgb_topic"),
                                    "depth_topic": S("depth_topic"),
                                    "conf_thres": ParameterValue(LC("conf_thres"), value_type=float)}]),
        Node(condition=IfCondition(LC("cmd_bridge")),
             package="go2_agx_ros2", executable="yolo_cmd_bridge", name="yolo_cmd_bridge", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[sim, {"camera_frame": S("camera_frame"), "log_dir": S("log_dir"),
                               "their_console_tmux": S("their_console_tmux")}]),
        Node(condition=IfCondition(LC("florence")),
             package="go2_agx_ros2", executable="florence_relay", name="florence_cmd_relay", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[sim, cam, {"florence_url": S("florence_url"), "depth_topic": S("depth_topic")}]),
        Node(condition=IfCondition(LC("lidar_depth")),
             package="go2_agx_ros2", executable="lidar_depth", name="lidar_depth", output="screen",
             respawn=True, respawn_delay=3.0, parameters=[{"calib_file": S("calib_file")}]),
        Node(condition=IfCondition(LC("tracks")),
             package="go2_agx_ros2", executable="object_tracker", name="object_tracker", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[sim, {"camera_frame": S("camera_frame"),
                               "min_hits": ParameterValue(LC("track_min_hits"), value_type=int),
                               "ttl_s": ParameterValue(LC("track_ttl_s"), value_type=float),
                               "min_conf": ParameterValue(LC("track_min_conf"), value_type=float),
                               "rate_hz": ParameterValue(LC("track_rate_hz"), value_type=float)}]),
        Node(condition=IfCondition(LC("cloud")),
             package="go2_agx_ros2", executable="cloud_status", name="cloud_publisher", output="screen",
             respawn=True, respawn_delay=3.0,
             parameters=[sim, {"config": S("cloud_config"), "map_name": S("map_name")}]),
        ExecuteProcess(
            condition=IfCondition(LC("frame_server")),
            cmd=["python3", "-m", "inspection_perception.adapters.ros2_capture",
                 "--raw-topic", LC("rgb_topic"), "--prefer", "raw", "--long-side", "0",
                 "--host", "0.0.0.0", "--port", LC("frame_server_port")],
            cwd=LC("odin_perception_dir"),
            additional_env={"PYTHONPATH": [LC("odin_perception_dir"), os.pathsep, os.environ.get("PYTHONPATH", "")]},
            output="screen", respawn=True, respawn_delay=3.0, name="frame_server"),
    ]
    return LaunchDescription(args + nodes)
