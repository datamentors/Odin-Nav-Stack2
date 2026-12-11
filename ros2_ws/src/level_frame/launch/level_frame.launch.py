"""Yaw-only level TF frame (odom -> odin1_level) from the Odin odometry.

    ros2 launch level_frame level_frame.launch.py [odom_topic:=/odin1/odometry] [level_frame:=odin1_level]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('odom_topic', default_value='/odin1/odometry'),
        DeclareLaunchArgument('level_frame', default_value='odin1_level'),
        Node(package='level_frame', executable='level_frame_node', name='level_frame', output='screen',
             respawn=True, respawn_delay=2.0,
             parameters=[{'odom_topic': LaunchConfiguration('odom_topic'),
                          'level_frame': LaunchConfiguration('level_frame')}]),
    ])
