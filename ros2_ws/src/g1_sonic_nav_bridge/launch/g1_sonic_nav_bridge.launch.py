"""G1 navigation bridge (/cmd_vel -> SONIC planner frames).

    ros2 launch g1_sonic_nav_bridge g1_sonic_nav_bridge.launch.py                    # nothing is sent
    ros2 launch g1_sonic_nav_bridge g1_sonic_nav_bridge.launch.py sink:=zmq_pub endpoint:=tcp://127.0.0.1:5556 \
        enable_output:=true                                                            # sim: bind a PUB

The node starts DISARMED; arm with `ros2 service call /g1_sonic_nav_bridge/arm std_srvs/srv/Trigger`.
enable_output:=true is the only way frames leave the process. It never sends SONIC start/stop.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARGS = [
    ("cmd_vel_topic", "/cmd_vel", "velocity command topic (body frame)"),
    ("odom_topic", "/odin1/odometry", "odometry topic; its yaw is the measured heading"),
    ("rate_hz", "20.0", "output rate (SONIC's planner thread runs at 10 Hz, so 20 Hz halves the age of the newest command)"),
    ("enable_output", "false", "true = really send frames to the sink"),
    ("sink", "none", "none | zmq_push | zmq_pub"),
    ("endpoint", "tcp://127.0.0.1:5560", "zmq_push: connect target; zmq_pub: bind address"),
    ("speed_floor", "0.20", "m/s, SLOW_WALK minimum"),
    ("speed_cap", "0.60", "m/s, speed cap"),
    ("lateral_cap", "0.30", "m/s, cap on |vy|"),
    ("yaw_rate_cap", "0.35", "rad/s, cap on |wz|"),
    ("stale_timeout", "0.25", "s without cmd_vel -> IDLE"),
]
TYPES = {"rate_hz": float, "enable_output": bool, "speed_floor": float, "speed_cap": float,
         "lateral_cap": float, "yaw_rate_cap": float, "stale_timeout": float}


def _launch(context):
    params = {}
    for name, _default, _doc in ARGS:
        raw = LaunchConfiguration(name).perform(context)
        t = TYPES.get(name, str)
        params[name] = (raw.lower() == "true") if t is bool else t(raw)
    return [Node(package="g1_sonic_nav_bridge", executable="g1_sonic_nav_bridge",
                 name="g1_sonic_nav_bridge", output="screen", parameters=[params])]


def generate_launch_description():
    return LaunchDescription(
        [DeclareLaunchArgument(n, default_value=d, description=doc) for n, d, doc in ARGS]
        + [OpaqueFunction(function=_launch)])
