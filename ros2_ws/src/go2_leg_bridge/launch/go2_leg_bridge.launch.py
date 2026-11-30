"""Go2 leg bridge (ROS 2 port of ROS 1 unitree_control.launch, node vel_to_sdk).

    ros2 launch go2_leg_bridge go2_leg_bridge.launch.py                      # connects, never moves
    ros2 launch go2_leg_bridge go2_leg_bridge.launch.py enable_motion:=true  # STANDS UP and walks on /cmd_vel
    ros2 launch go2_leg_bridge go2_leg_bridge.launch.py fake:=true enable_motion:=true fake_call_log:=/tmp/calls.log

enable_motion:=true is the ROS 2 form of ons2_start.sh --with-bridge. Limits and timeout defaults are
robots/go2/robot.yaml bridge.common (0.625 m/s, 0.875 rad/s, 0.5 s).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGS = [
    ("enable_motion", "false", "true = stand up and walk on cmd_vel (ROS 1: --with-bridge). Remote in hand."),
    ("fake", "false", "true = fake Unitree SDK (nothing moves; calls written to fake_call_log)"),
    ("fake_call_log", "", "fake only: file that receives one line per SDK call"),
    ("cmd_vel_topic", "/cmd_vel", "velocity command topic"),
    ("max_linear_vel", "0.625", "m/s, clamp for |linear.x| and |linear.y|"),
    ("max_angular_vel", "0.875", "rad/s, clamp for |angular.z|"),
    ("cmd_vel_timeout", "0.5", "s without cmd_vel before Move(0,0,0)"),
    ("stand_on_start", "true", "StandUp + BalanceStand at start (with enable_motion)"),
    ("sit_on_stop", "true", "StandDown after StopMove on clean stop (with enable_motion)"),
    ("free_walk", "true", "FreeWalk (AI walk) after standing"),
    ("free_avoid", "false", "Unitree's own obstacle avoidance (ROS 1: off)"),
    ("settle_sec", "1.0", "pause after StandUp and after BalanceStand"),
    ("network_interface", "auto", "robot NIC; auto = UNITREE_NETWORK_INTERFACE, 192.168.123.x, eth0, eth10"),
    ("sdk_timeout_sec", "10.0", "SportClient RPC timeout (ROS 1: 10 s)"),
    ("respawn", "true", "restart after a crash (ROS 1: respawn=true, 3 s); a restart stands up again"),
]

TYPES = {"enable_motion": bool, "stand_on_start": bool, "sit_on_stop": bool, "free_walk": bool,
         "free_avoid": bool, "max_linear_vel": float, "max_angular_vel": float, "cmd_vel_timeout": float,
         "settle_sec": float, "sdk_timeout_sec": float, "cmd_vel_topic": str, "network_interface": str,
         "fake_call_log": str}


def _true(context, name):
    return LaunchConfiguration(name).perform(context).strip().lower() in ("1", "true", "yes")


def _node(context, *_args, **_kwargs):
    params = {k: ParameterValue(LaunchConfiguration(k), value_type=t) for k, t in TYPES.items()}
    return [Node(
        package="go2_leg_bridge",
        executable="go2_leg_bridge_fake" if _true(context, "fake") else "go2_leg_bridge_node",
        name="vel_to_sdk",
        output="screen",
        parameters=[params],
        respawn=_true(context, "respawn"),
        respawn_delay=3.0,
        # launch sends SIGINT first; give StopMove + StandDown time before SIGTERM/SIGKILL.
        sigterm_timeout="30",
    )]


def generate_launch_description():
    decl = [DeclareLaunchArgument(n, default_value=d, description=h) for n, d, h in ARGS]
    return LaunchDescription(decl + [OpaqueFunction(function=_node)])
