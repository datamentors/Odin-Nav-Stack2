#!/usr/bin/env python3
"""ROS 2 SafetyGate (port of ros_ws/scripts/ons2_safety_gate_ros1.py; node name ons2_safety_gate).

Odometry, lidar scan or TF map->base_link quiet for 3 s (after a 10 s start-up grace) ->
  /neupan/stop (std_msgs/Empty), /sru/cmd_vel_enable false (latched), /waypoint_manager/cancel
  (std_srvs/Trigger), then zero /cmd_vel at 20 Hz until all three streams are back.
The rule itself is in logic/safety_gate.py.
"""
import os
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from .logic.safety_gate import GRACE_SEC, STALE_SEC, ZERO_HZ, GateRule
from .rosutil import LATCHED, RELIABLE_1, SENSOR


class SafetyGate(Node):
    def __init__(self):
        super().__init__("ons2_safety_gate")
        p = self.declare_parameter
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        cmd_vel_topic = p("cmd_vel_topic", "/cmd_vel").value
        # ROS 1 read these from /mission_manager/{stop,enable}_topic; ROS 2 has no global parameters.
        stop_topic = p("stop_topic", "/neupan/stop").value
        enable_topic = p("enable_topic", "/sru/cmd_vel_enable").value
        odom_topic = p("odom_topic", "/odin1/odometry").value
        scan_topic = p("scan_topic", "/scan").value
        cancel_service = p("cancel_service", "/waypoint_manager/cancel").value
        grace = p("startup_grace_sec", float(os.environ.get("ONS2_SAFETY_STARTUP_GRACE_SEC", GRACE_SEC))).value
        stale = p("stale_sec", STALE_SEC).value
        check_hz = p("check_hz", 1.0).value

        self.rule = GateRule(time.time(), stale_sec=float(stale), grace_sec=float(grace))
        self.tf_buf = Buffer()
        self.tf_listener = TransformListener(self.tf_buf, self)
        self.cmd_pub = self.create_publisher(Twist, cmd_vel_topic, RELIABLE_1)
        self.stop_pub = self.create_publisher(Empty, stop_topic, RELIABLE_1)
        self.enable_pub = self.create_publisher(Bool, enable_topic, LATCHED)
        self.cancel_cli = self.create_client(Trigger, cancel_service)
        self.create_subscription(Odometry, odom_topic, self._odom_cb, SENSOR)
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, SENSOR)
        self.create_timer(1.0 / float(check_hz), self._check)
        self.create_timer(1.0 / ZERO_HZ, self._zero)
        self.get_logger().info(
            "[SafetyGate] watching %s, %s, TF %s->%s: quiet > %.1f s (grace %.1f s) -> %s, %s=false, %s, "
            "%.0f Hz zero %s" % (odom_topic, scan_topic, self.map_frame, self.base_frame, float(stale),
                                 float(grace), stop_topic, enable_topic, cancel_service, ZERO_HZ, cmd_vel_topic))

    def _odom_cb(self, msg):
        q = msg.pose.pose.position
        self.rule.on_odom(time.time(), q.x, q.y, q.z)

    def _scan_cb(self, msg):
        self.rule.on_scan(time.time(), msg.ranges)

    def _tf(self):
        try:
            tr = self.tf_buf.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException:
            return False, 0.0, 0.0
        st = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        return True, st, self.get_clock().now().nanoseconds * 1e-9

    def _check(self):
        tf_ok, tf_st, ros_now = self._tf()
        reasons = self.rule.reasons(time.time(), tf_ok, tf_st, ros_now)
        action = self.rule.step(reasons)
        if action == "trip":
            self.get_logger().error("[SafetyGate] Stream loss (%s) -> cancel mission + 20Hz zero-vel brake (#%d)"
                                    % (",".join(reasons), self.rule.trips))
            self.stop_pub.publish(Empty())
            self.enable_pub.publish(Bool(data=False))
            if self.cancel_cli.service_is_ready():
                self.cancel_cli.call_async(Trigger.Request())
            else:
                self.get_logger().warn("[SafetyGate] %s not available: mission not cancelled"
                                       % self.cancel_cli.srv_name)
            self._zero()
        elif action == "release":
            self.get_logger().warn("[SafetyGate] Streams recovered; releasing brake (trips=%d)" % self.rule.trips)

    def _zero(self):
        if self.rule.active:
            self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = SafetyGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:  # noqa: BLE001
        if rclpy.ok():
            raise  # a real error: traceback and exit code 1 (only an error during shutdown is swallowed)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
