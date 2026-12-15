#!/usr/bin/env python3
"""Publish the robot's pose in the map frame (TF map -> base_link) as geometry_msgs/PoseStamped.

ONS2 has no single "where am I on the map" topic: the pose is the TF chain map -> odom -> ... -> base_link
(map -> odom comes from Odin's relocalization, or an identity transform in mapless mode). Clients that cannot
use TF (the G1 supervisor through rosbridge) read /robot_pose instead. Nothing is published while the TF is
missing or older than `max_age_s` (the latest transform stays in the buffer after the driver dies, so without
this check a dead driver would look alive); the stamp is the TF's own time. Needs the driver's stamps on the
host clock (G1: `use_host_ros_time: 1`).
"""
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener


class RobotPosePublisher(Node):
    def __init__(self):
        super().__init__("robot_pose_publisher")
        self.map_frame = self.declare_parameter("map_frame", "map").value
        self.base_frame = self.declare_parameter("base_frame", "base_link").value
        rate = float(self.declare_parameter("rate_hz", 10.0).value)
        self.max_age = float(self.declare_parameter("max_age_s", 3.0).value)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(PoseStamped, "/robot_pose", 1)
        self.create_timer(1.0 / rate, self._tick)

    def _tick(self):
        try:
            t = self.buffer.lookup_transform(self.map_frame, self.base_frame, rclpy.time.Time())
        except Exception:  # no map -> base_link yet (not relocalized, or the stack is still starting)
            return
        age = (self.get_clock().now() - rclpy.time.Time.from_msg(t.header.stamp)).nanoseconds / 1e9
        if age > self.max_age:
            self.get_logger().warning(
                f"{self.map_frame} -> {self.base_frame} is {age:.1f} s old: not publishing (driver down, or its clock "
                "is not the host clock: use_host_ros_time)", throttle_duration_sec=5.0)
            return
        msg = PoseStamped()
        msg.header.stamp = t.header.stamp
        msg.header.frame_id = self.map_frame
        msg.pose.position.x = t.transform.translation.x
        msg.pose.position.y = t.transform.translation.y
        msg.pose.position.z = t.transform.translation.z
        msg.pose.orientation = t.transform.rotation
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = RobotPosePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
