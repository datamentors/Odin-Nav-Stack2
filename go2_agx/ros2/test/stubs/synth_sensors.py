#!/usr/bin/env python3
"""Synthetic Odin1 for the test: image + depth (pixel-aligned, 1600x1296, 5 Hz), /odin1/odometry, TF, /map,
/odin1/camera_info. One 'person' 2.0 m in front of the camera at pixels (700, 300)-(900, 1100).
TF as on the real Go2 (recon tf.jsonl): map -> odom (no-map mode: identity), odom -> imu (odometry),
imu -> odin1_base_link, odin1_base_link -> base_link (sim mount), odin1_base_link -> lidar_link -> camera_link."""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

W, H = 1600, 1296
BOX = (700, 300, 900, 1100)
K = (731.1866, 731.0392, 817.9227, 674.1599)          # fx, fy, cx, cy (built-in Odin1 values)
POSE = (1.0, 0.5, 0.3)                                 # odom -> imu: x, y, yaw


def tf(parent, child, x, y, z, q, stamp):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
    (t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z,
     t.transform.rotation.w) = (float(c) for c in q)
    return t


class Synth(Node):
    def __init__(self):
        super().__init__("synth_odin1")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.img_pub = self.create_publisher(Image, "/odin1/image/undistorted", 2)
        self.depth_pub = self.create_publisher(Image, "/odin1/depth_img_competetion", 2)
        self.info_pub = self.create_publisher(CameraInfo, "/odin1/camera_info", 2)
        self.odom_pub = self.create_publisher(Odometry, "/odin1/odometry", 10)
        self.map_pub = self.create_publisher(OccupancyGrid, "/map", latched)
        self.tfb = TransformBroadcaster(self)
        self.stb = StaticTransformBroadcaster(self)
        now = self.get_clock().now().to_msg()
        self.stb.sendTransform([
            tf("map", "odom", 0, 0, 0, (0, 0, 0, 1), now),
            tf("imu", "odin1_base_link", 0, 0, 0, (0, 0, 0, 1), now),
            tf("odin1_base_link", "base_link", -0.313012, 0.024933, -0.085963, (0, 0, 0, 1), now),
            tf("odin1_base_link", "lidar_link", 0.00347, 0.03447, 0.02174, (0, 0, 0, 1), now),
            tf("lidar_link", "camera_link", 0.04354, -0.01748, -0.02099, (-0.5063, 0.4978, -0.4978, 0.5063), now),
        ])
        img = np.full((H, W, 3), 90, np.uint8)
        img[BOX[1]:BOX[3], BOX[0]:BOX[2]] = (40, 40, 200)
        self.img = img.tobytes()
        depth = np.full((H, W), 5.0, np.float32)
        depth[BOX[1]:BOX[3], BOX[0]:BOX[2]] = 2.0
        self.depth = depth.tobytes()
        g = OccupancyGrid()
        g.header.frame_id = "map"
        g.info.resolution, g.info.width, g.info.height = 0.05, 40, 20
        g.info.origin.position.x, g.info.origin.position.y = -1.0, -0.5
        g.info.origin.orientation.w = 1.0
        g.data = [0] * (40 * 20)
        self.map_pub.publish(g)
        # separate groups: on Humble a 6 MB image publish takes long and must not delay odometry/TF
        self.create_timer(0.2, self.tick, callback_group=MutuallyExclusiveCallbackGroup())
        self.create_timer(0.1, self.odom, callback_group=MutuallyExclusiveCallbackGroup())

    def odom(self):
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = POSE
        q = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
        o = Odometry()
        o.header.frame_id, o.child_frame_id, o.header.stamp = "odom", "imu", stamp
        o.pose.pose.position.x, o.pose.pose.position.y = x, y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q[2], q[3]
        o.twist.twist.linear.x = 0.2
        self.odom_pub.publish(o)
        self.tfb.sendTransform(tf("odom", "imu", x, y, 0.0, q, stamp))

    def tick(self):
        stamp = self.get_clock().now().to_msg()
        im = Image(height=H, width=W, encoding="bgr8", is_bigendian=0, step=W * 3)
        im.header.stamp, im.header.frame_id = stamp, ""          # the real driver leaves frame_id empty
        im.data = self.img
        d = Image(height=H, width=W, encoding="32FC1", is_bigendian=0, step=W * 4)
        d.header.stamp = stamp
        d.data = self.depth
        ci = CameraInfo(height=H, width=W)
        ci.header.stamp = stamp
        ci.k = [K[0], 0.0, K[2], 0.0, K[1], K[3], 0.0, 0.0, 1.0]
        self.img_pub.publish(im)
        self.depth_pub.publish(d)
        self.info_pub.publish(ci)


def main():
    rclpy.init()
    ex = MultiThreadedExecutor(num_threads=3)
    ex.add_node(Synth())
    ex.spin()


if __name__ == "__main__":
    main()
