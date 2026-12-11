#!/usr/bin/env python3
"""lidar_depth: /odin1/depth_img_competetion (32FC1, m) from the raw lidar cloud, for sensors whose vendor depth
completion does not run (see logic/lidar_depth.py). Same topic and pixel grid as the vendor node, so the detectors
need no change. Start only one of the two.

  subscribes  cloud_topic (default /odin1/cloud_raw, PointCloud2 x y z float32 in the lidar frame)
  publishes   depth_topic (default /odin1/depth_img_competetion, 32FC1 metres in the undistorted camera's pixels)
Params: calib_file (Odin1 calib.yaml: Tcl_0 and the intrinsics), width/height (1600x1296), splat (2 px), rate_hz (5).
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, PointCloud2

from .logic.geometry import parse_calib
from .logic.lidar_depth import parse_tcl, project_cloud
from .rosutil import SENSOR


class LidarDepth(Node):
    def __init__(self):
        super().__init__("lidar_depth")
        p = self.declare_parameter
        calib = str(p("calib_file", "/calib.yaml").value)
        with open(calib) as f:
            txt = f.read()
        self.tcl, self.K = parse_tcl(txt), parse_calib(txt)
        self.w, self.h = int(p("width", 1600).value), int(p("height", 1296).value)
        self.splat = int(p("splat", 2).value)
        self.min_period = 1.0 / float(p("rate_hz", 5.0).value)
        self._last = 0.0
        self.pub = self.create_publisher(Image, str(p("depth_topic", "/odin1/depth_img_competetion").value), 1)
        self.create_subscription(PointCloud2, str(p("cloud_topic", "/odin1/cloud_raw").value), self._on_cloud, SENSOR)
        self.get_logger().info("lidar_depth: %s -> %dx%d depth, fx %.1f, splat %d" % (calib, self.w, self.h, self.K["fx"], self.splat))

    def _on_cloud(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self._last < self.min_period:
            return
        self._last = now
        names = {f.name: f.offset for f in msg.fields}
        if not {"x", "y", "z"} <= names.keys() or names["y"] != names["x"] + 4 or names["z"] != names["x"] + 8:
            self.get_logger().error("cloud without packed float32 x y z", throttle_duration_sec=10.0)
            return
        n = msg.width * msg.height
        xyz = np.ndarray((n, 3), dtype="<f4", buffer=bytes(msg.data), offset=names["x"], strides=(msg.point_step, 4))
        depth = project_cloud(xyz, self.tcl, self.K, self.w, self.h, self.splat)
        out = Image(header=msg.header, height=self.h, width=self.w, encoding="32FC1", is_bigendian=0, step=self.w * 4)
        out.header.frame_id = "camera_0"
        out.data = depth.tobytes()
        self.pub.publish(out)


def main():
    rclpy.init()
    node = LidarDepth()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
