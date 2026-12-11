#!/usr/bin/env python3
# Port of ros_ws/scripts/launch_gate.py (Copyright 2026 Manifold Tech Ltd., Apache-2.0) to ROS 2.
"""Readiness gate helper for navigation stack startup scripts (ROS 2).

Usage (same arguments, output and exit codes as ROS 1):
  ros2 run go2_agx_ros2 launch_gate --wait-topic /odin1/odometry --timeout 60
  ros2 run go2_agx_ros2 launch_gate --wait-tf odom map --timeout 120
  ros2 run go2_agx_ros2 launch_gate --wait-tf map base_link --timeout 30 --soft

Exit codes: 0=condition met, 1=timeout, 2=invalid arguments.
--wait-topic expects nav_msgs/Odometry (as ROS 1); the subscription is best effort, so it matches
reliable and best-effort publishers.
"""
import argparse
import sys
import time

FRESH_SEC = 3.0


def wait_topic(node, topic, timeout, soft):
    """Wait until a topic publishes a fresh message (within 3s) before timeout."""
    import rclpy
    from nav_msgs.msg import Odometry

    from .rosutil import SENSOR
    last = {"t": None}

    def cb(_msg):
        last["t"] = time.time()

    node.create_subscription(Odometry, topic, cb, SENSOR)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if last["t"] is not None and time.time() - last["t"] <= FRESH_SEC:
            print("topic-ready: {} has fresh data".format(topic), flush=True)
            return 0
    print("topic-timeout: {} no data within {}s".format(topic, timeout), file=sys.stderr, flush=True)
    return 0 if soft else 1


def wait_tf(node, parent, child, timeout, soft):
    """Wait until TF transform parent->child becomes available."""
    import rclpy
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformException, TransformListener
    buf = Buffer()
    _listener = TransformListener(buf, node)  # noqa: F841 (keeps the subscription alive)
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        try:
            buf.lookup_transform(parent, child, Time())
            print("tf-ready: {} -> {}".format(parent, child), flush=True)
            return 0
        except TransformException:
            pass
    print("tf-timeout: {} -> {} did not appear within {}s".format(parent, child, timeout),
          file=sys.stderr, flush=True)
    return 0 if soft else 1


def parse(argv):
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--wait-topic", metavar="TOPIC", help="Wait for fresh messages on topic")
    g.add_argument("--wait-tf", nargs=2, metavar=("PARENT", "CHILD"), help="Wait for TF transform parent->child")
    ap.add_argument("--timeout", type=float, required=True)
    ap.add_argument("--soft", action="store_true", help="Return 0 on timeout with warning only")
    return ap.parse_args(argv)


def main(argv=None):
    import rclpy
    from rclpy.utilities import remove_ros_args
    args = parse(remove_ros_args(sys.argv if argv is None else argv)[1:])  # argparse exits 2 on bad args
    rclpy.init()
    node = rclpy.create_node("launch_gate_%d" % (int(time.time() * 1000) % 100000))  # ROS 1: anonymous
    try:
        if args.wait_topic:
            return wait_topic(node, args.wait_topic, args.timeout, args.soft)
        parent, child = args.wait_tf
        return wait_tf(node, parent, child, args.timeout, args.soft)
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def entry():
    sys.exit(main())


if __name__ == "__main__":
    entry()
