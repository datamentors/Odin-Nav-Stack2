#!/usr/bin/env python3
"""End-to-end check of the g1_sonic_nav_bridge node against a ZMQ SUB that parses frames like SONIC does.

No robot, no SONIC: the node binds a PUB (sink:=zmq_pub) and this script subscribes, drives /cmd_vel and
/odin1/odometry through rclpy, and arms/disarms through the services. Run inside the Humble test image:
  python3 test/e2e_node_zmq.py            (node started by this script, PUB on 127.0.0.1:5599)
"""
import json
import math
import struct
import subprocess
import sys
import time

import rclpy
import zmq
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_srvs.srv import Trigger

ENDPOINT = "tcp://127.0.0.1:5599"
HEADER = 1280


def parse(frame: bytes):
    """Parse like SONIC's ZMQPackedMessageSubscriber: topic + 1280-byte header + packed fields."""
    assert frame.startswith(b"planner"), frame[:12]
    body = frame[7:]
    assert len(body) >= HEADER, "shorter than the header: SONIC would drop it"
    hdr = json.loads(body[:HEADER].split(b"\0", 1)[0])
    off, out = HEADER, {}
    sizes = {"i32": ("i", 4), "f32": ("f", 4), "u8": ("B", 1)}
    for f in hdr["fields"]:
        code, size = sizes[f["dtype"]]
        n = math.prod(f["shape"])
        out[f["name"]] = struct.unpack_from("<" + code * n, body, off)
        off += size * n
    assert off == len(body), "trailing bytes"
    return out


class Rig:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node("e2e")
        self.cmd = self.node.create_publisher(Twist, "/cmd_vel", 1)
        self.odom = self.node.create_publisher(Odometry, "/odin1/odometry", 1)
        self.arm = self.node.create_client(Trigger, "/g1_sonic_nav_bridge/arm")
        self.disarm = self.node.create_client(Trigger, "/g1_sonic_nav_bridge/disarm")
        ctx = zmq.Context()
        self.sub = ctx.socket(zmq.SUB)
        self.sub.setsockopt(zmq.SUBSCRIBE, b"planner")
        self.sub.connect(ENDPOINT)
        self.vx = self.vy = self.wz = 0.0
        self.yaw = 0.0

    def pump(self, secs, send_cmd=True):
        """Publish odometry (+ cmd_vel) at 20 Hz for secs; return all frames received meanwhile."""
        frames, end = [], time.time() + secs
        while time.time() < end:
            o = Odometry()
            o.pose.pose.orientation.z = math.sin(self.yaw / 2)
            o.pose.pose.orientation.w = math.cos(self.yaw / 2)
            self.odom.publish(o)
            if send_cmd:
                t = Twist()
                t.linear.x, t.linear.y, t.angular.z = self.vx, self.vy, self.wz
                self.cmd.publish(t)
            rclpy.spin_once(self.node, timeout_sec=0.0)
            time.sleep(0.05)
            while True:
                try:
                    frames.append(parse(self.sub.recv(zmq.DONTWAIT)))
                except zmq.Again:
                    break
        return frames

    def call(self, client):
        assert client.wait_for_service(timeout_sec=5.0)
        fut = client.call_async(Trigger.Request())
        end = time.time() + 5
        while not fut.done() and time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        return fut.result()


def main():
    node = subprocess.Popen(
        ["ros2", "run", "g1_sonic_nav_bridge", "g1_sonic_nav_bridge", "--ros-args",
         "-p", "sink:=zmq_pub", "-p", f"endpoint:={ENDPOINT}", "-p", "enable_output:=true"])
    try:
        r = Rig()
        time.sleep(1.0)

        f = r.pump(1.0)
        assert not f, f"disarmed bridge must send nothing, got {len(f)} frames"
        print("ok  disarmed: no frames")

        r.vx = 0.4
        assert r.call(r.arm).success
        f = r.pump(2.0)
        walk = [x for x in f if x["mode"][0] == 1]
        assert len(f) >= 15, f"expected ~10 Hz frames, got {len(f)} in 2 s"
        assert walk, "no SLOW_WALK frame after arming with vx=0.4"
        last = walk[-1]
        assert abs(last["movement"][0] - 1.0) < 1e-3 and abs(last["movement"][1]) < 1e-3, last
        assert 0.2 - 1e-3 <= last["speed"][0] <= 0.4 + 1e-3, last
        assert abs(math.hypot(last["facing"][0], last["facing"][1]) - 1.0) < 1e-3
        print(f"ok  armed + vx=0.4: {len(f)} frames, last mode=1 speed={last['speed'][0]:.2f}")

        r.yaw = math.pi / 2  # the robot turned 90 degrees left: forward is now +y of the planner frame
        f = r.pump(1.0)
        last = [x for x in f if x["mode"][0] == 1][-1]
        assert abs(last["movement"][0]) < 0.05 and abs(last["movement"][1] - 1.0) < 0.05, last
        print("ok  heading 90deg: movement rotated to +y")

        f = r.pump(1.0, send_cmd=False)  # cmd_vel stops: explicit IDLE within the stale timeout
        assert f and f[-1]["mode"][0] == 0 and f[-1]["speed"][0] == -1.0, f[-1:]
        assert all(x["mode"][0] == 0 for x in f[5:]), "still walking after the cmd_vel stopped"
        print("ok  stale cmd_vel: explicit IDLE")

        r.pump(0.3)
        assert r.call(r.disarm).success
        f = r.pump(1.0, send_cmd=False)
        assert f and f[0]["mode"][0] == 0 and len(f) <= 3, f"after disarm only the final IDLE, got {len(f)}"
        print("ok  disarm: one final IDLE, then silence")
        print("E2E PASSED")
        return 0
    finally:
        node.terminate()
        try:
            node.wait(timeout=10)
        except subprocess.TimeoutExpired:
            node.kill()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
