#!/usr/bin/env python3
"""End-to-end test of the Go2 leg bridge (fake Unitree SDK) and the safety gate, no robot.

The fake SDK writes one line per SportClient call: "<CLOCK_MONOTONIC seconds> <call>", the same clock as
time.monotonic() here, so delays are measured between this script's actions and the calls.
Usage: check_legs_gate.py <out_dir>. Exit code = number of failed checks.
"""
import os
import signal
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Empty
from std_srvs.srv import SetBool, Trigger
from tf2_ros import TransformBroadcaster

OUT = sys.argv[1] if len(sys.argv) > 1 else "/out"
LOG = os.path.join(OUT, "logs")
FAKE = "/ws/install/go2_leg_bridge/lib/go2_leg_bridge/go2_leg_bridge_fake"
ZERO = "Move 0.000 0.000 0.000"
results = []


def check(name, ok, detail=""):
    results.append((name, bool(ok)))
    print("  [%s] %s%s" % ("PASS" if ok else "FAIL", name, (" -- " + detail) if detail else ""), flush=True)


def start(cmd, logname):
    f = open(os.path.join(LOG, logname), "w")
    return subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)


def stop(p, sig=signal.SIGINT, timeout=35.0):
    if p.poll() is None:
        os.killpg(p.pid, sig) if sig == signal.SIGINT else p.send_signal(sig)
    try:
        return p.wait(timeout)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
        return p.wait()


def calls(path):
    out = []
    if os.path.exists(path):
        for line in open(path):
            t, _, c = line.strip().partition(" ")
            if c:
                out.append((float(t), c))
    return out


def wait_for(pred, timeout, step=0.05):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        v = pred()
        if v:
            return v
        time.sleep(step)
    return pred()


def bridge_ready(logname, timeout=20.0):
    """The bridge's own 'ready' line. Counting /cmd_vel subscribers is not enough: the bridge of the previous
    step can still be listed for a moment after it exited."""
    path = os.path.join(LOG, logname)
    return wait_for(lambda: os.path.exists(path) and "vel_to_sdk ready" in open(path).read(), timeout)


def main():
    os.makedirs(LOG, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("legs_gate_checker")
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()

    cmd_pub = node.create_publisher(Twist, "/cmd_vel", 1)

    def twist(vx, vy, wz):
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = float(vx), float(vy), float(wz)
        return t

    def publish_for(msg, sec, hz=10.0):
        end = time.monotonic() + sec
        last = None
        while time.monotonic() < end:
            cmd_pub.publish(msg)
            last = time.monotonic()
            time.sleep(1.0 / hz)
        return last

    # ------------------------------------------------------------------ A: leg bridge via launch, SIGINT
    print("== A. leg bridge (fake SDK) via ros2 launch, enable_motion:=true, stop with SIGINT", flush=True)
    la = os.path.join(LOG, "calls_a.log")
    pa = start(["ros2", "launch", "go2_leg_bridge", "go2_leg_bridge.launch.py", "fake:=true", "enable_motion:=true",
                "respawn:=false", "fake_call_log:=" + la], "bridge_a.log")
    wait_for(lambda: any(c == "FreeAvoid 0" for _, c in calls(la)), 20)
    seq = [c for _, c in calls(la)]
    check("A1 start-up = Init, StandUp, BalanceStand, FreeWalk, FreeAvoid(false) (ROS 1 order)",
          seq[:5] == ["Init", "StandUp", "BalanceStand", "FreeWalk", "FreeAvoid 0"], str(seq))
    c = calls(la)
    gaps = [round(c[2][0] - c[1][0], 2), round(c[3][0] - c[2][0], 2)] if len(c) >= 4 else []
    check("A2 1 s settle after StandUp and after BalanceStand", gaps and all(0.95 <= g <= 1.3 for g in gaps), str(gaps))
    wait_for(lambda: node.count_subscribers("/cmd_vel") >= 1, 10)
    publish_for(twist(0.3, 0.1, 0.2), 1.0)
    check("A3 /cmd_vel (0.3, 0.1, 0.2) -> Move 0.300 0.100 0.200",
          any(c == "Move 0.300 0.100 0.200" for _, c in calls(la)))
    t_last = publish_for(twist(2.0, -1.0, -3.0), 0.5)
    check("A4 limits: (2.0, -1.0, -3.0) -> Move 0.625 -0.625 -0.875",
          any(c == "Move 0.625 -0.625 -0.875" for _, c in calls(la)))
    time.sleep(1.5)
    zeros = [t for t, c in calls(la) if c == ZERO and t > t_last]
    delay = (zeros[0] - t_last) if zeros else None
    check("A5 stale /cmd_vel -> Move(0,0,0) after the 0.5 s timeout (20 Hz check)",
          delay is not None and 0.5 <= delay <= 0.65, "delay %.3f s" % delay if delay else "no zero")
    check("A6 stale zero sent once", len(zeros) == 1, "%d zeros" % len(zeros))
    cli = node.create_client(SetBool, "/unitree/classic_walk_mode")
    ok = cli.wait_for_service(timeout_sec=5.0)
    if ok:
        fut = cli.call_async(SetBool.Request(data=True))
        wait_for(lambda: fut.done(), 5)
        ok = fut.done() and fut.result().success
    check("A7 /unitree/classic_walk_mode true -> ClassicWalk 1",
          ok and any(c == "ClassicWalk 1" for _, c in calls(la)))
    rc = stop(pa, signal.SIGINT)
    seq = [c for _, c in calls(la)]
    check("A8 SIGINT (ros2 launch) -> StopMove, StandDown", seq[-2:] == ["StopMove", "StandDown"],
          "rc %s, last %s" % (rc, seq[-3:]))

    # ------------------------------------------------------------------ B: dry run (no opt-in), SIGTERM
    print("== B. leg bridge without enable_motion (the ROS 1 'no --with-bridge'), stop with SIGTERM", flush=True)
    lb = os.path.join(LOG, "calls_b.log")
    pb = start([FAKE, "--ros-args", "-p", "fake_call_log:=" + lb], "bridge_b.log")
    bridge_ready("bridge_b.log")
    wait_for(lambda: node.count_subscribers("/cmd_vel") >= 1, 10)
    publish_for(twist(0.3, 0.0, 0.0), 1.0)
    rc = stop(pb, signal.SIGTERM)
    seq = [c for _, c in calls(lb)]
    check("B1 enable_motion=false: only Init; no stand, no Move, no sit", seq == ["Init"], "rc %s, %s" % (rc, seq))

    # ------------------------------------------------------------------ C: motion on, SIGTERM to the process
    print("== C. leg bridge, enable_motion=true, SIGTERM to the process while walking", flush=True)
    lc = os.path.join(LOG, "calls_c.log")
    pc = start([FAKE, "--ros-args", "-p", "enable_motion:=true", "-p", "settle_sec:=0.2", "-p",
                "fake_call_log:=" + lc], "bridge_c.log")
    bridge_ready("bridge_c.log")
    wait_for(lambda: node.count_subscribers("/cmd_vel") >= 1, 10)
    publish_for(twist(0.2, 0.0, 0.0), 0.5)
    rc = stop(pc, signal.SIGTERM)
    seq = [c for _, c in calls(lc)]
    check("C1 SIGTERM -> StopMove, StandDown", seq[-2:] == ["StopMove", "StandDown"] and rc == 0,
          "rc %s, last %s" % (rc, seq[-3:]))

    # SIGTERM in the middle of the stand-up (2 s pauses): the node must not abort, it must still sit
    lc2 = os.path.join(LOG, "calls_c2.log")
    pc2 = start([FAKE, "--ros-args", "-p", "enable_motion:=true", "-p", "settle_sec:=2.0", "-p",
                 "fake_call_log:=" + lc2], "bridge_c2.log")
    wait_for(lambda: any(c == "StandUp" for _, c in calls(lc2)), 20)
    time.sleep(0.5)
    rc = stop(pc2, signal.SIGTERM)
    seq = [c for _, c in calls(lc2)]
    check("C2 SIGTERM during the stand-up -> no abort, StopMove, StandDown", seq[-2:] == ["StopMove", "StandDown"]
          and rc == 0, "rc %s, calls %s" % (rc, seq))

    # ------------------------------------------------------------------ D: safety gate + bridge
    print("== D. safety gate (grace 2 s) + leg bridge: kill odometry, scan, TF", flush=True)
    ld = os.path.join(LOG, "calls_d.log")
    pd = start([FAKE, "--ros-args", "-p", "enable_motion:=true", "-p", "settle_sec:=0.2", "-p",
                "fake_call_log:=" + ld], "bridge_d.log")
    st = {"odom": True, "scan": True, "tf": True, "planner": True}
    ev = {"cancel": [], "stop": [], "enable": [], "zero": []}
    odom_pub = node.create_publisher(Odometry, "/odin1/odometry", 10)
    scan_pub = node.create_publisher(LaserScan, "/scan", 10)
    tfb = TransformBroadcaster(node)

    def on_cancel(_req, res):
        ev["cancel"].append(time.monotonic())
        st["planner"] = False   # mission_manager cancel stops the planner
        res.success, res.message = True, "cancelled (stub)"
        return res

    node.create_service(Trigger, "/waypoint_manager/cancel", on_cancel)
    node.create_subscription(Empty, "/neupan/stop", lambda _m: ev["stop"].append(time.monotonic()), 10)
    latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Bool, "/sru/cmd_vel_enable", lambda m: ev["enable"].append((time.monotonic(), m.data)),
                             latched)

    def on_cmd(m):
        if m.linear.x == 0.0 and m.linear.y == 0.0 and m.angular.z == 0.0:
            ev["zero"].append(time.monotonic())

    node.create_subscription(Twist, "/cmd_vel", on_cmd, 50)
    last_pub = {"odom": 0.0, "scan": 0.0, "tf": 0.0}

    def sensors():
        now = node.get_clock().now().to_msg()
        t = time.monotonic()
        if st["odom"]:
            o = Odometry()
            o.header.stamp, o.header.frame_id = now, "map"
            o.pose.pose.position.x = 1.0
            odom_pub.publish(o)
            last_pub["odom"] = t
        if st["scan"]:
            s = LaserScan()
            s.header.stamp, s.header.frame_id = now, "base_link"
            s.angle_min, s.angle_max, s.angle_increment = -1.57, 1.57, 0.0317
            s.range_min, s.range_max = 0.05, 30.0
            s.ranges = [2.0] * 100
            scan_pub.publish(s)
            last_pub["scan"] = t
        if st["tf"]:
            tr = TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id = now, "map", "base_link"
            tr.transform.rotation.w = 1.0
            tfb.sendTransform(tr)
            last_pub["tf"] = t
        if st["planner"]:
            cmd_pub.publish(twist(0.3, 0.0, 0.0))

    node.create_timer(0.1, sensors)
    pg = start(["ros2", "run", "go2_agx_ros2", "safety_gate", "--ros-args", "-p", "startup_grace_sec:=2.0"],
               "safety_gate.log")
    time.sleep(6.0)
    check("D1 healthy streams for 6 s (past the 2 s grace): no cancel, no stop, no zero",
          not ev["cancel"] and not ev["stop"] and not ev["zero"],
          "cancel %d stop %d zero %d" % (len(ev["cancel"]), len(ev["stop"]), len(ev["zero"])))
    check("D2 bridge walked on the planner's /cmd_vel", any(c == "Move 0.300 0.000 0.000" for _, c in calls(ld)))

    print("== E. launch_gate (ROS 2 port) against the live streams", flush=True)

    def gate(args):
        r = subprocess.run(["ros2", "run", "go2_agx_ros2", "launch_gate"] + args, capture_output=True, text=True,
                           timeout=30)
        return r.returncode, (r.stdout + r.stderr).strip().splitlines()[-1:] or [""]

    rc, line = gate(["--wait-topic", "/odin1/odometry", "--timeout", "5"])
    check("E1 --wait-topic /odin1/odometry -> 0 topic-ready", rc == 0 and "topic-ready" in line[0], "%s %s" % (rc, line))
    rc, line = gate(["--wait-tf", "map", "base_link", "--timeout", "5"])
    check("E2 --wait-tf map base_link -> 0 tf-ready", rc == 0 and "tf-ready" in line[0], "%s %s" % (rc, line))
    rc, line = gate(["--wait-tf", "map", "nowhere", "--timeout", "2"])
    check("E3 --wait-tf map nowhere -> 1 tf-timeout", rc == 1 and "tf-timeout" in line[0], "%s %s" % (rc, line))
    rc, line = gate(["--wait-topic", "/nothing", "--timeout", "2", "--soft"])
    check("E4 --soft timeout -> 0 topic-timeout", rc == 0 and "topic-timeout" in line[0], "%s %s" % (rc, line))
    rc, line = gate(["--timeout", "2"])
    check("E5 bad arguments -> 2", rc == 2, "%s %s" % (rc, line))

    def kill_and_measure(stream, label, n):
        st["planner"] = True
        time.sleep(1.5)
        st[stream] = False
        time.sleep(0.15)
        t_kill = last_pub[stream]   # time of the last message actually published
        got = wait_for(lambda: len(ev["cancel"]) >= n, 7.0)
        lat = (ev["cancel"][n - 1] - t_kill) if got else None
        check("%s %s quiet -> /waypoint_manager/cancel within 3 s + one 1 Hz check" % (label, stream),
              lat is not None and 3.0 < lat <= 4.3, "latency %.2f s" % lat if lat else "no cancel")
        if lat is None:
            return
        tc = ev["cancel"][n - 1]
        check("%s /neupan/stop and /sru/cmd_vel_enable false at the trip" % label,
              len(ev["stop"]) >= n and any(abs(t - tc) < 0.5 and v is False for t, v in ev["enable"]))
        time.sleep(1.0)
        z = [t for t in ev["zero"] if tc <= t <= tc + 1.0]
        check("%s zero /cmd_vel at ~20 Hz while tripped" % label, len(z) >= 15, "%d zeros in 1 s" % len(z))
        legs = [(t, c) for t, c in calls(ld) if t > tc + 0.2]  # 0.2 s: a planner message already in flight
        check("%s bridge: legs get Move(0,0,0) after the trip, nothing else" % label,
              legs and all(c == ZERO for _, c in legs), "%d calls, %s" % (len(legs), sorted({c for _, c in legs})))
        st[stream] = True
        time.sleep(2.5)
        recent = [t for t in ev["zero"] if t > time.monotonic() - 1.0]
        check("%s stream back -> brake released (no zero in the last 1 s)" % label, not recent,
              "%d zeros" % len(recent))

    kill_and_measure("odom", "D3", 1)
    kill_and_measure("scan", "D4", 2)
    kill_and_measure("tf", "D5", 3)
    stop(pg, signal.SIGINT, 10)
    glog = open(os.path.join(LOG, "safety_gate.log")).read()
    check("D6 gate log names the reasons odom_stale, scan_stale, tf_stale",
          all(r in glog for r in ("odom_stale", "scan_stale", "tf_stale")))
    rc = stop(pd, signal.SIGINT)
    seq = [c for _, c in calls(ld)]
    check("D7 bridge SIGINT at the end -> StopMove, StandDown", seq[-2:] == ["StopMove", "StandDown"], str(seq[-3:]))

    ex.shutdown()
    node.destroy_node()
    rclpy.shutdown()
    failed = [n for n, ok in results if not ok]
    print("== legs+gate: %d passed, %d failed%s" % (len(results) - len(failed), len(failed),
                                                     (": " + ", ".join(failed)) if failed else ""), flush=True)
    return len(failed)


if __name__ == "__main__":
    sys.exit(main())
