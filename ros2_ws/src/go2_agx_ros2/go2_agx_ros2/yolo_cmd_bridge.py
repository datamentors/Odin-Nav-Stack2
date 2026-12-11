#!/usr/bin/env python3
"""yolo_cmd_bridge (ROS 2 port of scripts/yolo_cmd_bridge.py). Same commands, same console text, same safety.

  /yolo/command (std_msgs/String): list | <word> | go N | follow N | stop | reset | forget
                                   | go F1 | go F1 1 F3 5 [wait N]
  /yolo/console (std_msgs/String, latched): the answers (format parsed by the supervisor: keep it).
Uses: /yolo_detections_3d, /yolo_class_names, /florence/objects_3d, /cmd_vel (black box), TF map <- base_link
      and map <- camera frame. Calls /map_planner/plan, /waypoint_manager/{set_dynamic_mode,cancel,start_mission},
      /atomic_move/turn. Publishes /move_base_simple/goal, /waypoint_manager/dynamic_goal, /neupan/stop,
      /florence/command ('clean' on reset), /object_markers, /navigation_goal_marker.
See logic/console.py for the pure parts. Read the ROS 1 file header for the safety rules of follow (17 Nov).

Differences from ROS 1 (all on purpose, see go2_agx/ros2/README.md):
  - THEIR object_query_node (ROS 1 yolo_ros, typed into tmux) is not in the ROS 2 stack. With the parameter
    their_console_tmux empty (default) nothing is typed; the answer ends with the same separator line
    '--- their yolo console ---' followed by one explanatory line. Set it to a tmux target to type as before.
  - The camera frame is a parameter (camera_frame, default camera_link as in ROS 1). A detection header
    frame_id, when set, wins (as in ROS 1). Do NOT point it at ONS2's static odin1_camera_link: its rotation
    is the inverse of the optical one (see go2_agx/ros2/README.md).
  - The /cmd_vel black box names the publisher nodes of /cmd_vel (ROS 2 has no callerid per message).
  - Three ROS 1 bugs fixed: 'stop' no longer waits for a command that is still planning (and that command then
    starts no motion); 'follow N' while following replaces the old follow loop instead of running a second one;
    a single 'go N' / 'go F1' ends follow mode first, as the several-stops 'go' already did.
"""
import json
import logging
import logging.handlers
import math
import os
import re
import subprocess
import threading
import time

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Empty, Float32, String
from std_srvs.srv import SetBool, Trigger
from vision_msgs.msg import Detection3DArray
from visualization_msgs.msg import Marker, MarkerArray

from .logic import console as C
from .logic import follow as F
from .logic import geometry as G
from .rosutil import LATCHED, RELIABLE_1, RELIABLE_10, call_service, stamp_sec



def _env_f(name, default):
    """Distances and angles can be tuned on the robot without editing the file: GO2_<NAME>=<number>."""
    try:
        return float(os.environ.get("GO2_" + name, default))
    except ValueError:
        return float(default)


# The values, names and reasons are those of the ROS 1 bridge (scripts/yolo_cmd_bridge.py, v4 of 3 Dec and v5 of
# 11 Dec): read its comments. All distances are robot centre -> person centre.
STANDOFF_GO = _env_f("STANDOFF_GO", 0.8)
STANDOFF_GO_PERSON = _env_f("STANDOFF_GO_PERSON", 1.5)
LOST_SEC, ASSOC_M = 4.0, 1.5
FOLLOW_HZ = max(1.0, min(10.0, _env_f("FOLLOW_HZ", 5.0)))
FOLLOW_REPORT_SEC = 0.4
FOLLOW_MANUAL_PERIOD = 0.5
FOLLOW_FRESH_SEC = 0.8
FOLLOW_JUMP_M = 0.8
FOLLOW_EMA = 0.6
FOLLOW_GAP = _env_f("FOLLOW_GAP", 1.3)
FOLLOW_START_AHEAD = _env_f("FOLLOW_START_AHEAD", 0.6)
FOLLOW_KEEP_AHEAD = _env_f("FOLLOW_KEEP_AHEAD", 0.2)
FOLLOW_STOP_M = _env_f("FOLLOW_STOP_M", 1.4)
FOLLOW_TURN_DEG = _env_f("FOLLOW_TURN_DEG", 15.0)
FOLLOW_TURN_PAUSE = _env_f("FOLLOW_TURN_PAUSE", 0.6)
FOLLOW_TURN_LEAD_DEG = _env_f("FOLLOW_TURN_LEAD_DEG", 12.0)
FOLLOW_MAX_BEARING = _env_f("FOLLOW_MAX_BEARING", 50.0)
FOLLOW_REACQ_SPEED = 0.8
FOLLOW_REACQ_MAX_M = 2.5
FOLLOW_MASK_TOPIC = "/waypoint_manager/follow_target"
FOLLOW_MASK_RADIUS = _env_f("FOLLOW_MASK_RADIUS", 0.45)
FOLLOW_SEARCH_LIMIT_DEG = _env_f("FOLLOW_SEARCH_LIMIT_DEG", 120.0)
FOLLOW_SPEED_TOPIC = "/neupan/follow_ref_speed"
FOLLOW_NEAR_SPEED = _env_f("FOLLOW_NEAR_SPEED", 0.4)
FOLLOW_FAR_SPEED = _env_f("FOLLOW_FAR_SPEED", 0.55)
FOLLOW_FAR_START_M = _env_f("FOLLOW_FAR_START_M", 2.5)
FOLLOW_FAR_FULL_M = _env_f("FOLLOW_FAR_FULL_M", 3.5)
FOLLOW_FACE_DEG = _env_f("FOLLOW_FACE_DEG", 10.0)
FOLLOW_MIN_SPEED = _env_f("FOLLOW_MIN_SPEED", 0.2)
FOLLOW_MANUAL_BACK = 0.08
FOLLOW_MANUAL_SIDE = 0.10
FOLLOW_MANUAL_IDLE_M = 0.12
FOLLOW_MANUAL_IDLE_DEG = 15.0
FOLLOW_MANUAL_QUIET_S = _env_f("FOLLOW_MANUAL_QUIET_S", 3.0)


def standoff_for(cls):
    return STANDOFF_GO_PERSON if (cls or "").lower() == "person" else STANDOFF_GO
DWELL_SEC = 3.0
FLO_TTL = 600.0
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")
NOISE = ("Ultralytics Settings", "yolo settings", "docs.ultralytics.com")


class YoloCmdBridge(Node):
    def __init__(self):
        super().__init__("yolo_cmd_bridge")
        p = self.declare_parameter
        self.camera_frame = p("camera_frame", "camera_link").value
        self.map_frame = p("map_frame", "map").value
        self.base_frame = p("base_frame", "base_link").value
        self.tmux = p("their_console_tmux", "").value
        log_dir = p("log_dir", os.environ.get("GO2_LOG_DIR", os.path.expanduser("~/ons2/logs"))).value
        self.cb = ReentrantCallbackGroup()

        self.names, self.last3d = {}, {"msg": None, "t": 0.0}
        self.numbered = []
        self.follow = {"on": False, "cls": None, "x": 0.0, "y": 0.0, "seen": 0.0, "searching": False,
                       "moving": False, "locked": False, "turning": False, "turned_at": 0.0, "prev": None,
                       "cmd_at": 0.0, "gen": 0, "bearing": 0.0, "search_on": False}
        self.det_rate = F.RateMeter()
        self.flo = {"objs": [], "phrase": "", "t": 0.0}
        self.lock = threading.Lock()      # one command at a time, except 'stop'
        self.stop_gen = 0                 # +1 on every stop: a command that started earlier must not move
        self._cmd_gen = 0
        self.last_cv = {}

        self.tfb = tf2_ros.Buffer()
        self.tfl = tf2_ros.TransformListener(self.tfb, self)
        self.pub = self.create_publisher(String, "/yolo/console", LATCHED)
        self.goal_pub = self.create_publisher(PoseStamped, "/move_base_simple/goal", RELIABLE_1)
        self.dyn_pub = self.create_publisher(PoseStamped, "/waypoint_manager/dynamic_goal", RELIABLE_1)
        self.stop_pub = self.create_publisher(Empty, "/neupan/stop", RELIABLE_1)
        self.speed_pub = self.create_publisher(Float32, FOLLOW_SPEED_TOPIC, RELIABLE_1)
        try:
            from nav_interfaces.msg import FollowTarget
            self._FollowTarget = FollowTarget
            self.mask_pub = self.create_publisher(FollowTarget, FOLLOW_MASK_TOPIC, RELIABLE_1)
        except ImportError:        # an older nav_interfaces build: follow works, NeuPAN keeps avoiding the person
            self._FollowTarget = self.mask_pub = None
            self.get_logger().warn("nav_interfaces/FollowTarget not built: no follow-target mask for NeuPAN")
        self.mk_pub = self.create_publisher(MarkerArray, "/object_markers", RELIABLE_1)
        self.flo_cmd_pub = self.create_publisher(String, "/florence/command", RELIABLE_1)
        self.goal_mk_pub = self.create_publisher(Marker, "/navigation_goal_marker", RELIABLE_1)
        self.create_subscription(String, "/yolo_class_names", self._on_names, LATCHED, callback_group=self.cb)
        self.create_subscription(Detection3DArray, "/yolo_detections_3d", self._on_3d, RELIABLE_1,
                                 callback_group=self.cb)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, RELIABLE_10, callback_group=self.cb)
        self.create_subscription(String, "/florence/objects_3d", self._on_florence, LATCHED, callback_group=self.cb)
        self.create_subscription(String, "/yolo/command", self._on_command, RELIABLE_10, callback_group=self.cb)
        self.cli_plan = self.create_client(self._plan_type(), "/map_planner/plan", callback_group=self.cb)
        self.cli_dyn = self.create_client(SetBool, "/waypoint_manager/set_dynamic_mode", callback_group=self.cb)
        self.cli_cancel = self.create_client(Trigger, "/waypoint_manager/cancel", callback_group=self.cb)
        self._cli_start = None
        self._cli_turn = None
        self._cli_search = None
        self.create_timer(1.0, self._markers, callback_group=self.cb)

        self.bb = logging.getLogger("follow_blackbox")
        self.bb.setLevel(logging.INFO)
        self.bb.propagate = False
        try:
            os.makedirs(log_dir, exist_ok=True)
            h = logging.handlers.RotatingFileHandler(os.path.join(log_dir, "follow_blackbox.log"),
                                                     maxBytes=5_000_000, backupCount=3)
            h.setFormatter(logging.Formatter("%(asctime)s.%(msecs)03d %(message)s", "%Y-%m-%d %H:%M:%S"))
            self.bb.addHandler(h)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("black box log not available: %s" % e)
        self.say(C.READY)

    # ------------------------------------------------------------ helpers
    @staticmethod
    def _plan_type():
        from nav_interfaces.srv import PlanPath
        return PlanPath

    def blackbox(self, text):
        self.bb.info(text)

    def say(self, text):
        self.pub.publish(String(data=text))

    def now_msg(self):
        return self.get_clock().now().to_msg()

    def pose_stamped(self, x, y, yaw):
        g = PoseStamped()
        g.header.frame_id = self.map_frame
        g.header.stamp = self.now_msg()
        g.pose.position.x, g.pose.position.y = float(x), float(y)
        g.pose.orientation.z, g.pose.orientation.w = G.yaw_to_quat_zw(yaw)
        return g

    def _lookup(self, target, source, when=None, timeout=0.5):
        return self.tfb.lookup_transform(target, source, when if when is not None else Time(),
                                         timeout=Duration(seconds=timeout)).transform

    def robot_pose(self):
        t = self._lookup(self.map_frame, self.base_frame)
        q = t.rotation
        return t.translation.x, t.translation.y, G.yaw_of_quat(q.x, q.y, q.z, q.w)

    def robot_xy(self):
        x, y, _ = self.robot_pose()
        return x, y

    def to_map(self, frame, x, y, z, stamp=None):
        """camera point -> map x, y with the TF of the photo's time (stamp, s), else the latest TF."""
        t = None
        if stamp:
            try:
                t = self._lookup(self.map_frame, frame, Time(nanoseconds=int(stamp * 1e9),
                                                             clock_type=self.get_clock().clock_type))
            except Exception:  # noqa: BLE001
                t = None
        if t is None:
            t = self._lookup(self.map_frame, frame)
        return G.point_to_map_xy((t.translation.x, t.translation.y, t.translation.z),
                                 (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w), x, y, z)

    def objects(self, only=None, max_age=None):
        m = self.last3d["msg"]
        if m is None:
            return []
        if max_age is not None and time.time() - self.last3d.get("t", 0.0) > max_age:
            return []
        frame = m.header.frame_id or self.camera_frame
        stamp = stamp_sec(m.header.stamp) or None
        dets = []
        for d in m.detections:
            if not d.results:
                continue
            h = d.results[0].hypothesis
            cls = self.names.get(str(h.class_id), str(h.class_id))
            p = d.bbox.center.position
            o = {"cls": cls, "conf": h.score, "x": p.x, "y": p.y, "z": p.z}
            if not (abs(p.x) < 1e-6 and abs(p.y) < 1e-6 and abs(p.z) < 1e-6) and (not only or only in cls.lower()):
                try:
                    o["mx"], o["my"] = self.to_map(frame, p.x, p.y, p.z, stamp)
                except Exception:  # noqa: BLE001
                    o["mx"] = o["my"] = None
            dets.append(o)
        return C.object_rows(dets, only)

    def flo_alive(self):
        if self.flo["objs"] and time.time() - self.flo["t"] > FLO_TTL:
            self.flo["objs"] = []
        return self.flo["objs"]

    def flo_table(self):
        objs = self.flo_alive()
        if not objs:
            return ""
        try:
            pose = self.robot_pose()
        except Exception:  # noqa: BLE001
            pose = None
        return C.flo_table(objs, pose, self.flo["phrase"], time.time() - self.flo["t"], FLO_TTL)

    def plan(self, g):
        req = self._plan_type().Request()
        req.goal = g
        return call_service(self.cli_plan, req, 2.0)

    def reachable_goal(self, ox, oy, rx, ry, standoff):
        last = "no candidate"
        for gx, gy, yaw, d, da in G.goal_candidates(ox, oy, rx, ry, standoff):
            if self.stopped():
                return None, "cancelled by 'stop'"
            g = self.pose_stamped(gx, gy, yaw)
            try:
                res = self.plan(g)
            except Exception as e:  # noqa: BLE001
                return None, "planner not available (%s)" % e
            if res.success:
                return g, G.candidate_text(d, da)
            last = res.message
        return None, last

    # ------------------------------------------------------------ THEIR console (ROS 1 tmux), optional
    def _pane_lines(self):
        out = subprocess.run(["tmux", "capture-pane", "-t", self.tmux, "-p", "-J", "-S", "-400"],
                             capture_output=True, text=True).stdout
        return [ANSI.sub("", ln).rstrip() for ln in out.splitlines()]

    def type_into_their_node(self, cmd):
        if not self.tmux:
            return C.NO_THEIR_CONSOLE
        try:
            before = len(self._pane_lines())
            subprocess.run(["tmux", "send-keys", "-t", self.tmux, "-l", cmd])
            subprocess.run(["tmux", "send-keys", "-t", self.tmux, "Enter"])
            time.sleep(2.5)
            lines = self._pane_lines()
        except Exception as e:  # noqa: BLE001
            return "(tmux %s not available: %s)" % (self.tmux, e)
        new = lines[max(0, before - 1):] if len(lines) >= before else lines[-40:]
        return "\n".join(ln for ln in new[-40:] if ln.strip() and not any(n in ln for n in NOISE))

    # ------------------------------------------------------------ subscriptions
    def _on_names(self, m):
        try:
            self.names.update(json.loads(m.data))
        except ValueError:
            pass

    def _on_3d(self, m):
        now = time.time()
        self.det_rate.tick(now)
        self.last3d.update(msg=m, t=now)

    def _on_cmd_vel(self, msg):
        v, vy, w = msg.linear.x, msg.linear.y, msg.angular.z
        if abs(v) < 0.01 and abs(vy) < 0.01 and abs(w) < 0.01:
            return
        try:
            who = ",".join(sorted({i.node_name for i in self.get_publishers_info_by_topic("/cmd_vel")})) or "?"
        except Exception:  # noqa: BLE001
            who = "?"
        now = time.time()
        if v > -0.01 and now - self.last_cv.get(who, 0.0) < 0.5:
            return
        self.last_cv[who] = now
        try:
            rx, ry, ryaw = self.robot_pose()
        except Exception:  # noqa: BLE001
            rx = ry = ryaw = float("nan")
        self.blackbox("CMD_VEL %s v=%.2f vy=%.2f w=%.2f robot=(%.2f, %.2f, %.0f deg)%s"
                      % (who, v, vy, w, rx, ry, math.degrees(ryaw), "   <<< BACKWARD" if v < -0.01 else ""))

    def _on_florence(self, m):
        try:
            d = json.loads(m.data)
            if d.get("cleared"):
                n = len(self.flo["objs"])
                self.flo.update(objs=[], phrase="", t=time.time())
                self.say("> Florence-2 'clean': %d Florence object(s) removed from YOLO." % n)
                return
            objs = []
            for o in d.get("objects", []):
                try:
                    frame = d.get("frame") or self.camera_frame
                    mx, my = self.to_map(frame, o["x"], o["y"], o["z"], d.get("stamp"))
                except Exception as e:  # noqa: BLE001
                    self.get_logger().warn("florence object without map position: %s" % e)
                    continue
                objs.append({"id": "F%d" % o["n"], "name": o["name"], "label": o["label"], "mx": mx, "my": my,
                             "dist0": o["dist"]})
            self.flo.update(objs=objs, phrase=d.get("phrase", ""), t=time.time())
            known = d.get("phrase", "").lower() in {v.lower() for v in self.names.values()}
            self.say(C.florence_received(objs, d.get("phrase", ""), known))
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn("florence objects: %s" % e)

    def _markers(self):
        arr = MarkerArray()
        for i, o in enumerate(self.flo_alive()):
            for kind in ("body", "text"):
                mk = Marker()
                mk.header.frame_id, mk.header.stamp = self.map_frame, self.now_msg()
                mk.ns, mk.id = "florence_" + kind, i
                mk.lifetime = Duration(seconds=2.5).to_msg()
                mk.pose.position.x, mk.pose.position.y = float(o["mx"]), float(o["my"])
                mk.pose.orientation.w = 1.0
                mk.color.r, mk.color.g, mk.color.b, mk.color.a = 0.75, 0.2, 1.0, 0.85
                if kind == "body":
                    mk.type, mk.action = Marker.CYLINDER, Marker.ADD
                    mk.pose.position.z = -1.0
                    mk.scale.x = mk.scale.y = 0.35
                    mk.scale.z = 0.8
                else:
                    mk.type, mk.action = Marker.TEXT_VIEW_FACING, Marker.ADD
                    mk.pose.position.z = -0.4
                    mk.scale.z = 0.3
                    mk.color.r = mk.color.g = mk.color.b = 1.0
                    mk.text = "%s %s" % (o["id"], o["name"])
                arr.markers.append(mk)
        if arr.markers:
            self.mk_pub.publish(arr)

    # ------------------------------------------------------------ motion control
    def set_dynamic(self, on):
        try:
            r = call_service(self.cli_dyn, SetBool.Request(data=bool(on)), 2.0)
            return r.success, r.message
        except Exception as e:  # noqa: BLE001
            return False, "dynamic mode not available (%s)" % e

    def cancel(self, timeout=2.0):
        try:
            call_service(self.cli_cancel, Trigger.Request(), timeout)
        except Exception:  # noqa: BLE001
            pass

    def publish_mask(self, valid, x=0.0, y=0.0):
        """Follow-target mask for NeuPAN (odom frame). valid=False hands the person back to obstacle avoidance."""
        if self.mask_pub is None:
            return
        m = self._FollowTarget()
        m.header.frame_id, m.header.stamp = "odom", self.now_msg()
        if valid:
            try:
                t = self._lookup("odom", self.map_frame, timeout=0.2)
                ox, oy = G.point_to_map_xy((t.translation.x, t.translation.y, t.translation.z),
                                           (t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w), x, y, 0.0)
                m.x, m.y = float(ox), float(oy)
            except Exception:  # noqa: BLE001
                valid = False
        m.radius, m.valid = (float(FOLLOW_MASK_RADIUS) if valid else 0.0), bool(valid)
        self.mask_pub.publish(m)

    def start_search(self, direction):
        """Lost: turn in place toward where the person was last seen (mission_manager follow search; a new dynamic
        goal or /neupan/stop ends it). Bounded by FOLLOW_SEARCH_LIMIT_DEG."""
        f = self.follow
        if FOLLOW_SEARCH_LIMIT_DEG <= 0:
            return "search off"
        try:
            from nav_interfaces.srv import FollowSearch
            if self._cli_search is None:
                self._cli_search = self.create_client(FollowSearch, "/waypoint_manager/follow_search",
                                                      callback_group=self.cb)
            r = FollowSearch.Request()
            r.direction = 1.0 if direction >= 0 else -1.0
            r.last_bearing_rad = math.radians(f["bearing"])
            r.step_deg, r.total_limit_deg, r.timeout_sec = 45.0, float(FOLLOW_SEARCH_LIMIT_DEG), 15.0
            res = call_service(self._cli_search, r, 1.0)
            self.blackbox("FOLLOW SEARCH %s -> %s %s" % ("left" if direction >= 0 else "right", res.accepted,
                                                         res.message))
            f["search_on"] = bool(res.accepted)
            return ("turning %s to look for it" % ("left" if direction >= 0 else "right")) if res.accepted \
                else "search refused (%s)" % res.message
        except Exception as e:  # noqa: BLE001
            self.blackbox("FOLLOW SEARCH failed: %s" % e)
            return "search not available"

    def halt_everything(self):
        was = self.follow["on"]
        self.follow.update(on=False, moving=False)
        self.publish_mask(False)
        self.stop_pub.publish(Empty())
        self.set_dynamic(False)
        self.cancel()
        self.stop_pub.publish(Empty())
        return was

    def stopped(self):
        """True when a stop came after the running command started: that command must not start any motion."""
        return self.stop_gen != self._cmd_gen

    def end_follow(self):
        """A new goal or mission replaces follow mode."""
        if self.follow["on"]:
            self.follow.update(on=False, moving=False)
            self.publish_mask(False)
            self.set_dynamic(False)
            self.blackbox("FOLLOW END: replaced by a new goal")

    def stop_all(self, reason):
        self.stop_gen += 1
        was = self.halt_everything()
        self.blackbox("STOP (%s) follow_was_on=%s" % (reason, was))
        self.say("> stop\n" + reason)

    def reset_all(self, cmd):
        self.halt_everything()
        route = "old route replaced"
        try:
            rx, ry, ryaw = self.robot_pose()
            self.plan(self.pose_stamped(rx, ry, ryaw))
        except Exception as e:  # noqa: BLE001
            route = "route not replaced (%s)" % e
        time.sleep(0.3)
        self.stop_pub.publish(Empty())
        n_list, n_flo = len(self.numbered), len(self.flo["objs"])
        self.numbered.clear()
        self.flo["objs"] = []
        self.flo["phrase"] = ""
        self.flo_cmd_pub.publish(String(data="clean"))
        time.sleep(1.0)
        mk = MarkerArray()
        d = Marker()
        d.action = Marker.DELETEALL
        d.header.frame_id = self.map_frame
        mk.markers.append(d)
        self.mk_pub.publish(mk)
        gm = Marker()
        gm.action = Marker.DELETEALL
        gm.header.frame_id = self.map_frame
        self.goal_mk_pub.publish(gm)
        self.blackbox("RESET: %s, list %d, Florence %d" % (route, n_list, n_flo))
        self.say("> %s\nRESET: robot stopped, follow off, mission cancelled, %s, %d list number(s) and %d Florence "
                 "object(s) forgotten. Start again with 'list'." % (cmd, route, n_list, n_flo))

    def hold(self, reason):
        f = self.follow
        if f["moving"] and not f["searching"]:
            self.stop_pub.publish(Empty())
            f["moving"] = False
            f["cmd_at"] = time.time()
            self.blackbox("FOLLOW HOLD: %s" % reason)

    def turn_async(self, deg):
        f = self.follow

        def run():
            try:
                from atomic_move.srv import Turn
                if self._cli_turn is None:
                    self._cli_turn = self.create_client(Turn, "/atomic_move/turn", callback_group=self.cb)
                r = call_service(self._cli_turn, Turn.Request(angle=float(deg)), 1.0)
                self.blackbox("FOLLOW TURN %+.0f deg -> %s %s" % (deg, r.success, r.message))
            except Exception as e:  # noqa: BLE001
                self.blackbox("FOLLOW TURN %+.0f deg failed: %s" % (deg, e))
            finally:
                f["turning"] = False
                f["turned_at"] = f["cmd_at"] = time.time()
        f["turning"] = True
        self.blackbox("FOLLOW TURN start %+.0f deg" % deg)
        threading.Thread(target=run, daemon=True).start()

    def follow_loop(self, gen):
        f = self.follow
        period = 1.0 / FOLLOW_HZ
        while rclpy.ok() and f["on"] and f["gen"] == gen:   # a newer 'follow N' ends this loop
            time.sleep(period)
            if not f["on"] or f["gen"] != gen:
                break
            try:
                rx, ry, ryaw = self.robot_pose()
                now = time.time()
                prev = f["prev"]
                if prev is None:
                    f["prev"] = (rx, ry, ryaw, now)
                elif now - prev[3] >= FOLLOW_MANUAL_PERIOD:
                    f["prev"] = (rx, ry, ryaw, now)
                else:
                    prev = None           # the loop is faster than the takeover check; its thresholds are per 0.5 s
                if prev is not None and f["prev"][3] != prev[3]:
                    fwd, side, dyaw = G.motion_since(prev[:3], rx, ry, ryaw)
                    quiet = (not f["moving"] and not f["turning"] and not f["search_on"]
                             and time.time() - f["cmd_at"] > FOLLOW_MANUAL_QUIET_S)
                    odd = (fwd < -FOLLOW_MANUAL_BACK or abs(side) > FOLLOW_MANUAL_SIDE
                           or (quiet and (abs(fwd) > FOLLOW_MANUAL_IDLE_M or abs(dyaw) > FOLLOW_MANUAL_IDLE_DEG)))
                    f["odd"] = f.get("odd", 0) + 1 if odd else 0
                    if f["odd"] >= 2:
                        self.blackbox("FOLLOW MANUAL TAKEOVER: fwd=%.2f side=%.2f dyaw=%.0f quiet=%s robot=(%.2f, %.2f)"
                                      % (fwd, side, dyaw, quiet, rx, ry))
                        self.stop_all("Remote control detected (the robot moved by itself / backwards / sideways): "
                                      "FOLLOW STOPPED so it does not fight you. Send 'follow N' again when you are "
                                      "ready.")
                        break
                cands = [o for o in self.objects(f["cls"].lower(), max_age=FOLLOW_FRESH_SEC)
                         if not o["nodepth"] and o.get("mx") is not None]
                best = min(cands, key=lambda o: math.hypot(o["mx"] - f["x"], o["my"] - f["y"]), default=None)
                jump = math.hypot(best["mx"] - f["x"], best["my"] - f["y"]) if best else 99.0
                unseen = max(0.0, time.time() - f["seen"] - period)
                reach = F.reacquire_reach(f["locked"], unseen, FOLLOW_JUMP_M, ASSOC_M, FOLLOW_REACQ_SPEED,
                                          FOLLOW_REACQ_MAX_M)
                if best and jump < reach:
                    if f["searching"]:
                        self.blackbox("FOLLOW REACQUIRED %s after %.1f s, %.2f m from the last position"
                                      % (f["cls"], unseen, jump))
                        if f.get("search_on"):
                            self.set_dynamic(False)      # ends THEIR rotation search, then follow on
                            self.set_dynamic(True)
                            f["search_on"] = False
                    a = FOLLOW_EMA if (f["locked"] and unseen <= 0.5) else 1.0
                    if self.last3d.get("t") == f.get("frame_t"):
                        a = 0.0           # the same camera frame as the last tick: nothing new to blend in
                    f["frame_t"] = self.last3d.get("t")
                    f.update(x=(1 - a) * f["x"] + a * best["mx"], y=(1 - a) * f["y"] + a * best["my"],
                             seen=time.time(), searching=False, locked=True)
                    px, py = f["x"], f["y"]
                    L = math.hypot(px - rx, py - ry)
                    bearing = G.bearing_deg(px, py, rx, ry, ryaw)
                    f["bearing"] = bearing
                    self.publish_mask(True, px, py)
                    gx, gy, gyaw, _ = G.goal_in_front(px, py, rx, ry, FOLLOW_GAP)
                    ahead = G.ahead_of_robot(gx, gy, rx, ry, ryaw)
                    v_ref = None
                    if f["turning"]:
                        what = "turning to face it"
                    elif L < FOLLOW_STOP_M:
                        self.hold("person too close (%.2f m)" % L)
                        what = "too close, stopped"
                    elif f["moving"] and abs(bearing) > FOLLOW_MAX_BEARING:
                        self.hold("person to the side (%.0f deg)" % bearing)
                        what = "to the side, stopped"
                    elif not f["moving"] and abs(bearing) > FOLLOW_TURN_DEG:
                        if time.time() - f["turned_at"] > FOLLOW_TURN_PAUSE:
                            self.turn_async(F.turn_request_deg(bearing, FOLLOW_TURN_LEAD_DEG))
                            what = "turning to face it"
                        else:
                            what = "to the side, waiting"
                    elif ahead >= (FOLLOW_KEEP_AHEAD if f["moving"] else FOLLOW_START_AHEAD):
                        v_ref = F.follow_speed(L, bearing, FOLLOW_NEAR_SPEED, FOLLOW_FAR_SPEED, FOLLOW_FAR_START_M,
                                               FOLLOW_FAR_FULL_M, FOLLOW_FACE_DEG, FOLLOW_MAX_BEARING,
                                               FOLLOW_MIN_SPEED)
                        self.speed_pub.publish(Float32(data=float(v_ref)))   # before the goal: planned at this speed
                        self.dyn_pub.publish(self.pose_stamped(gx, gy, gyaw))
                        f["moving"] = True
                        f["cmd_at"] = time.time()
                        what = "walking"
                    elif ahead < 0.0:
                        self.hold("goal behind the robot (%.2f m)" % ahead)
                        what = "waiting"
                    else:
                        if f["moving"]:
                            f["cmd_at"] = time.time()
                        f["moving"] = False
                        what = "close enough, waiting"
                    if what != f.get("said") or time.time() - f.get("said_at", 0.0) >= FOLLOW_REPORT_SEC:
                        f["said"], f["said_at"] = what, time.time()
                        self.blackbox("FOLLOW %s person=(%.2f, %.2f) L=%.2f bearing=%.0f robot=(%.2f, %.2f, %.0f deg) "
                                      "goal=(%.2f, %.2f) ahead=%.2f det=%.1fHz%s -> %s"
                                      % (f["cls"], px, py, L, bearing, rx, ry, math.degrees(ryaw), gx, gy, ahead,
                                         self.det_rate.hz(time.time()),
                                         " v_ref=%.2f" % v_ref if v_ref is not None else "", what))
                        self.say(C.follow_line(f["cls"], L, bearing, what))
                else:
                    if time.time() - f["seen"] > 1.0:
                        self.hold("person not seen for %.1f s" % (time.time() - f["seen"]))
                    if time.time() - f["seen"] > 2.0:
                        self.publish_mask(False)         # do not walk into a person we no longer see
                    if time.time() - f["seen"] > LOST_SEC and not f["searching"]:
                        f["searching"] = True
                        self.blackbox("FOLLOW LOST %s" % f["cls"])
                        how = self.start_search(f["bearing"]) if not f["turning"] else "search skipped (turning)"
                        self.blackbox("FOLLOW LOST: %s" % how)
                        self.say(C.follow_lost_line(f["cls"], LOST_SEC))
            except Exception as e:  # noqa: BLE001
                self.get_logger().warn("follow: %s" % e, throttle_duration_sec=5.0)

    def multi_go(self, cmd, tokens, dwell):
        from nav_interfaces.msg import Waypoint
        from nav_interfaces.srv import StartMission
        targets, missing = [], []
        for t in tokens:
            if re.match(r"^f\d+$", t):
                o = next((x for x in self.flo_alive() if x["id"].lower() == t), None)
                if o:
                    targets.append({"tag": o["id"], "name": o["name"], "mx": o["mx"], "my": o["my"],
                                    "standoff": standoff_for(o["name"])})
                else:
                    missing.append(t.upper())
            elif t.isdigit():
                o = next((x for x in self.numbered if x.get("n") == int(t)), None)
                if o and o.get("mx") is not None:
                    targets.append({"tag": "#" + t, "name": o["cls"], "mx": o["mx"], "my": o["my"],
                                    "standoff": standoff_for(o["cls"])})
                else:
                    missing.append("#" + t)
            else:
                missing.append(t)
        if missing:
            self.say("> %s\nUnknown: %s. F# come from Florence-2 (search first), numbers from the last YOLO 'list'."
                     % (cmd, ", ".join(missing)))
            return
        rx, ry = self.robot_xy()
        px, py = rx, ry
        wps, lines = [], []
        for i, t in enumerate(targets):
            L = math.hypot(t["mx"] - px, t["my"] - py)
            if i == 0 and L < t["standoff"] + 0.6:
                lines.append("  -  %s %s: only %.1f m away, skipped (already in front)" % (t["tag"], t["name"], L))
                continue
            g, how = self.reachable_goal(t["mx"], t["my"], px, py, t["standoff"])
            if g is None:
                lines.append("  -  %s %s: no free spot around it (%s), skipped" % (t["tag"], t["name"], how))
                continue
            w = Waypoint()
            w.x, w.y = g.pose.position.x, g.pose.position.y
            w.yaw = 2 * math.atan2(g.pose.orientation.z, g.pose.orientation.w)
            w.dwell_sec = float(dwell)
            w.name = "%s %s" % (t["tag"], t["name"])
            wps.append(w)
            lines.append(" %2d  %-18s goal %s" % (len(wps), w.name, how))
            px, py = w.x, w.y
        if not wps:
            self.say("> %s\nNo reachable stop:\n%s" % (cmd, "\n".join(lines)))
            return
        self.end_follow()
        try:
            self.cancel()
            time.sleep(0.5)
            if self.stopped():
                self.say("> %s\nCancelled: 'stop' arrived while planning." % cmd)
                return
            if self._cli_start is None:
                self._cli_start = self.create_client(StartMission, "/waypoint_manager/start_mission",
                                                     callback_group=self.cb)
            req = StartMission.Request()
            req.waypoints, req.loop, req.temporary = wps, False, False
            res = call_service(self._cli_start, req, 3.0)
        except Exception as e:  # noqa: BLE001
            self.say("> %s\nMission manager not available: %s" % (cmd, e))
            return
        if not res.success:
            self.say("> %s\nMission rejected: %s\n%s" % (cmd, res.message, "\n".join(lines)))
            return
        self.say("> %s\nMission started (%d stops, %.0f s at each, STOP cancels):\n%s"
                 % (cmd, len(wps), dwell, "\n".join(lines)))

    # ------------------------------------------------------------ commands
    def _on_command(self, msg):
        threading.Thread(target=self.handle_command, args=(msg.data,), daemon=True).start()

    def handle_command(self, text):   # NOT "handle": rclpy.Node uses self.handle internally
        c = C.parse_command(text, DWELL_SEC)
        if c["kind"] == "empty":
            return
        cmd, low = c["cmd"], c["low"]
        if c["kind"] == "stop":   # never queued behind a command that is still planning (ROS 1 queued it)
            self._run(c, cmd, low)
            return
        with self.lock:
            self._cmd_gen = self.stop_gen
            self._run(c, cmd, low)

    def _run(self, c, cmd, low):
        try:
            self._handle(c, cmd, low)
        except Exception as e:  # noqa: BLE001  (ROS 1 lost these in the thread; say it instead)
            self.get_logger().error("command %r: %s" % (cmd, e))
            self.say("> %s\nError: %s" % (cmd, e))

    def _handle(self, c, cmd, low):
        k = c["kind"]
        if k == "stop":
            self.stop_all("Stopped: no follow, follow mode off, mission cancelled, NeuPAN cleared.")
            return
        if k == "reset":
            self.reset_all(cmd)
            return
        if k == "forget":
            n = len(self.flo["objs"])
            self.flo["objs"] = []
            self.say("> %s\nForgot %d Florence-2 object(s)." % (cmd, n))
            return
        if k == "multi_go":
            self.multi_go(cmd, c["tokens"], c["dwell"])
            return
        if k == "florence":
            o = next((x for x in self.flo_alive() if x["id"].lower() == "f%d" % c["n"]), None)
            if o is None:
                self.say("> %s\nNo Florence-2 object F%d (search it first in the Florence-2 panel, or it expired)."
                         % (cmd, c["n"]))
                return
            if c["verb"] == "follow":
                self.say("> %s\nFlorence-2 objects are saved positions (a photo): use 'go %s'. To follow something "
                         "moving, use YOLO 'follow N'." % (cmd, o["id"]))
                return
            rx, ry = self.robot_xy()
            L = math.hypot(o["mx"] - rx, o["my"] - ry)
            so = standoff_for(o["name"])
            if L < so + 0.6:
                self.say("> %s\n%s %s is only %.1f m away: already in front of it." % (cmd, o["id"], o["name"], L))
                return
            g, how = self.reachable_goal(o["mx"], o["my"], rx, ry, so)
            if g is None:
                self.say("> %s\nCannot reach %s %s (%.1f m): no free spot around it (%s)."
                         % (cmd, o["id"], o["name"], L, how))
                return
            self.end_follow()
            if self.stopped():
                self.say("> %s\nCancelled: 'stop' arrived while planning." % cmd)
                return
            self.goal_pub.publish(g)
            self.say("> %s\nGoing to %s %s (%.1f m): goal %s, facing it." % (cmd, o["id"], o["name"], L, how))
            return
        if k == "number":
            n = c["n"]
            o = next((x for x in self.numbered if x.get("n") == n), None)
            if o is None or o.get("mx") is None:
                self.say("> %s\nNo object #%d with a map position. Send 'list' first." % (cmd, n))
                return
            rx, ry = self.robot_xy()
            if c["verb"] == "go":
                so = standoff_for(o["cls"])
                _, _, _, L = G.goal_in_front(o["mx"], o["my"], rx, ry, so)
                if L < so + 0.6:
                    self.say("> %s\n%s #%d is only %.1f m away: already in front of it." % (cmd, o["cls"], n, L))
                    return
                g, how = self.reachable_goal(o["mx"], o["my"], rx, ry, so)
                if g is None:
                    self.say("> %s\nCannot reach %s #%d (%.1f m, %s): no free spot around it (%s)."
                             % (cmd, o["cls"], n, L, o["side"], how))
                    return
                self.end_follow()
                if self.stopped():
                    self.say("> %s\nCancelled: 'stop' arrived while planning." % cmd)
                    return
                self.goal_pub.publish(g)
                self.say("> %s\nGoing to %s #%d (%.1f m, %s): goal %s, facing it."
                         % (cmd, o["cls"], n, L, o["side"], how))
            else:
                ok, m = self.set_dynamic(True)
                if not ok:
                    self.say("> %s\nCannot follow: %s" % (cmd, m))
                    return
                if self.stopped():
                    self.set_dynamic(False)
                    self.say("> %s\nCancelled: 'stop' arrived first." % cmd)
                    return
                self.follow["gen"] += 1
                self.follow.update(on=True, cls=o["cls"], x=o["mx"], y=o["my"], seen=time.time(), searching=False,
                                   moving=False, locked=False, turning=False, turned_at=0.0, prev=None,
                                   cmd_at=time.time(), bearing=0.0, search_on=False, odd=0, frame_t=None,
                                   said=None, said_at=0.0)
                self.blackbox("FOLLOW START %s #%d at map (%.2f, %.2f), %.2f m %s; robot=(%.2f, %.2f); loop %.0f Hz, "
                              "detections %.1f Hz"
                              % (o["cls"], n, o["mx"], o["my"], o["dist"], o["side"], rx, ry, FOLLOW_HZ,
                                 self.det_rate.hz(time.time())))
                threading.Thread(target=self.follow_loop, args=(self.follow["gen"],), daemon=True).start()
                self.say("> %s\nFollowing %s #%d (%.1f m, %s): it first turns to face them, walks when they are "
                         "> ~%.1f m away and stops ~%.1f m from them, never backwards. 'stop' to end."
                         % (cmd, o["cls"], n, o["dist"], o["side"], FOLLOW_GAP + FOLLOW_START_AHEAD,
                            FOLLOW_GAP + 0.45))
            return
        # list | <word> | anything else (ROS 1: typed into THEIR object_query_node, then our table)
        their = self.type_into_their_node(cmd)
        text = "> " + cmd + "\n"
        if C.shows_table(low):
            self.numbered.clear()
            m = self.last3d["msg"]
            objs = self.objects(None if low == "list" else low)
            text += C.table(objs, self.numbered, m is not None, time.time() - self.last3d.get("t", 0.0))
            if low == "list":
                text += self.flo_table()
            text += C.THEIR_CONSOLE_HEADER
        self.say(text + their)
        self.get_logger().info("yolo command: %s" % cmd)


def main(args=None):
    rclpy.init(args=args)
    node = YoloCmdBridge()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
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
