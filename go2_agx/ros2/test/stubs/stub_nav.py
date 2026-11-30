#!/usr/bin/env python3
"""Stub of the ONS2 services the Go2 nodes call, with the real ROS 2 names and types (nav_interfaces,
atomic_move, std_srvs). Every call is echoed as JSON on /stub/calls so the check can see it.
  /map_planner/plan (nav_interfaces/srv/PlanPath)      success unless the goal x > 50
  /waypoint_manager/{cancel} (Trigger), /set_dynamic_mode (SetBool), /start_mission (StartMission)
  /atomic_move/turn (atomic_move/srv/Turn)
  /move_base_simple/goal -> /waypoint_manager/status NAVIGATING (nav_interfaces/msg/MissionStatus, 2 Hz)"""
import json

import rclpy
from atomic_move.srv import Turn
from geometry_msgs.msg import PoseStamped
from nav_interfaces.msg import MissionStatus
from nav_interfaces.srv import PlanPath, StartMission
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger


class StubNav(Node):
    def __init__(self):
        super().__init__("stub_nav")
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.calls = self.create_publisher(String, "/stub/calls", 50)
        self.status_pub = self.create_publisher(MissionStatus, "/waypoint_manager/status", latched)
        self.st = MissionStatus(state="IDLE")
        self.create_service(PlanPath, "/map_planner/plan", self.plan)
        self.create_service(Trigger, "/waypoint_manager/cancel", self.cancel)
        self.create_service(SetBool, "/waypoint_manager/set_dynamic_mode", self.dyn)
        self.create_service(StartMission, "/waypoint_manager/start_mission", self.start)
        self.create_service(Turn, "/atomic_move/turn", self.turn)
        self.create_subscription(PoseStamped, "/move_base_simple/goal", self.goal, 1)
        self.create_subscription(PoseStamped, "/waypoint_manager/dynamic_goal", self.dgoal, 1)
        self.create_timer(0.5, lambda: self.status_pub.publish(self.st))
        self.n = 0

    def log(self, **kw):
        self.calls.publish(String(data=json.dumps(kw)))

    def plan(self, req, res):
        p = req.goal.pose.position
        res.success = p.x <= 50.0
        res.message = "ok" if res.success else "GOAL_OCCUPIED"
        res.path.header.frame_id = "map"
        if res.success:
            res.path.poses = [req.goal]
        self.log(service="/map_planner/plan", x=p.x, y=p.y, frame=req.goal.header.frame_id,
                 shadow_only=req.shadow_only, success=res.success)
        return res

    def cancel(self, req, res):
        self.st = MissionStatus(state="CANCELLED")
        res.success, res.message = True, "cancelled"
        self.log(service="/waypoint_manager/cancel")
        return res

    def dyn(self, req, res):
        self.st = MissionStatus(state="DYNAMIC" if req.data else "IDLE")
        res.success, res.message = True, "dynamic %s" % ("on" if req.data else "off")
        self.log(service="/waypoint_manager/set_dynamic_mode", data=req.data)
        return res

    def start(self, req, res):
        self.n += 1
        res.success, res.message, res.mission_id = True, "started", "mission_stub_%d" % self.n
        self.log(service="/waypoint_manager/start_mission", n=len(req.waypoints))
        return res

    def turn(self, req, res):
        res.success, res.message = True, "TURN_DONE (stub)"
        self.log(service="/atomic_move/turn", angle=req.angle)
        return res

    def goal(self, g):
        self.n += 1
        p = g.pose.position
        st = MissionStatus(state="NAVIGATING", mission_id="mission_stub_%d" % self.n, total_waypoints=1)
        st.current_target = g.pose
        st.distance_to_target_m = 1.2
        self.st = st
        self.log(topic="/move_base_simple/goal", x=p.x, y=p.y, frame=g.header.frame_id)

    def dgoal(self, g):
        self.log(topic="/waypoint_manager/dynamic_goal", x=g.pose.position.x, y=g.pose.position.y)


def main():
    rclpy.init()
    rclpy.spin(StubNav())


if __name__ == "__main__":
    main()
