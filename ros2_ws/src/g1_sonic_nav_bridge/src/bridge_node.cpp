// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// ROS 2 wrapper around NavCore: /cmd_vel + odometry yaw in, SONIC planner frames out at rate_hz.
// Safe by default: enable_output=false (nothing is sent, frames are only counted) and the bridge starts
// disarmed. It never sends SONIC start/stop/command.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>

#include "g1_sonic_nav_bridge/frame_sink.hpp"
#include "g1_sonic_nav_bridge/nav_core.hpp"

namespace g1_sonic_nav
{

namespace
{
double SteadyNow()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

double YawOf(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
}
}  // namespace

class BridgeNode : public rclcpp::Node
{
public:
  BridgeNode()
  : rclcpp::Node("g1_sonic_nav_bridge")
  {
    NavParams p;
    p.speed_floor = declare_parameter<double>("speed_floor", p.speed_floor);
    p.speed_cap = declare_parameter<double>("speed_cap", p.speed_cap);
    p.lateral_cap = declare_parameter<double>("lateral_cap", p.lateral_cap);
    p.yaw_rate_cap = declare_parameter<double>("yaw_rate_cap", p.yaw_rate_cap);
    p.turn_deadband = declare_parameter<double>("turn_deadband", p.turn_deadband);
    p.max_accel = declare_parameter<double>("max_accel", p.max_accel);
    p.walk_exit_ratio = declare_parameter<double>("walk_exit_ratio", p.walk_exit_ratio);
    p.stale_timeout = declare_parameter<double>("stale_timeout", p.stale_timeout);
    p.odom_timeout = declare_parameter<double>("odom_timeout", p.odom_timeout);
    p.yaw_lead_max = declare_parameter<double>("yaw_lead_max", p.yaw_lead_max);
    p.direction_hysteresis = declare_parameter<double>("direction_hysteresis", p.direction_hysteresis);
    p.facing_hysteresis = declare_parameter<double>("facing_hysteresis", p.facing_hysteresis);
    p.speed_hysteresis = declare_parameter<double>("speed_hysteresis", p.speed_hysteresis);
    p.turn_in_place = declare_parameter<bool>("turn_in_place", p.turn_in_place);
    core_ = std::make_unique<NavCore>(p);

    const auto cmd_topic = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odin1/odometry");
    const double rate = declare_parameter<double>("rate_hz", 10.0);
    enable_output_ = declare_parameter<bool>("enable_output", false);
    const auto sink_kind = declare_parameter<std::string>("sink", "none");      // none | zmq_push | zmq_pub
    const auto endpoint = declare_parameter<std::string>("endpoint", "tcp://127.0.0.1:5560");

    if (sink_kind == "zmq_push" || sink_kind == "zmq_pub") {
      std::string err;
      sink_ = MakeZmqSink(sink_kind == "zmq_pub" ? ZmqKind::kPub : ZmqKind::kPush, endpoint, &err);
      if (!sink_) {
        RCLCPP_ERROR(get_logger(), "sink %s %s: %s (frames are only counted)", sink_kind.c_str(),
          endpoint.c_str(), err.c_str());
      }
    } else if (sink_kind != "none") {
      RCLCPP_ERROR(get_logger(), "unknown sink '%s' (none | zmq_push | zmq_pub)", sink_kind.c_str());
    }

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_topic, rclcpp::QoS(1).best_effort(),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        core_->OnCmdVel(m->linear.x, m->linear.y, m->angular.z, SteadyNow());
      });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(5).best_effort(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
        core_->OnHeading(YawOf(m->pose.pose.orientation), SteadyNow());
      });
    status_pub_ = create_publisher<std_msgs::msg::String>("~/status", 1);

    arm_srv_ = create_service<std_srvs::srv::Trigger>("~/arm",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          core_->Arm(SteadyNow());
          RCLCPP_WARN(get_logger(), "ARMED: /cmd_vel now drives SONIC planner frames (%s)",
            enable_output_ ? "output ENABLED" : "enable_output=false: nothing is sent");
          res->success = true;
          res->message = enable_output_ ? "armed" : "armed (enable_output=false: nothing is sent)";
        });
    disarm_srv_ = create_service<std_srvs::srv::Trigger>("~/disarm",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          Disarm("service");
          res->success = true;
          res->message = "disarmed (IDLE sent)";
        });
    rezero_srv_ = create_service<std_srvs::srv::Trigger>("~/rezero",
        [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          core_->Rezero(SteadyNow());
          res->success = true;
          res->message = "planner frame re-zeroed";
        });

    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {Tick();});
    status_timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {PublishStatus();});
    RCLCPP_INFO(get_logger(), "g1_sonic_nav_bridge ready: %s + %s @ %.0f Hz, sink=%s, enable_output=%s, DISARMED",
      cmd_topic.c_str(), odom_topic.c_str(), rate, sink_kind.c_str(), enable_output_ ? "true" : "false");
  }

  ~BridgeNode() override
  {
    if (core_ && core_->armed()) {Disarm("shutdown");}
  }

private:
  void Emit(const PlannerCommand & c)
  {
    ++frames_;
    if (!enable_output_) {return;}
    if (!sink_ || !sink_->Send(BuildPlannerFrame(c))) {++dropped_;}
  }

  void Tick()
  {
    if (const auto c = core_->Tick(SteadyNow())) {Emit(*c);}
  }

  void Disarm(const char * why)
  {
    core_->Disarm();
    Emit(core_->IdleCommand());   // one explicit IDLE; SONIC's 1 s auto-IDLE is only the backstop
    RCLCPP_WARN(get_logger(), "DISARMED (%s): IDLE sent", why);
  }

  void PublishStatus()
  {
    const auto s = core_->Status(SteadyNow());
    char buf[256];
    std::snprintf(buf, sizeof buf,
      "{\"armed\":%s,\"walking\":%s,\"cmd_fresh\":%s,\"heading_valid\":%s,\"mode\":%d,\"speed\":%.2f,"
      "\"heading\":%.3f,\"target_yaw\":%.3f,\"output\":%s,\"frames\":%llu,\"dropped\":%llu}",
      s.armed ? "true" : "false", s.walking ? "true" : "false", s.cmd_fresh ? "true" : "false",
      s.heading_valid ? "true" : "false", s.mode, s.speed, s.heading, s.target_yaw,
      enable_output_ ? "true" : "false", static_cast<unsigned long long>(frames_),
      static_cast<unsigned long long>(dropped_));
    std_msgs::msg::String m;
    m.data = buf;
    status_pub_->publish(m);
  }

  std::unique_ptr<NavCore> core_;
  std::unique_ptr<FrameSink> sink_;
  bool enable_output_ = false;
  uint64_t frames_ = 0, dropped_ = 0;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr arm_srv_, disarm_srv_, rezero_srv_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_;
};

}  // namespace g1_sonic_nav

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  {
    auto node = std::make_shared<g1_sonic_nav::BridgeNode>();
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
