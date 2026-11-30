// Copyright 2026 Manifold Tech Ltd. (ROS 1 unitree_control) and Datamentors (ROS 2 port).
// Licensed under the Apache License, Version 2.0.
//
// ROS 2 port of ROS 1 unitree_control/unitree_vel_controller (node vel_to_sdk):
//   start:     SDK init, then (enable_motion) StandUp, 1 s, BalanceStand, 1 s, FreeWalk, FreeAvoid(false)
//   /cmd_vel:  SportClient::Move(linear.x, linear.y, angular.z), clamped to the profile limits (new)
//   stale:     no /cmd_vel for cmd_vel_timeout -> Move(0, 0, 0) once (new; ROS 1 had no timeout)
//   stop:      SIGINT / SIGTERM / end of spin -> StopMove, StandDown
//   service:   /unitree/classic_walk_mode (std_srvs/SetBool) -> SportClient::ClassicWalk
//   topic:     /unitree/sport_mode_state (std_msgs/Float32MultiArray, ROS 1 layout) from rt/sportmodestate
#include "leg_bridge_node.hpp"

#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "go2_leg_bridge/bridge_core.hpp"

namespace go2_leg_bridge
{

namespace
{
double SteadyNow()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class LegBridgeNode : public rclcpp::Node
{
public:
  LegBridgeNode()
  : rclcpp::Node("vel_to_sdk")
  {
    p_.enable_motion = declare_parameter<bool>("enable_motion", false);
    p_.stand_on_start = declare_parameter<bool>("stand_on_start", true);
    p_.free_walk = declare_parameter<bool>("free_walk", true);
    p_.free_avoid = declare_parameter<bool>("free_avoid", false);
    p_.sit_on_stop = declare_parameter<bool>("sit_on_stop", true);
    p_.settle_sec = declare_parameter<double>("settle_sec", 1.0);
    p_.max_linear_vel = declare_parameter<double>("max_linear_vel", 0.625);
    p_.max_angular_vel = declare_parameter<double>("max_angular_vel", 0.875);
    p_.cmd_vel_timeout = declare_parameter<double>("cmd_vel_timeout", 0.5);
    cmd_vel_topic_ = declare_parameter<std::string>("cmd_vel_topic", "/cmd_vel");
    state_topic_ = declare_parameter<std::string>("state_topic", "/unitree/sport_mode_state");
    declare_parameter<std::string>("network_interface", "auto");
    declare_parameter<double>("sdk_timeout_sec", 10.0);
    declare_parameter<std::string>("fake_call_log", "");
  }

  ~LegBridgeNode() override
  {
    if (core_) {core_->Shutdown();}
    // The SDK thread calls state_pub_ (declared after api_, so destroyed before it): stop the SDK first.
    core_.reset();
    api_.reset();
  }

  bool Setup(std::unique_ptr<SportApi> api)
  {
    api_ = std::move(api);
    auto logger = get_logger();
    core_ = std::make_unique<BridgeCore>(*api_, p_,
        [logger](BridgeCore::Level lv, const std::string & m) {
          if (lv == BridgeCore::Level::kError) {
            RCLCPP_ERROR(logger, "%s", m.c_str());
          } else if (lv == BridgeCore::Level::kWarn) {
            RCLCPP_WARN(logger, "%s", m.c_str());
          } else {
            RCLCPP_INFO(logger, "%s", m.c_str());
          }
        },
        [](double s) {std::this_thread::sleep_for(std::chrono::duration<double>(s));});

    state_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(state_topic_, 10);
    api_->SetStateCallback([this](const std::vector<float> & v) {
        std_msgs::msg::Float32MultiArray out;
        out.data = v;
        state_pub_->publish(out);
      });

    if (p_.enable_motion) {
      RCLCPP_WARN(get_logger(), "enable_motion=true: the Go2 STANDS UP now and walks on %s. Remote in hand.",
        cmd_vel_topic_.c_str());
    }
    if (!core_->Start()) {
      return false;
    }
    // Subscriptions only after the robot is up (ROS 1 order). Best effort depth 1 matches both reliable
    // and best-effort publishers (NeuPAN, atomic_move, safety gate, rosbridge/Foxglove teleop).
    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      cmd_vel_topic_, rclcpp::QoS(1).best_effort(),
      [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        core_->OnCmdVel(m->linear.x, m->linear.y, m->angular.z, SteadyNow());
        if (!p_.enable_motion) {
          RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
            "enable_motion=false: ignoring %s (%.2f, %.2f, %.2f)", cmd_vel_topic_.c_str(),
            m->linear.x, m->linear.y, m->angular.z);
        }
      });
    tick_timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {core_->Tick(SteadyNow());});
    walk_srv_ = create_service<std_srvs::srv::SetBool>("unitree/classic_walk_mode",
        [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
          RCLCPP_INFO(get_logger(), "Switching to %s mode", req->data ? "ClassicWalk" : "AI walk");
          const int32_t r = core_->ClassicWalk(req->data);
          res->success = (r == 0);
          res->message = std::string("Switch walk mode ") +
          (res->success ? "succeeded." : "failed with error code " + std::to_string(r));
        });
    RCLCPP_INFO(get_logger(), "vel_to_sdk ready (enable_motion=%s, cmd_vel=%s)",
      p_.enable_motion ? "true" : "false", cmd_vel_topic_.c_str());
    return true;
  }

  void ShutdownLegs()
  {
    tick_timer_.reset();
    cmd_sub_.reset();
    if (core_) {core_->Shutdown();}
  }

private:
  BridgeParams p_;
  std::string cmd_vel_topic_;
  std::string state_topic_;
  std::unique_ptr<SportApi> api_;
  std::unique_ptr<BridgeCore> core_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr state_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr walk_srv_;
};

int RunLegBridge(int argc, char ** argv, const ApiFactory & factory)
{
  // rclcpp's default signal handler covers SIGINT and SIGTERM: spin() returns, then we stop and sit
  // from the main thread (ROS 1 called the SDK from inside the signal handler).
  rclcpp::init(argc, argv);
  std::shared_ptr<LegBridgeNode> node;
  int rc = 0;
  bool up = false;
  try {
    node = std::make_shared<LegBridgeNode>();
    up = node->Setup(factory(*node));
    if (!up) {
      RCLCPP_FATAL(node->get_logger(), "leg bridge failed to start");
      rc = 1;
    }
  } catch (const std::exception & e) {
    // SIGINT/SIGTERM during start-up (the stand-up takes seconds) invalidates the context, and creating the
    // next ROS entity throws. Do not abort: fall through to stop and sit (if the legs already stood up).
    if (rclcpp::ok()) {throw;}  // not a shutdown: a real error
    std::fprintf(stderr, "[vel_to_sdk] start-up interrupted by shutdown (%s)\n", e.what());
  }
  if (up) {
    rclcpp::spin(node);
  }
  if (node) {
    RCLCPP_WARN(node->get_logger(), "shutting down: stop and sit");
    node->ShutdownLegs();
    node.reset();
  }
  if (rclcpp::ok()) {rclcpp::shutdown();}
  return rc;
}

}  // namespace go2_leg_bridge
