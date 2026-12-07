// Copyright 2026 Datamentors. Licensed under the Apache License, Version 2.0.
//
// Publishes the TF  <odometry frame> -> odin1_level : the Odin1 sensor's position (odometry pose) with
// yaw only. pointcloud_to_laserscan, sliding_map and NeuPAN use this frame, so a swaying torso does not
// tilt the 2D height slice (3 deg = 7 cm at 1.3 m, 26 cm at 5 m) or the scan itself.
// The odometry pose is the Odin "imu" frame, which ons2_bringup ties to odin1_base_link by an identity
// static transform, so it is also the pose of the sensor frame.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float32.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "level_frame/level_math.hpp"

namespace level_frame
{

class LevelFrameNode : public rclcpp::Node
{
public:
  LevelFrameNode()
  : rclcpp::Node("level_frame")
  {
    const auto odom_topic = declare_parameter<std::string>("odom_topic", "/odin1/odometry");
    level_frame_ = declare_parameter<std::string>("level_frame", "odin1_level");
    max_tilt_deg_ = declare_parameter<double>("max_tilt_deg", 15.0);
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tilt_pub_ = create_publisher<std_msgs::msg::Float32>("~/tilt_deg", 1);
    sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic, rclcpp::QoS(5).best_effort(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {OnOdometry(*m);});
    RCLCPP_INFO(get_logger(), "level_frame: %s pose -> yaw-only TF %s -> %s", odom_topic.c_str(),
      "<odometry frame>", level_frame_.c_str());
  }

private:
  void OnOdometry(const nav_msgs::msg::Odometry & m)
  {
    const auto & o = m.pose.pose.orientation;
    const Quat q{o.x, o.y, o.z, o.w};
    const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
    if (!(n > 0.5) || !std::isfinite(n)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "odometry quaternion is not usable");
      return;
    }
    const Quat qn{q.x / n, q.y / n, q.z / n, q.w / n};

    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = m.header.stamp;
    t.header.frame_id = m.header.frame_id;
    t.child_frame_id = level_frame_;
    t.transform.translation.x = m.pose.pose.position.x;
    t.transform.translation.y = m.pose.pose.position.y;
    t.transform.translation.z = m.pose.pose.position.z;
    const Quat y = YawQuat(ForwardYaw(qn));
    t.transform.rotation.x = y.x;
    t.transform.rotation.y = y.y;
    t.transform.rotation.z = y.z;
    t.transform.rotation.w = y.w;
    tf_->sendTransform(t);

    const double tilt_deg = TiltAngle(qn) * 180.0 / M_PI;
    std_msgs::msg::Float32 d;
    d.data = static_cast<float>(tilt_deg);
    tilt_pub_->publish(d);
    if (tilt_deg > max_tilt_deg_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "torso tilt %.1f deg > %.1f: the level frame cannot keep the 2D scan reliable", tilt_deg,
        max_tilt_deg_);
    }
  }

  std::string level_frame_;
  double max_tilt_deg_ = 15.0;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr tilt_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr sub_;
};

}  // namespace level_frame

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<level_frame::LevelFrameNode>());
  rclcpp::shutdown();
  return 0;
}
