// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Minimal takeoff -> hover -> touchdown sanity node (supports non-zero home_z datum).

#include <algorithm>
#include <chrono>
#include <cmath>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/math_projection.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class HoverSafetyNode : public rclcpp::Node
{
public:
  HoverSafetyNode() : Node("hover_safety_node")
  {
    target_agl_m_ =
      this->declare_parameter("target_agl_ft", 10.0) * mars_autonomy::core::kFeetToMeters;
    hover_sec_ = this->declare_parameter("hover_sec", 5.0);
    kp_z_ = this->declare_parameter("kp_z", 0.90);

    cmd_msg_.header.frame_id = "base_link";
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_z_ = msg->pose.pose.position.z;
        vz_odom_ = msg->twist.twist.linear.z;
        if (!home_datum_.settled() && std::abs(vz_odom_) < 0.15) {
          home_datum_.update(odom_z_);
        }
        has_odom_ = true;
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    timer_ = this->create_timer(50ms, std::bind(&HoverSafetyNode::tick, this));
  }

private:
  enum class Phase { CLIMB, HOVER, LAND, DONE };

  void tick()
  {
    if (!has_odom_ || !home_datum_.locked()) {
      return;
    }
    const double rel_z = home_datum_.relZ(odom_z_);
    double vz = 0.0;
    switch (phase_) {
      case Phase::CLIMB:
        vz = std::clamp((target_agl_m_ - rel_z) * kp_z_, -0.5, 0.95);
        if (std::abs(rel_z - target_agl_m_) < 0.20) {
          phase_ = Phase::HOVER;
          hover_start_ = this->now();
        }
        break;
      case Phase::HOVER:
        vz = std::clamp((target_agl_m_ - rel_z) * kp_z_, -0.4, 0.4);
        if ((this->now() - hover_start_).seconds() >= hover_sec_) {
          phase_ = Phase::LAND;
          touchdown_.reset();
        }
        break;
      case Phase::LAND:
        vz = -0.55;
        if (touchdown_.update(std::max(0.0, rel_z), vz_odom_, 0.05)) {
          phase_ = Phase::DONE;
          vz = 0.0;
        }
        break;
      case Phase::DONE:
        vz = 0.0;
        break;
    }

    cmd_msg_.header.stamp = this->now();
    cmd_msg_.twist.linear.x = 0.0;
    cmd_msg_.twist.linear.y = 0.0;
    cmd_msg_.twist.linear.z = mars_autonomy::core::clampCeilingVz(rel_z, vz);
    cmd_msg_.twist.angular.z = 0.0;
    cmd_pub_->publish(cmd_msg_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  mars_autonomy::core::HomeDatumEstimator home_datum_{8};
  mars_autonomy::core::TouchdownDetector touchdown_{0.55};
  geometry_msgs::msg::TwistStamped cmd_msg_{};
  Phase phase_ = Phase::CLIMB;
  rclcpp::Time hover_start_{0, 0, RCL_ROS_TIME};
  double odom_z_ = 0.0;
  double vz_odom_ = 0.0;
  double target_agl_m_ = 3.048;
  double hover_sec_ = 5.0;
  double kp_z_ = 0.90;
  bool has_odom_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<HoverSafetyNode>());
  rclcpp::shutdown();
  return 0;
}
