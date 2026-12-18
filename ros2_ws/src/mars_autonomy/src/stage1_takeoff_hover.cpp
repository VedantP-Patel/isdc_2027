// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Stage 1: Minimal Zero-Allocation Takeoff -> Hover -> Land Node.
// Read every line here and tweak target_agl_ft / kp_z / hover_sec to tune vertical control.

#include <algorithm>
#include <chrono>
#include <cmath>

#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mars_autonomy/compat.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class Stage1TakeoffHover : public rclcpp::Node
{
public:
  Stage1TakeoffHover() : Node("stage1_takeoff_hover")
  {
    target_agl_m_ = this->declare_parameter("target_agl_ft", 10.0) * mars_autonomy::kFeetToMeters;
    hover_sec_ = this->declare_parameter("hover_sec", 5.0);
    kp_z_ = this->declare_parameter("kp_z", 0.90);

    // Pre-set static TwistStamped header frame once (zero string heap churn inside 20 Hz loop)
    cmd_msg_.header.frame_id = "base_link";

    // Explicit BestEffort QoS works identically on Ubuntu 22.04 Humble, 24.04 Jazzy & 26.04 Lyrical
    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        z_m_ = std::max(0.0, msg->pose.pose.position.z);
        has_odom_ = true;
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    timer_ = this->create_timer(50ms, std::bind(&Stage1TakeoffHover::tick, this));

    RCLCPP_INFO(
      this->get_logger(), "Stage 1 ready: target=%.2f m (%.1f ft), hover=%.1f s, ceiling=%.1f ft",
      target_agl_m_, target_agl_m_ * mars_autonomy::kMetersToFeet, hover_sec_,
      mars_autonomy::kMaxAutoAglM * mars_autonomy::kMetersToFeet);
  }

private:
  enum class Phase { CLIMB, HOVER, LAND, DONE };

  void tick()
  {
    if (!has_odom_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "No odometry yet, waiting...");
      return;
    }

    double vz = 0.0;
    switch (phase_) {
      case Phase::CLIMB:
        vz = std::clamp((target_agl_m_ - z_m_) * kp_z_, -0.5, 0.95);
        if (std::abs(z_m_ - target_agl_m_) < 0.20) {
          phase_ = Phase::HOVER;
          hover_start_ = this->now();
          RCLCPP_INFO(
            this->get_logger(), "Reached %.2f m (%.1f ft) -> HOVER",
            z_m_, z_m_ * mars_autonomy::kMetersToFeet);
        }
        break;

      case Phase::HOVER:
        vz = std::clamp((target_agl_m_ - z_m_) * kp_z_, -0.4, 0.4);
        if ((this->now() - hover_start_).seconds() >= hover_sec_) {
          phase_ = Phase::LAND;
          RCLCPP_INFO(this->get_logger(), "Hover complete -> LAND");
        }
        break;

      case Phase::LAND:
        vz = -0.55;
        if (z_m_ < 0.25) {
          phase_ = Phase::DONE;
          vz = 0.0;
          RCLCPP_INFO(this->get_logger(), "Landed safely (AGL=%.2f m).", z_m_);
        }
        break;

      case Phase::DONE:
        vz = 0.0;
        break;
    }

    cmd_msg_.header.stamp = this->now();
    cmd_msg_.twist.linear.x = 0.0;
    cmd_msg_.twist.linear.y = 0.0;
    cmd_msg_.twist.linear.z = mars_autonomy::clampCeilingVz(z_m_, vz);
    cmd_msg_.twist.angular.z = 0.0;
    cmd_pub_->publish(cmd_msg_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::TwistStamped cmd_msg_{};
  Phase phase_ = Phase::CLIMB;
  rclcpp::Time hover_start_{0, 0, RCL_ROS_TIME};
  double z_m_ = 0.0;
  double target_agl_m_ = 3.048;
  double hover_sec_ = 5.0;
  double kp_z_ = 0.90;
  bool has_odom_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Stage1TakeoffHover>());
  rclcpp::shutdown();
  return 0;
}
