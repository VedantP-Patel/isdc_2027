// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Relays /cmd_vel -> /gz_cmd_vel with configurable Martian wind disturbance for sim testing.

#include <chrono>
#include <cmath>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/vector3_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"

using namespace std::chrono_literals;

class SimTwistRelay : public rclcpp::Node
{
public:
  SimTwistRelay() : Node("sim_twist_relay")
  {
    wind_speed_mps_ = this->declare_parameter("wind_speed_mps", 0.0);
    wind_dir_deg_ = this->declare_parameter("wind_dir_deg", 35.0);
    gust_amp_mps_ = this->declare_parameter("gust_amp_mps", 0.0);

    pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/gz_cmd_vel", 10);
    wind_pub_ = this->create_publisher<geometry_msgs::msg::Vector3Stamped>("/sim/wind_vel", 10);

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        airborne_ = msg->pose.pose.position.z > 0.25;
        const auto & q = msg->pose.pose.orientation;
        const double siny = 2.0 * (q.w * q.z + q.x * q.y);
        const double cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        yaw_rad_ = std::atan2(siny, cosy);
      });

    sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::TwistStamped & msg) {
        geometry_msgs::msg::Twist out = msg.twist;
        const bool airborne = airborne_ || std::abs(out.linear.z) > 0.02;
        if (airborne && (wind_speed_mps_ > 0.01 || gust_amp_mps_ > 0.01)) {
          double wx = 0.0, wy = 0.0;
          computeWind(this->now().seconds(), wx, wy);
          const double cy = std::cos(yaw_rad_);
          const double sy = std::sin(yaw_rad_);
          out.linear.x += cy * wx + sy * wy;
          out.linear.y += -sy * wx + cy * wy;
        }
        pub_->publish(out);
      });

    wind_timer_ = this->create_wall_timer(
      50ms, [this]() {
        double wx = 0.0, wy = 0.0;
        computeWind(this->now().seconds(), wx, wy);
        geometry_msgs::msg::Vector3Stamped wmsg;
        wmsg.header.stamp = this->now();
        wmsg.header.frame_id = "odom";
        wmsg.vector.x = wx;
        wmsg.vector.y = wy;
        wmsg.vector.z = 0.0;
        wind_pub_->publish(wmsg);
      });
  }

private:
  void computeWind(double t_sec, double & wx, double & wy) const
  {
    const double rad = wind_dir_deg_ * (3.14159265358979323846 / 180.0);
    const double spd = std::max(0.0, wind_speed_mps_ + gust_amp_mps_ * std::sin(t_sec * 0.45));
    wx = spd * std::cos(rad);
    wy = spd * std::sin(rad);
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Publisher<geometry_msgs::msg::Vector3Stamped>::SharedPtr wind_pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_;
  rclcpp::TimerBase::SharedPtr wind_timer_;

  double wind_speed_mps_ = 0.0;
  double wind_dir_deg_ = 35.0;
  double gust_amp_mps_ = 0.0;
  double yaw_rad_ = 0.0;
  bool airborne_ = false;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTwistRelay>());
  rclcpp::shutdown();
  return 0;
}
