// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "rclcpp/rclcpp.hpp"

class SimTwistRelay : public rclcpp::Node
{
public:
  SimTwistRelay() : Node("sim_twist_relay")
  {
    pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/gz_cmd_vel", 10);
    sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::TwistStamped & msg) {
        pub_->publish(msg.twist);
      });
  }

private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimTwistRelay>());
  rclcpp::shutdown();
  return 0;
}
