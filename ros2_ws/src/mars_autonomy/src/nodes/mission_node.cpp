// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Thin ROS 2 mission node wiring MissionControllerFsm, HomeDatumEstimator, and FlowStatus.

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <vector>

#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/isdc_mission_status.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/mission_fsm.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

using namespace std::chrono_literals;

class MissionNode : public rclcpp::Node
{
public:
  MissionNode() : Node("mission_node")
  {
    auto_execute_ = this->declare_parameter("auto_execute", false);

    mars_autonomy::core::MissionConfig cfg;
    cfg.target_altitudes_ft = this->declare_parameter(
      "target_altitudes_ft", std::vector<double>{10.0, 15.0, 20.0});
    cfg.max_auto_rel_z_m = std::min(
      mars_autonomy::core::kMaxAutoAglM,
      this->declare_parameter("max_auto_agl_ft", 23.0) * mars_autonomy::core::kFeetToMeters);
    cfg.search_agl_m = this->declare_parameter("search_agl_ft", 14.0) * mars_autonomy::core::kFeetToMeters;
    cfg.drop_ring_agl_m = this->declare_parameter("drop_ring_agl_ft", 6.5) * mars_autonomy::core::kFeetToMeters;
    cfg.min_belly_clearance_m = this->declare_parameter("min_belly_clearance_ft", 5.0) * mars_autonomy::core::kFeetToMeters;
    cfg.min_sample_agl_m = this->declare_parameter("min_sample_agl_ft", 4.0) * mars_autonomy::core::kFeetToMeters;
    cfg.ceiling_is_local_agl = this->declare_parameter("ceiling_is_local_agl", false);
    cfg.cruise_speed_mps = std::clamp(this->declare_parameter("cruise_speed_mps", 2.2), 0.6, 4.0);
    cfg.avoid_lat_mps = std::clamp(this->declare_parameter("avoid_lat_mps", 1.25), 0.3, 2.5);
    cfg.center_tol_m = std::clamp(this->declare_parameter("center_tol_m", 0.30), 0.10, 0.80);
    cfg.sample_hold_sec = std::clamp(this->declare_parameter("sample_hold_sec", 3.0), 0.5, 15.0);
    cfg.dedup_radius_m = std::clamp(this->declare_parameter("dedup_radius_m", 2.8), 1.0, 6.0);
    cfg.lane_spacing_m = std::clamp(this->declare_parameter("lane_spacing_m", 4.2), 2.0, 8.0);
    cfg.boundary_margin_m = std::clamp(this->declare_parameter("boundary_margin_m", 1.5), 0.0, 5.0);
    cfg.visit_drop_ring = this->declare_parameter("visit_drop_ring", true);
    cfg.search_polygon_xy = this->declare_parameter("search_polygon_xy", std::vector<double>{});

    fsm_.configure(cfg);
    cmd_msg_.header.frame_id = "base_link";
    status_msg_.status_text.reserve(128);

    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        odom_z_ = msg->pose.pose.position.z;
        vz_odom_ = msg->twist.twist.linear.z;
        if (!home_datum_.settled() && std::abs(vz_odom_) < 0.15) {
          home_datum_.update(odom_z_);
        }
        double r = 0.0, p = 0.0;
        const auto & q = msg->pose.pose.orientation;
        mars_autonomy::core::quatToRpy(q.x, q.y, q.z, q.w, r, p, yaw_rad_);
        has_odom_ = true;
      });
    marks_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/science/discovered_marks", 10,
      [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        marks_count_ = std::min<size_t>(msg->objects.size(), marks_buf_.size());
        for (size_t i = 0; i < marks_count_; ++i) {
          const auto & src = msg->objects[i];
          uint8_t k = 1;
          if (src.label == "drop_ring") {
            k = 2;
          } else if (src.label == "home_pad") {
            k = 3;
          }
          marks_buf_[i] = {k, src.x_world, src.y_world, src.threat_score};
        }
      });
    terrain_sub_ = this->create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_status", 10,
      [this](const drone_interfaces::msg::TerrainStatus::SharedPtr msg) {
        if (std::isfinite(msg->terrain_z_m) && msg->confidence > 0.15F) {
          terrain_z_m_ = static_cast<double>(msg->terrain_z_m);
        } else {
          terrain_z_m_ *= 0.95;
        }
      });
    flow_sub_ = this->create_subscription<drone_interfaces::msg::FlowStatus>(
      "/science/flow_status", 10,
      [this](const drone_interfaces::msg::FlowStatus::SharedPtr msg) {
        obstacle_looming_ = msg->obstacle_looming;
        steer_bias_ = static_cast<double>(msg->steer_bias);
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    status_pub_ = this->create_publisher<drone_interfaces::msg::IsdcMissionStatus>("/science/mission_status", 10);
    vision_mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/science/vision_mode", 10);
    timer_ = this->create_timer(50ms, std::bind(&MissionNode::tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "MissionNode ready (wps=%zu, auto_execute=%s)",
      fsm_.waypointCount(), auto_execute_ ? "true" : "false");
  }

private:
  void tick()
  {
    if (!has_odom_ || !home_datum_.locked()) {
      return;
    }
    const rclcpp::Time now = this->now();
    mars_autonomy::core::MissionInputs in;
    in.now_sec = now.seconds();
    in.dt_sec = 0.05;
    in.odom_x = odom_x_;
    in.odom_y = odom_y_;
    in.odom_z = odom_z_;
    in.vz_odom = vz_odom_;
    in.yaw_rad = yaw_rad_;
    in.home_z = home_datum_.homeZ();
    in.terrain_z = terrain_z_m_;
    in.obstacle_looming = obstacle_looming_;
    in.steer_bias = steer_bias_;
    in.marks = marks_buf_.data();
    in.marks_count = marks_count_;

    const auto out = fsm_.step(in);

    if (out.phase != last_phase_) {
      RCLCPP_INFO(
        this->get_logger(), "Phase -> %s (zone=%zu, agl=%.2fm, home_z=%.2fm)",
        out.phase_name, out.active_zone_idx + 1, out.agl_m, home_datum_.homeZ());
      last_phase_ = out.phase;
    }

    vision_mode_msg_.data = out.vision_mode;
    vision_mode_pub_->publish(vision_mode_msg_);

    status_msg_.stamp = now;
    status_msg_.autonomy_mode = auto_execute_ ? "AUTO_GUIDED" : "MANUAL_ASSIST";
    status_msg_.phase = (out.phase == mars_autonomy::core::MissionPhase::ALTITUDE_SAMPLE)
      ? ("SAMPLE_ZONE_" + std::to_string(out.active_zone_idx + 1))
      : out.phase_name;
    status_msg_.active_zone_idx = static_cast<uint8_t>(std::min<size_t>(out.active_zone_idx + 1, 255));
    status_msg_.agl_m = static_cast<float>(out.agl_m);
    status_msg_.within_25ft_ceiling = out.within_25ft_ceiling;
    status_msg_.drop_zone_locked = out.drop_zone_locked;
    status_msg_.payload_released = false;
    status_msg_.status_text = out.status_text;
    status_pub_->publish(status_msg_);

    if (!auto_execute_) {
      return;
    }

    cmd_msg_.header.stamp = now;
    cmd_msg_.twist.linear.x = out.vx_body;
    cmd_msg_.twist.linear.y = out.vy_body;
    cmd_msg_.twist.linear.z = out.vz_cmd;
    cmd_msg_.twist.angular.z = out.yaw_rate;
    cmd_pub_->publish(cmd_msg_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr marks_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<drone_interfaces::msg::IsdcMissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr vision_mode_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  mars_autonomy::core::HomeDatumEstimator home_datum_{8};
  mars_autonomy::core::MissionControllerFsm fsm_{};
  mars_autonomy::core::MissionPhase last_phase_ = mars_autonomy::core::MissionPhase::TAKEOFF;

  std::array<mars_autonomy::core::MarkObservation, 16> marks_buf_{};
  size_t marks_count_ = 0;

  geometry_msgs::msg::TwistStamped cmd_msg_{};
  drone_interfaces::msg::IsdcMissionStatus status_msg_{};
  std_msgs::msg::UInt8 vision_mode_msg_{};

  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_z_ = 0.0;
  double vz_odom_ = 0.0;
  double yaw_rad_ = 0.0;
  double terrain_z_m_ = 0.0;
  bool obstacle_looming_ = false;
  double steer_bias_ = 0.0;
  bool has_odom_ = false;
  bool auto_execute_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
