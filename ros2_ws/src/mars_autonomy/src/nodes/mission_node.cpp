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
#include "geometry_msgs/msg/polygon.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/mission_fsm.hpp"
#include "mars_autonomy/core/wind_estimator.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"
#if __has_include(<mavros_msgs/srv/command_long.hpp>)
#include <mavros_msgs/msg/state.hpp>
#include <mavros_msgs/msg/waypoint_list.hpp>
#include <mavros_msgs/srv/command_long.hpp>
#define HAS_MAVROS_MSGS 1
#else
#define HAS_MAVROS_MSGS 0
#endif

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
    cfg.drop_release_agl_m = this->declare_parameter("drop_release_agl_ft", 4.6) * mars_autonomy::core::kFeetToMeters;
    cfg.min_belly_clearance_m = this->declare_parameter("min_belly_clearance_ft", 5.0) * mars_autonomy::core::kFeetToMeters;
    cfg.min_sample_agl_m = this->declare_parameter("min_sample_agl_ft", 4.0) * mars_autonomy::core::kFeetToMeters;
    cfg.ceiling_is_local_agl = this->declare_parameter("ceiling_is_local_agl", false);
    cfg.cruise_speed_mps = std::clamp(this->declare_parameter("cruise_speed_mps", 2.2), 0.6, 4.0);
    cfg.avoid_lat_mps = std::clamp(this->declare_parameter("avoid_lat_mps", 1.25), 0.3, 2.5);
    cfg.avoid_hold_sec = std::clamp(this->declare_parameter("avoid_hold_sec", 0.8), 0.0, 3.0);
    low_batt_v_ = this->declare_parameter("low_batt_v", 14.0);
    odom_timeout_sec_ = std::clamp(this->declare_parameter("odom_timeout_sec", 0.45), 0.15, 3.0);
    vision_timeout_sec_ = std::clamp(this->declare_parameter("vision_timeout_sec", 3.0), 0.5, 10.0);
    use_mavros_servo_ = this->declare_parameter("use_mavros_servo", false);
    servo_channel_ = static_cast<float>(this->declare_parameter("servo_channel", 9.0));
    servo_open_pwm_ = static_cast<float>(this->declare_parameter("servo_open_pwm", 1900.0));
    cfg.center_tol_m = std::clamp(this->declare_parameter("center_tol_m", 0.30), 0.10, 0.80);
    cfg.drop_center_tol_m = std::clamp(this->declare_parameter("drop_center_tol_m", 0.06), 0.03, 0.20);
    cfg.drop_max_vel_mps = std::clamp(this->declare_parameter("drop_max_vel_mps", 0.14), 0.05, 0.50);
    cfg.drop_hold_sec = std::clamp(this->declare_parameter("drop_hold_sec", 0.6), 0.2, 3.0);
    cfg.wind_feedforward_gain = std::clamp(this->declare_parameter("wind_feedforward_gain", 0.95), 0.0, 1.0);
    cfg.wind_drag_coeff = std::clamp(this->declare_parameter("wind_drag_coeff", 0.18), 0.0, 1.0);
    cfg.dropper_offset_x_m = this->declare_parameter("dropper_offset_x_m", 0.0);
    cfg.dropper_offset_y_m = this->declare_parameter("dropper_offset_y_m", 0.0);
    cfg.sample_hold_sec = std::clamp(this->declare_parameter("sample_hold_sec", 3.0), 0.5, 15.0);
    cfg.dedup_radius_m = std::clamp(this->declare_parameter("dedup_radius_m", 2.8), 1.0, 6.0);
    cfg.lane_spacing_m = std::clamp(this->declare_parameter("lane_spacing_m", 4.2), 2.0, 8.0);
    cfg.boundary_margin_m = std::clamp(this->declare_parameter("boundary_margin_m", 1.5), 0.0, 5.0);
    cfg.visit_drop_ring = this->declare_parameter("visit_drop_ring", true);
    cfg.search_polygon_xy = this->declare_parameter("search_polygon_xy", std::vector<double>{});
    cfg_cached_ = cfg;
    use_mavros_state_guard_ = this->declare_parameter("use_mavros_state_guard", false);

    fsm_.configure(cfg);
    cmd_msg_.header.frame_id = "base_link";
    status_msg_.status_text.reserve(128);

    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        const double nx = msg->pose.pose.position.x;
        const double ny = msg->pose.pose.position.y;
        const double t_sec = this->now().seconds();
        if (has_odom_) {
          const double dt = t_sec - prev_odom_sec_;
          if (dt > 0.005 && dt < 0.25) {
            vx_odom_ = vx_odom_ * 0.5 + ((nx - odom_x_) / dt) * 0.5;
            vy_odom_ = vy_odom_ * 0.5 + ((ny - odom_y_) / dt) * 0.5;
          }
        }
        prev_odom_sec_ = t_sec;
        odom_x_ = nx;
        odom_y_ = ny;
        odom_z_ = msg->pose.pose.position.z;
        vz_odom_ = msg->twist.twist.linear.z;
        if (!home_datum_.settled() && std::abs(vz_odom_) < 0.15) {
          home_datum_.update(odom_z_);
        }
        double r = 0.0, p = 0.0;
        const auto & q = msg->pose.pose.orientation;
        mars_autonomy::core::quatToRpy(q.x, q.y, q.z, q.w, r, p, yaw_rad_);
        last_odom_rx_ = this->now();
        has_odom_ = true;
      });
    pixhawk_wind_sub_ = this->create_subscription<geometry_msgs::msg::TwistWithCovarianceStamped>(
      "/mavros/wind_estimation", sensor_qos,
      [this](const geometry_msgs::msg::TwistWithCovarianceStamped::SharedPtr msg) {
        const double wx = msg->twist.twist.linear.x;
        const double wy = msg->twist.twist.linear.y;
        if (std::isfinite(wx) && std::isfinite(wy)) {
          pixhawk_wind_vx_ = std::clamp(wx, -15.0, 15.0);
          pixhawk_wind_vy_ = std::clamp(wy, -15.0, 15.0);
          last_pixhawk_wind_ = this->now();
          has_pixhawk_wind_ = true;
        }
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
        last_perception_rx_ = this->now();
        has_perception_ = true;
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
    batt_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "/battery", sensor_qos,
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
        if (low_batt_v_ > 1.0 && msg->voltage > 3.0F && msg->voltage < static_cast<float>(low_batt_v_)) {
          battery_low_ = true;
        }
      });
    poly_sub_ = this->create_subscription<geometry_msgs::msg::Polygon>(
      "/gcs/uploaded_polygon", 10,
      [this](const geometry_msgs::msg::Polygon::SharedPtr msg) {
        std::vector<double> xy;
        xy.reserve(msg->points.size() * 2);
        for (const auto & pt : msg->points) {
          xy.push_back(static_cast<double>(pt.x));
          xy.push_back(static_cast<double>(pt.y));
        }
        if (fsm_.updateSearchPolygon(xy)) {
          RCLCPP_INFO(
            this->get_logger(), "Updated search polygon from GCS (%zu vertices, wps=%zu)",
            msg->points.size(), fsm_.waypointCount());
        }
      });
    gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/drone/gps_wgs84", sensor_qos,
      [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        if (!has_home_latlon_ && std::isfinite(msg->latitude) && std::isfinite(msg->longitude) &&
            std::abs(msg->latitude) > 1.0)
        {
          home_lat_ = msg->latitude;
          home_lon_ = msg->longitude;
          has_home_latlon_ = true;
        }
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    status_pub_ = this->create_publisher<drone_interfaces::msg::IsdcMissionStatus>("/science/mission_status", 10);
    vision_mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/science/vision_mode", 10);
    deploy_pub_ = this->create_publisher<std_msgs::msg::Bool>("/science/deploy_payload", 10);
    still_pub_ = this->create_publisher<std_msgs::msg::Bool>("/science/capture_still", 10);
#if HAS_MAVROS_MSGS
    mavros_state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10,
      [this](const mavros_msgs::msg::State::SharedPtr msg) {
        mavros_connected_ = msg->connected;
        mavros_armed_ = msg->armed;
        mavros_guided_ = (msg->mode == "GUIDED");
        has_mavros_state_ = true;
      });
    mavros_wp_sub_ = this->create_subscription<mavros_msgs::msg::WaypointList>(
      "/mavros/mission/waypoints", 10,
      [this](const mavros_msgs::msg::WaypointList::SharedPtr msg) {
        if (!has_home_latlon_ || msg->waypoints.size() < 3) {
          return;
        }
        std::vector<double> xy;
        xy.reserve(msg->waypoints.size() * 2);
        const double cos_lat = std::cos(home_lat_ * (mars_autonomy::core::kPi / 180.0));
        for (size_t i = 0; i < msg->waypoints.size(); ++i) {
          const auto & wp = msg->waypoints[i];
          if (i == 0 && msg->waypoints.size() >= 4 && std::abs(wp.x_lat - home_lat_) < 0.0001 &&
              std::abs(wp.y_long - home_lon_) < 0.0001)
          {
            continue;  // Skip ArduPilot seq=0 home slot if >=3 polygon points follow
          }
          if (std::abs(wp.x_lat) > 1.0) {
            xy.push_back((wp.y_long - home_lon_) * 111111.0 * cos_lat);
            xy.push_back((wp.x_lat - home_lat_) * 111111.0);
          }
        }
        if (fsm_.updateSearchPolygon(xy)) {
          RCLCPP_INFO(
            this->get_logger(), "Updated search polygon from MAVROS mission (%zu pts -> %zu wps)",
            xy.size() / 2, fsm_.waypointCount());
        }
      });
    if (use_mavros_servo_) {
      servo_client_ = this->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");
    }
#endif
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
#if HAS_MAVROS_MSGS
    if (use_mavros_state_guard_ && has_mavros_state_) {
      if (!mavros_armed_) {
        if (last_phase_ != mars_autonomy::core::MissionPhase::TAKEOFF) {
          fsm_.configure(cfg_cached_);
          last_phase_ = mars_autonomy::core::MissionPhase::TAKEOFF;
          prev_payload_released_ = false;
          servo_retries_left_ = 0;
        }
      }
      if (!mavros_connected_ || !mavros_armed_ || !mavros_guided_) {
        status_msg_.stamp = now;
        status_msg_.autonomy_mode = "PILOT_OVERRIDE_HOLD";
        status_msg_.phase = fsm_.phase() == mars_autonomy::core::MissionPhase::TAKEOFF ? "TAKEOFF" : "PAUSED";
        status_msg_.status_text = !mavros_connected_ ? "MAVROS_OFFLINE" : (!mavros_armed_ ? "DISARMED" : "NON_GUIDED_HOLD");
        status_pub_->publish(status_msg_);
        return;
      }
    }
#endif
    // Prefer Pixhawk 6C Mini EKF3 wind when fresh; otherwise use lightweight Pi fallback
    double wind_vx = 0.0;
    double wind_vy = 0.0;
    if (has_pixhawk_wind_ && (now - last_pixhawk_wind_).seconds() < 2.0) {
      wind_vx = pixhawk_wind_vx_;
      wind_vy = pixhawk_wind_vy_;
    } else {
      wind_est_.update(
        last_vx_world_cmd_, last_vy_world_cmd_, vx_odom_, vy_odom_,
        last_yaw_rate_, last_agl_m_, 0.05);
      wind_vx = wind_est_.windVx();
      wind_vy = wind_est_.windVy();
    }

    mars_autonomy::core::MissionInputs in;
    in.now_sec = now.seconds();
    in.dt_sec = 0.05;
    in.odom_x = odom_x_;
    in.odom_y = odom_y_;
    in.odom_z = odom_z_;
    in.vx_odom = vx_odom_;
    in.vy_odom = vy_odom_;
    in.vz_odom = vz_odom_;
    in.yaw_rad = yaw_rad_;
    in.home_z = home_datum_.homeZ();
    in.terrain_z = terrain_z_m_;
    in.wind_vx_mps = wind_vx;
    in.wind_vy_mps = wind_vy;
    in.battery_low = battery_low_;
    in.odom_stale = (now - last_odom_rx_).seconds() > odom_timeout_sec_;
    in.vision_stale = has_perception_ && ((now - last_perception_rx_).seconds() > vision_timeout_sec_);
    in.obstacle_looming = obstacle_looming_;
    in.steer_bias = steer_bias_;
    in.marks = marks_buf_.data();
    in.marks_count = marks_count_;

    const auto out = fsm_.step(in);
    last_vx_world_cmd_ = out.vx_world_cmd;
    last_vy_world_cmd_ = out.vy_world_cmd;
    last_yaw_rate_ = out.yaw_rate;
    last_agl_m_ = out.agl_m;

    if (out.phase != last_phase_) {
      RCLCPP_INFO(
        this->get_logger(), "Phase -> %s (zone=%zu, agl=%.2fm, home_z=%.2fm, wind=%.1fm/s)",
        out.phase_name, out.active_zone_idx + 1, out.agl_m, home_datum_.homeZ(),
        std::hypot(wind_vx, wind_vy));
      last_phase_ = out.phase;
    }

    vision_mode_msg_.data = out.vision_mode;
    vision_mode_pub_->publish(vision_mode_msg_);

    if (out.capture_still_pulse) {
      std_msgs::msg::Bool b;
      b.data = true;
      still_pub_->publish(b);
    }
    if (out.payload_released && !prev_payload_released_) {
      std_msgs::msg::Bool b;
      b.data = true;
      deploy_pub_->publish(b);
      servo_retries_left_ = 3;
      last_servo_try_sec_ = -10.0;
      RCLCPP_INFO(
        this->get_logger(), "Payload released! (agl=%.2fm, est_wind=(%.2f, %.2f)m/s)",
        out.agl_m, wind_vx, wind_vy);
    }
#if HAS_MAVROS_MSGS
    if (use_mavros_servo_ && servo_retries_left_ > 0 && (now.seconds() - last_servo_try_sec_) >= 0.20) {
      if (servo_client_ && servo_client_->service_is_ready()) {
        --servo_retries_left_;
        last_servo_try_sec_ = now.seconds();
        auto req = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
        req->command = 183;  // MAV_CMD_DO_SET_SERVO
        req->param1 = servo_channel_;
        req->param2 = servo_open_pwm_;
        servo_client_->async_send_request(
          req,
          [this](rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedFuture fut) {
            if (fut.valid() && fut.get()->success) {
              servo_retries_left_ = 0;
            }
          });
      }
    }
#endif
    prev_payload_released_ = out.payload_released;

    status_msg_.stamp = now;
    status_msg_.autonomy_mode = auto_execute_ ? "AUTO_GUIDED" : "MANUAL_ASSIST";
    status_msg_.phase = (out.phase == mars_autonomy::core::MissionPhase::ALTITUDE_SAMPLE)
      ? ("SAMPLE_ZONE_" + std::to_string(out.active_zone_idx + 1))
      : out.phase_name;
    status_msg_.active_zone_idx = static_cast<uint8_t>(std::min<size_t>(out.active_zone_idx + 1, 255));
    status_msg_.agl_m = static_cast<float>(out.agl_m);
    status_msg_.within_25ft_ceiling = out.within_25ft_ceiling;
    status_msg_.drop_zone_locked = out.drop_zone_locked;
    status_msg_.payload_released = out.payload_released;
    status_msg_.saved_stills_count = out.saved_stills_count;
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
  rclcpp::Subscription<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr pixhawk_wind_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr marks_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<drone_interfaces::msg::FlowStatus>::SharedPtr flow_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr batt_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Polygon>::SharedPtr poly_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<drone_interfaces::msg::IsdcMissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr vision_mode_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr deploy_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr still_pub_;
#if HAS_MAVROS_MSGS
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr mavros_state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::WaypointList>::SharedPtr mavros_wp_sub_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr servo_client_;
#endif
  rclcpp::TimerBase::SharedPtr timer_;

  mars_autonomy::core::HomeDatumEstimator home_datum_{8};
  mars_autonomy::core::WindEstimator wind_est_{1.2, 12.0};
  mars_autonomy::core::MissionConfig cfg_cached_{};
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
  double vx_odom_ = 0.0;
  double vy_odom_ = 0.0;
  double vz_odom_ = 0.0;
  double prev_odom_sec_ = 0.0;
  double yaw_rad_ = 0.0;
  double terrain_z_m_ = 0.0;
  double last_vx_world_cmd_ = 0.0;
  double last_vy_world_cmd_ = 0.0;
  double last_yaw_rate_ = 0.0;
  double last_agl_m_ = 0.0;
  double pixhawk_wind_vx_ = 0.0;
  double pixhawk_wind_vy_ = 0.0;
  bool has_pixhawk_wind_ = false;
  rclcpp::Time last_pixhawk_wind_{0, 0, RCL_ROS_TIME};
  bool obstacle_looming_ = false;
  bool battery_low_ = false;
  double low_batt_v_ = 14.0;
  double odom_timeout_sec_ = 0.45;
  double vision_timeout_sec_ = 3.0;
  bool has_perception_ = false;
  rclcpp::Time last_odom_rx_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_perception_rx_{0, 0, RCL_ROS_TIME};
  bool use_mavros_servo_ = false;
  float servo_channel_ = 9.0F;
  float servo_open_pwm_ = 1900.0F;
  double steer_bias_ = 0.0;
  bool has_odom_ = false;
  bool prev_payload_released_ = false;
  bool auto_execute_ = false;
  bool use_mavros_state_guard_ = false;
  bool has_mavros_state_ = false;
  bool mavros_connected_ = false;
  bool mavros_armed_ = false;
  bool mavros_guided_ = false;
  bool has_home_latlon_ = false;
  double home_lat_ = 12.8231;
  double home_lon_ = 77.5102;
  int servo_retries_left_ = 0;
  double last_servo_try_sec_ = -10.0;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MissionNode>());
  rclcpp::shutdown();
  return 0;
}
