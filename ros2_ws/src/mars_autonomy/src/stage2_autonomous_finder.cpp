// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Thin ROS 2 Stage 2 mission node wiring SpiralSearchPlanner, VisitedMarkMemory, and Terrain Safety.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "drone_interfaces/msg/isdc_mission_status.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "mars_autonomy/compat.hpp"
#include "mars_autonomy/core/spiral_planner.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/u_int8.hpp"

using namespace std::chrono_literals;

class Stage2AutonomousFinder : public rclcpp::Node
{
public:
  Stage2AutonomousFinder() : Node("stage2_autonomous_finder")
  {
    auto_execute_ = this->declare_parameter("auto_execute", false);
    target_altitudes_ft_ = this->declare_parameter(
      "target_altitudes_ft", std::vector<double>{10.0, 15.0, 20.0});
    max_auto_z_m_ = std::min(
      mars_autonomy::kMaxAutoAglM,
      this->declare_parameter("max_auto_agl_ft", 23.0) * mars_autonomy::kFeetToMeters);
    const double max_ft = max_auto_z_m_ * mars_autonomy::kMetersToFeet;
    mars_autonomy::clampAltitudeListFt(target_altitudes_ft_, 4.0, max_ft);

    search_agl_m_ = std::clamp(
      this->declare_parameter("search_agl_ft", 14.0), 6.0, max_ft) * mars_autonomy::kFeetToMeters;
    drop_ring_agl_m_ = std::clamp(
      this->declare_parameter("drop_ring_agl_ft", 6.5), 4.0, max_ft) * mars_autonomy::kFeetToMeters;
    min_belly_clearance_m_ = std::max(
      1.0, this->declare_parameter("min_belly_clearance_ft", 5.0) * mars_autonomy::kFeetToMeters);
    min_sample_agl_m_ = std::max(
      0.9, this->declare_parameter("min_sample_agl_ft", 4.0) * mars_autonomy::kFeetToMeters);
    ceiling_is_local_agl_ = this->declare_parameter("ceiling_is_local_agl", false);

    const double half_span = std::clamp(this->declare_parameter("search_half_span_m", 21.0), 6.0, 45.0);
    const double lane_spacing = std::clamp(this->declare_parameter("lane_spacing_m", 4.2), 2.0, 8.0);
    cruise_speed_mps_ = std::clamp(this->declare_parameter("cruise_speed_mps", 2.2), 0.6, 4.0);
    visited_.setDedupRadius(std::clamp(this->declare_parameter("dedup_radius_m", 2.8), 1.0, 6.0));
    center_tol_m_ = std::clamp(this->declare_parameter("center_tol_m", 0.30), 0.10, 0.80);
    sample_hold_sec_ = std::clamp(this->declare_parameter("sample_hold_sec", 3.0), 0.5, 15.0);
    visit_drop_ring_ = this->declare_parameter("visit_drop_ring", true);

    spiral_.build(half_span, lane_spacing);
    cmd_msg_.header.frame_id = "base_link";
    status_msg_.status_text.reserve(128);

    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(5)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        odom_x_ = msg->pose.pose.position.x;
        odom_y_ = msg->pose.pose.position.y;
        odom_z_ = std::max(0.0, msg->pose.pose.position.z);
        double r = 0.0, p = 0.0;
        const auto & q = msg->pose.pose.orientation;
        mars_autonomy::quatToRpy(q.x, q.y, q.z, q.w, r, p, yaw_rad_);
        has_odom_ = true;
      });
    marks_sub_ = this->create_subscription<drone_interfaces::msg::WorldObjects>(
      "/science/discovered_marks", 10,
      [this](const drone_interfaces::msg::WorldObjects::SharedPtr msg) {
        latest_marks_ = *msg;
        has_marks_ = true;
      });
    terrain_sub_ = this->create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_status", 10,
      [this](const drone_interfaces::msg::TerrainStatus::SharedPtr msg) {
        if (std::isfinite(msg->terrain_z_m) && msg->confidence > 0.15F) {
          terrain_z_m_ = std::max(0.0, static_cast<double>(msg->terrain_z_m));
        }
      });

    cmd_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    status_pub_ = this->create_publisher<drone_interfaces::msg::IsdcMissionStatus>("/science/mission_status", 10);
    vision_mode_pub_ = this->create_publisher<std_msgs::msg::UInt8>("/science/vision_mode", 10);
    timer_ = this->create_timer(50ms, std::bind(&Stage2AutonomousFinder::tick, this));

    RCLCPP_INFO(
      this->get_logger(),
      "Stage 2 Finder ready: %zu target altitudes (first=%.1fft), search=%.1fft, auto_execute=%s",
      target_altitudes_ft_.size(), target_altitudes_ft_.front(),
      search_agl_m_ * mars_autonomy::kMetersToFeet, auto_execute_ ? "true" : "false");
  }

private:
  enum class Phase
  {
    TAKEOFF,
    SEARCH_SWEEP,
    APPROACH_MARK,
    CENTER_OVER_MARK,
    ALTITUDE_SAMPLE,
    SEARCH_DROP_RING,
    CENTER_DROP_RING,
    RTL_HOME,
    LAND,
    DONE
  };

  bool findBestMark(const char * label, bool require_nadir, double & out_x, double & out_y, double & out_score) const
  {
    if (!has_marks_) {
      return false;
    }
    bool found = false;
    double best_metric = 1e9;
    for (const auto & obj : latest_marks_.objects) {
      if (obj.label != label) {
        continue;
      }
      if (require_nadir && obj.threat_score < 0.85F) {
        continue;
      }
      if (std::string(label) == "cone" && visited_.isVisited(obj.x_world, obj.y_world)) {
        continue;
      }
      const double dist = std::hypot(obj.x_world - odom_x_, obj.y_world - odom_y_);
      const double metric = dist - (obj.threat_score > 0.85F ? 2.5 : 0.0);
      if (metric < best_metric) {
        best_metric = metric;
        out_x = obj.x_world;
        out_y = obj.y_world;
        out_score = obj.threat_score;
        found = true;
      }
    }
    return found;
  }

  void flyToward(double tx, double ty, double desired_agl_m, double max_spd, double & vx_e, double & vy_n, double & vz_cmd, double & yaw_rate)
  {
    const double dx = tx - odom_x_;
    const double dy = ty - odom_y_;
    const double dist = std::hypot(dx, dy);

    const auto safe_z = mars_autonomy::computeSafeTargetZ(
      terrain_z_m_, desired_agl_m, max_auto_z_m_, min_belly_clearance_m_, ceiling_is_local_agl_);
    const double target_z = std::clamp(safe_z.target_odom_z_m, 0.0, max_auto_z_m_);
    vz_cmd = std::clamp((target_z - odom_z_) * 0.90, -0.55, 0.90);

    if (dist > 1.2) {
      const double desired_yaw = std::atan2(dy, dx);
      const double yaw_err = mars_autonomy::wrapAnglePi(desired_yaw - yaw_rad_);
      yaw_rate = std::clamp(yaw_err * 1.4, -0.75, 0.75);
      const double align_scale = std::max(0.25, std::cos(std::min(std::abs(yaw_err), mars_autonomy::kPi * 0.5)));
      const double spd = std::min(max_spd, dist * 0.85) * align_scale;
      vx_e = (dx / dist) * spd;
      vy_n = (dy / dist) * spd;
    } else if (dist > 0.05) {
      yaw_rate = 0.0;
      const double spd = std::min(max_spd * 0.55, dist * 0.95);
      vx_e = (dx / dist) * spd;
      vy_n = (dy / dist) * spd;
    } else {
      vx_e = vy_n = yaw_rate = 0.0;
    }
  }

  std::string phaseName() const
  {
    switch (phase_) {
      case Phase::TAKEOFF: return "TAKEOFF";
      case Phase::SEARCH_SWEEP: return "SEARCH_SWEEP";
      case Phase::APPROACH_MARK: return "APPROACH_MARK";
      case Phase::CENTER_OVER_MARK: return "CENTER_OVER_MARK";
      case Phase::ALTITUDE_SAMPLE: return "SAMPLE_ZONE_" + std::to_string(zone_idx_ + 1);
      case Phase::SEARCH_DROP_RING: return "SEARCH_DROP_RING";
      case Phase::CENTER_DROP_RING: return "CENTER_DROP_RING";
      case Phase::RTL_HOME: return "RTL_HOME";
      case Phase::LAND: return "LAND";
      case Phase::DONE: return "DONE";
    }
    return "IDLE";
  }

  uint8_t activeVisionMode() const
  {
    switch (phase_) {
      case Phase::TAKEOFF:
      case Phase::ALTITUDE_SAMPLE:
      case Phase::LAND:
      case Phase::DONE:
        return 0;
      case Phase::SEARCH_SWEEP:
      case Phase::APPROACH_MARK:
        return 1;
      case Phase::CENTER_OVER_MARK:
        return 2;
      case Phase::SEARCH_DROP_RING:
      case Phase::CENTER_DROP_RING:
        return 3;
      case Phase::RTL_HOME:
        return (std::hypot(odom_x_, odom_y_) < 4.5) ? 4 : 0;
    }
    return 0;
  }

  void tick()
  {
    if (!has_odom_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "Stage 2 waiting for /odom...");
      return;
    }

    const rclcpp::Time now = this->now();
    const double agl_m = std::max(0.0, odom_z_ - terrain_z_m_);
    double vx_e = 0.0, vy_n = 0.0, vz = 0.0, yaw_rate = 0.0;

    switch (phase_) {
      case Phase::TAKEOFF:
        vz = std::clamp((search_agl_m_ - odom_z_) * 0.90, -0.4, 0.95);
        if (std::abs(odom_z_ - search_agl_m_) < 0.28) {
          phase_ = Phase::SEARCH_SWEEP;
          RCLCPP_INFO(
            this->get_logger(), "Reached search alt %.1fft -> SEARCH_SWEEP (zones=%zu)",
            odom_z_ * mars_autonomy::kMetersToFeet, target_altitudes_ft_.size());
        }
        break;

      case Phase::SEARCH_SWEEP: {
        double mx = 0.0, my = 0.0, mscore = 0.0;
        if (findBestMark("cone", false, mx, my, mscore)) {
          target_x_ = mx;
          target_y_ = my;
          phase_start_ = now;
          phase_ = (mscore >= 0.85 && std::hypot(mx - odom_x_, my - odom_y_) < 2.5)
            ? Phase::CENTER_OVER_MARK
            : Phase::APPROACH_MARK;
          RCLCPP_INFO(
            this->get_logger(), "Discovered cone candidate at (%.2f, %.2f) conf=%.2f -> %s",
            mx, my, mscore, phaseName().c_str());
          break;
        }
        if (spiral_.finished()) {
          RCLCPP_WARN(
            this->get_logger(), "Arena sweep complete (%zu/%zu zones sampled) -> %s",
            zone_idx_, target_altitudes_ft_.size(),
            visit_drop_ring_ ? "SEARCH_DROP_RING" : "RTL_HOME");
          phase_ = visit_drop_ring_ ? Phase::SEARCH_DROP_RING : Phase::RTL_HOME;
          spiral_.resetIndex();
          break;
        }
        const auto wp = spiral_.current();
        flyToward(wp.x, wp.y, search_agl_m_, cruise_speed_mps_, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(wp.x - odom_x_, wp.y - odom_y_) < 1.0) {
          spiral_.advance();
        }
        break;
      }

      case Phase::APPROACH_MARK: {
        double mx = 0.0, my = 0.0, mscore = 0.0;
        if (findBestMark("cone", false, mx, my, mscore)) {
          target_x_ = mx;
          target_y_ = my;
          if (mscore >= 0.85 && std::hypot(mx - odom_x_, my - odom_y_) < 2.5) {
            phase_ = Phase::CENTER_OVER_MARK;
            phase_start_ = now;
            break;
          }
        }
        flyToward(target_x_, target_y_, search_agl_m_, cruise_speed_mps_, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(target_x_ - odom_x_, target_y_ - odom_y_) < 1.0 || (now - phase_start_).seconds() > 14.0) {
          RCLCPP_WARN(this->get_logger(), "Candidate at (%.2f, %.2f) unconfirmed -> skip & resume", target_x_, target_y_);
          visited_.add(target_x_, target_y_);
          phase_ = Phase::SEARCH_SWEEP;
        }
        break;
      }

      case Phase::CENTER_OVER_MARK: {
        double mx = 0.0, my = 0.0, mscore = 0.0;
        if (findBestMark("cone", true, mx, my, mscore)) {
          target_x_ = mx;
          target_y_ = my;
        }
        flyToward(target_x_, target_y_, search_agl_m_, 1.1, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(target_x_ - odom_x_, target_y_ - odom_y_) < center_tol_m_ || (now - phase_start_).seconds() > 8.0) {
          const double req_agl = target_altitudes_ft_[zone_idx_] * mars_autonomy::kFeetToMeters;
          const auto safe = mars_autonomy::computeSafeTargetZ(
            terrain_z_m_, req_agl, max_auto_z_m_, min_sample_agl_m_, ceiling_is_local_agl_);
          if (!safe.reachable) {
            RCLCPP_WARN(
              this->get_logger(),
              "ALTITUDE UNAVAILABLE zone %zu (%.2f, %.2f): terrain=%.2fm -> SKIP",
              zone_idx_ + 1, target_x_, target_y_, terrain_z_m_);
            status_text_ = "ALTITUDE_UNAVAILABLE_SKIP";
            visited_.add(target_x_, target_y_);
            ++zone_idx_;
            phase_ = (zone_idx_ < target_altitudes_ft_.size())
              ? Phase::SEARCH_SWEEP
              : (visit_drop_ring_ ? Phase::SEARCH_DROP_RING : Phase::RTL_HOME);
          } else {
            sample_target_z_ = safe.target_odom_z_m;
            status_text_ = safe.saturated ? "ALT_SATURATED_CEILING" : "SAMPLING_TARGET_ALT";
            sample_reached_ = false;
            phase_ = Phase::ALTITUDE_SAMPLE;
          }
        }
        break;
      }

      case Phase::ALTITUDE_SAMPLE: {
        const double dx = target_x_ - odom_x_;
        const double dy = target_y_ - odom_y_;
        const double d = std::hypot(dx, dy);
        if (d > 0.04) {
          const double spd = std::min(0.65, d * 0.8);
          vx_e = (dx / d) * spd;
          vy_n = (dy / d) * spd;
        }
        vz = std::clamp((sample_target_z_ - odom_z_) * 0.90, -0.55, 0.90);
        if (!sample_reached_ && std::abs(odom_z_ - sample_target_z_) < 0.25) {
          sample_reached_ = true;
          phase_start_ = now;
          RCLCPP_INFO(
            this->get_logger(), "ZONE %zu LOCKED at (%.2f, %.2f) datum=%.1fft agl=%.1fft -> holding %.1fs",
            zone_idx_ + 1, target_x_, target_y_,
            odom_z_ * mars_autonomy::kMetersToFeet, agl_m * mars_autonomy::kMetersToFeet, sample_hold_sec_);
        }
        if (sample_reached_ && (now - phase_start_).seconds() >= sample_hold_sec_) {
          visited_.add(target_x_, target_y_);
          ++zone_idx_;
          if (zone_idx_ < target_altitudes_ft_.size()) {
            status_text_ = "SEARCH_ACTIVE";
            phase_ = Phase::SEARCH_SWEEP;
          } else {
            status_text_ = visit_drop_ring_ ? "SEARCHING_DROP_RING" : "RETURNING_HOME";
            phase_ = visit_drop_ring_ ? Phase::SEARCH_DROP_RING : Phase::RTL_HOME;
            spiral_.resetIndex();
          }
        }
        break;
      }

      case Phase::SEARCH_DROP_RING: {
        double mx = 0.0, my = 0.0, mscore = 0.0;
        if (findBestMark("drop_ring", false, mx, my, mscore)) {
          target_x_ = mx;
          target_y_ = my;
          if (mscore >= 0.85 || std::hypot(mx - odom_x_, my - odom_y_) < 2.2) {
            phase_start_ = now;
            phase_ = Phase::CENTER_DROP_RING;
            status_text_ = "DROP_RING_LOCKED";
            RCLCPP_INFO(this->get_logger(), "Found white crater drop_ring at (%.2f, %.2f)", mx, my);
            break;
          }
          flyToward(mx, my, search_agl_m_, cruise_speed_mps_, vx_e, vy_n, vz, yaw_rate);
          break;
        }
        if (spiral_.finished()) {
          RCLCPP_WARN(this->get_logger(), "Drop ring not found in sweep -> RTL_HOME");
          phase_ = Phase::RTL_HOME;
          break;
        }
        const auto wp = spiral_.current();
        flyToward(wp.x, wp.y, search_agl_m_, cruise_speed_mps_, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(wp.x - odom_x_, wp.y - odom_y_) < 1.0) {
          spiral_.advance();
        }
        break;
      }

      case Phase::CENTER_DROP_RING: {
        double mx = 0.0, my = 0.0, mscore = 0.0;
        if (findBestMark("drop_ring", true, mx, my, mscore)) {
          target_x_ = mx;
          target_y_ = my;
        }
        const auto safe = mars_autonomy::computeSafeTargetZ(
          terrain_z_m_, drop_ring_agl_m_, max_auto_z_m_, min_sample_agl_m_, ceiling_is_local_agl_);
        flyToward(target_x_, target_y_, safe.target_agl_m, 0.9, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(target_x_ - odom_x_, target_y_ - odom_y_) < center_tol_m_ &&
            std::abs(odom_z_ - safe.target_odom_z_m) < 0.30)
        {
          if ((now - phase_start_).seconds() >= sample_hold_sec_) {
            RCLCPP_INFO(this->get_logger(), "Drop ring hover verified -> RTL_HOME");
            phase_ = Phase::RTL_HOME;
          }
        } else if ((now - phase_start_).seconds() > 14.0) {
          phase_ = Phase::RTL_HOME;
        }
        break;
      }

      case Phase::RTL_HOME: {
        double hx = 0.0, hy = 0.0, mx = 0.0, my = 0.0, mscore = 0.0;
        if (std::hypot(odom_x_, odom_y_) < 4.0 && findBestMark("home_pad", true, mx, my, mscore)) {
          hx = mx;
          hy = my;
        }
        flyToward(hx, hy, search_agl_m_, cruise_speed_mps_, vx_e, vy_n, vz, yaw_rate);
        if (std::hypot(hx - odom_x_, hy - odom_y_) < 0.35) {
          target_x_ = hx;
          target_y_ = hy;
          status_text_ = "LANDING_HOME";
          phase_ = Phase::LAND;
          RCLCPP_INFO(this->get_logger(), "Over Home Pad (%.2f, %.2f) -> LAND", hx, hy);
        }
        break;
      }

      case Phase::LAND:
        vx_e = std::clamp((target_x_ - odom_x_) * 0.6, -0.4, 0.4);
        vy_n = std::clamp((target_y_ - odom_y_) * 0.6, -0.4, 0.4);
        vz = -0.55;
        if (odom_z_ < 0.25) {
          vx_e = vy_n = vz = yaw_rate = 0.0;
          phase_ = Phase::DONE;
          RCLCPP_INFO(this->get_logger(), "Stage 2 complete: safely landed (zones=%zu).", zone_idx_);
        }
        break;

      case Phase::DONE:
        vx_e = vy_n = vz = yaw_rate = 0.0;
        break;
    }

    vision_mode_msg_.data = activeVisionMode();
    vision_mode_pub_->publish(vision_mode_msg_);

    status_msg_.stamp = now;
    status_msg_.autonomy_mode = auto_execute_ ? "AUTO_GUIDED" : "MANUAL_ASSIST";
    status_msg_.phase = phaseName();
    status_msg_.active_zone_idx = static_cast<uint8_t>(std::min<size_t>(zone_idx_ + 1, 255));
    status_msg_.agl_m = static_cast<float>(agl_m);
    status_msg_.within_25ft_ceiling = (odom_z_ * mars_autonomy::kMetersToFeet) < 25.0;
    status_msg_.drop_zone_locked = (phase_ == Phase::CENTER_DROP_RING);
    status_msg_.payload_released = false;
    status_msg_.status_text = status_text_;
    status_pub_->publish(status_msg_);

    if (!auto_execute_) {
      return;
    }

    vx_e_cmd_ = mars_autonomy::slewLimit(vx_e_cmd_, vx_e, 1.6 * 0.05);
    vy_n_cmd_ = mars_autonomy::slewLimit(vy_n_cmd_, vy_n, 1.6 * 0.05);
    vz_cmd_ = mars_autonomy::slewLimit(vz_cmd_, vz, 0.9 * 0.05);

    double vx_body = 0.0, vy_body = 0.0;
    mars_autonomy::worldVelToBodyFlu(vx_e_cmd_, vy_n_cmd_, yaw_rad_, vx_body, vy_body);

    cmd_msg_.header.stamp = now;
    cmd_msg_.twist.linear.x = vx_body;
    cmd_msg_.twist.linear.y = vy_body;
    cmd_msg_.twist.linear.z = mars_autonomy::clampCeilingVz(odom_z_, vz_cmd_, max_auto_z_m_);
    cmd_msg_.twist.angular.z = yaw_rate;
    cmd_pub_->publish(cmd_msg_);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::WorldObjects>::SharedPtr marks_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Publisher<drone_interfaces::msg::IsdcMissionStatus>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr vision_mode_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  geometry_msgs::msg::TwistStamped cmd_msg_{};
  drone_interfaces::msg::IsdcMissionStatus status_msg_{};
  std_msgs::msg::UInt8 vision_mode_msg_{};
  drone_interfaces::msg::WorldObjects latest_marks_{};
  std::string status_text_{"SEARCH_ACTIVE"};

  mars_autonomy::core::SpiralSearchPlanner<256> spiral_{};
  mars_autonomy::core::VisitedMarkMemory<32> visited_{2.8};

  std::vector<double> target_altitudes_ft_;
  double max_auto_z_m_ = mars_autonomy::kMaxAutoAglM;
  double search_agl_m_ = 14.0 * mars_autonomy::kFeetToMeters;
  double drop_ring_agl_m_ = 6.5 * mars_autonomy::kFeetToMeters;
  double min_belly_clearance_m_ = 5.0 * mars_autonomy::kFeetToMeters;
  double min_sample_agl_m_ = 4.0 * mars_autonomy::kFeetToMeters;
  double cruise_speed_mps_ = 2.2;
  double center_tol_m_ = 0.30;
  double sample_hold_sec_ = 3.0;
  bool ceiling_is_local_agl_ = false;
  bool visit_drop_ring_ = true;
  bool auto_execute_ = false;

  Phase phase_ = Phase::TAKEOFF;
  size_t zone_idx_ = 0;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
  double sample_target_z_ = 3.048;
  bool sample_reached_ = false;
  rclcpp::Time phase_start_{0, 0, RCL_ROS_TIME};

  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_z_ = 0.0;
  double yaw_rad_ = 0.0;
  double terrain_z_m_ = 0.0;
  double vx_e_cmd_ = 0.0;
  double vy_n_cmd_ = 0.0;
  double vz_cmd_ = 0.0;
  bool has_odom_ = false;
  bool has_marks_ = false;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Stage2AutonomousFinder>());
  rclcpp::shutdown();
  return 0;
}
