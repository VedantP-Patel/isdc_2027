// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include "drone_interfaces/msg/atmosphere_sample.hpp"
#include "drone_interfaces/msg/isdc_mission_status.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

#include "isdc_science_pkg/science_core.hpp"

using namespace std::chrono_literals;

namespace isdc_science_pkg
{

class IsdcScienceController : public rclcpp::Node
{
public:
  IsdcScienceController() : Node("isdc_science_controller")
  {
    this->declare_parameter("auto_execute", false);
    this->declare_parameter("fence_limit_ft", 25.0);
    this->declare_parameter("max_auto_agl_ft", 23.0);
    this->declare_parameter("altitude_warn_ft", 22.0);
    this->declare_parameter("sample_alt_tolerance_ft", 1.5);
    this->declare_parameter("min_samples_per_zone", 2);

    this->declare_parameter("home_lat_deg", 12.8231000);
    this->declare_parameter("home_lon_deg", 77.5102000);
    this->declare_parameter("zone_lats_deg", std::vector<double>{12.8232081, 12.8232622, 12.8231360});
    this->declare_parameter("zone_lons_deg", std::vector<double>{77.5102921, 77.5100158, 77.5103843});
    this->declare_parameter("zone_target_agl_ft", std::vector<double>{10.0, 15.0, 20.0});

    this->declare_parameter("deploy_lat_deg", 12.8230188);
    this->declare_parameter("deploy_lon_deg", 77.5103382);
    this->declare_parameter("deploy_hover_agl_ft", 6.5);
    this->declare_parameter("ring_align_tolerance_m", 0.12);
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("dropper_offset_x_m", 0.0);
    this->declare_parameter("dropper_offset_y_m", 0.0);

    auto_execute_ = this->get_parameter("auto_execute").as_bool();
    home_lat_ = this->get_parameter("home_lat_deg").as_double();
    home_lon_ = this->get_parameter("home_lon_deg").as_double();

    // Load Mars zones from single YAML truth
    const auto lats = this->get_parameter("zone_lats_deg").as_double_array();
    const auto lons = this->get_parameter("zone_lons_deg").as_double_array();
    const auto alts = this->get_parameter("zone_target_agl_ft").as_double_array();
    const size_t n_zones = std::min({lats.size(), lons.size(), alts.size()});
    zones_.reserve(n_zones);
    for (size_t i = 0; i < n_zones; ++i) {
      zones_.push_back(ZoneGoal{lats[i], lons[i], alts[i]});
    }
    deploy_lat_ = this->get_parameter("deploy_lat_deg").as_double();
    deploy_lon_ = this->get_parameter("deploy_lon_deg").as_double();
    deploy_agl_ft_ = this->get_parameter("deploy_hover_agl_ft").as_double();

    auto sensor_qos = rclcpp::SensorDataQoS();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry & msg) {
        odom_enu_ = Eigen::Vector2d(msg.pose.pose.position.x, msg.pose.pose.position.y);
        odom_alt_m_ = std::max(0.0, msg.pose.pose.position.z);
        yaw_rad_ = tf2::getYaw(msg.pose.pose.orientation);
        has_odom_ = true;
      });

    gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/drone/gps_wgs84", sensor_qos,
      [this](const sensor_msgs::msg::NavSatFix & msg) {
        if (std::isfinite(msg.latitude) && std::isfinite(msg.longitude)) {
          if (!gps_home_locked_ && std::abs(msg.latitude) > 1.0) {
            home_lat_ = msg.latitude;
            home_lon_ = msg.longitude;
            gps_home_locked_ = true;
          }
          gps_enu_ = latLonToLocalEnu(msg.latitude, msg.longitude, home_lat_, home_lon_);
          has_gps_ = true;
        }
      });

    rel_alt_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "/drone/rel_alt_m", sensor_qos,
      [this](const std_msgs::msg::Float64 & msg) {
        if (std::isfinite(msg.data)) {
          rel_alt_m_ = msg.data;
          has_rel_alt_ = true;
        }
      });

    terrain_sub_ = this->create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_status", 10,
      [this](const drone_interfaces::msg::TerrainStatus & msg) {
        if (std::isfinite(msg.agl_m) && msg.agl_m > 0.05f) {
          vision_agl_m_ = msg.agl_m;
          last_vision_agl_ = this->now();
        }
      });

    atmo_sub_ = this->create_subscription<drone_interfaces::msg::AtmosphereSample>(
      "/science/atmosphere", 10,
      [this](const drone_interfaces::msg::AtmosphereSample & msg) {
        last_atmo_ = msg;
        if (msg.valid) {
          atmo_sample_seq_++;
        }
      });

    ring_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/science/drop_ring_target", 10,
      [this](const geometry_msgs::msg::PointStamped & msg) {
        ring_offset_x_m_ = msg.point.x;
        ring_offset_y_m_ = msg.point.y;
        last_ring_seen_ = this->now();
      });

    stills_sub_ = this->create_subscription<std_msgs::msg::UInt32>(
      "/science/saved_stills_count", 10,
      [this](const std_msgs::msg::UInt32 & msg) {
        saved_stills_ = msg.data;
      });

    // Strict Safety Guarantee: MANUAL_ASSIST creates ZERO /cmd_vel publishers!
    if (auto_execute_) {
      cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>("/cmd_vel", 10);
    }

    mission_status_pub_ = this->create_publisher<drone_interfaces::msg::IsdcMissionStatus>("/science/mission_status", 10);
    mission_state_pub_ = this->create_publisher<drone_interfaces::msg::MissionState>("/mission_state", 10);
    payload_pub_ = this->create_publisher<std_msgs::msg::Bool>("/payload/release", 10);
    save_still_pub_ = this->create_publisher<std_msgs::msg::String>("/science/save_still", 10);
    export_pub_ = this->create_publisher<std_msgs::msg::String>("/science/export_report", 10);

    timer_ = this->create_timer(50ms, std::bind(&IsdcScienceController::controlLoop, this));
    RCLCPP_INFO(
      this->get_logger(), "ISDC Science Controller started in [%s] mode (%zu Mars zones)",
      auto_execute_ ? "AUTO_GUIDED" : "MANUAL_ASSIST (0 /cmd_vel writes)", zones_.size());
  }

private:
  struct ZoneGoal
  {
    double lat_deg;
    double lon_deg;
    double alt_ft;
  };

  enum class Phase
  {
    TAKEOFF,
    FLY_ZONE,
    SAMPLE_DWELL,
    TRANSIT_DEPLOY,
    ALIGN_DROP_RING,
    RELEASE_PAYLOAD,
    RTL_HOME,
    LAND,
    COMPLETE
  };

  double currentAglM() const
  {
    const bool vision_fresh = (this->now() - last_vision_agl_).seconds() < 1.0;
    if (vision_fresh && vision_agl_m_ > 0.1) {
      return vision_agl_m_;
    }
    if (has_rel_alt_) {
      return std::max(0.0, rel_alt_m_);
    }
    return odom_alt_m_;
  }

  Eigen::Vector2d currentEnu() const
  {
    return has_gps_ ? gps_enu_ : odom_enu_;
  }

  void triggerStill(const std::string & tag)
  {
    std_msgs::msg::String s;
    s.data = tag;
    save_still_pub_->publish(s);
  }

  std::string phaseLabel() const
  {
    switch (phase_) {
      case Phase::TAKEOFF: return "TAKEOFF";
      case Phase::FLY_ZONE: return "FLY_ZONE_" + std::to_string(zone_idx_ + 1);
      case Phase::SAMPLE_DWELL: return "SAMPLE_ZONE_" + std::to_string(zone_idx_ + 1);
      case Phase::TRANSIT_DEPLOY: return "TRANSIT_DEPLOY";
      case Phase::ALIGN_DROP_RING: return "ALIGN_DROP_RING";
      case Phase::RELEASE_PAYLOAD: return "RELEASE_PAYLOAD";
      case Phase::RTL_HOME: return "RTL_HOME";
      case Phase::LAND: return "LAND";
      case Phase::COMPLETE: return "COMPLETE";
    }
    return "MANUAL_ASSIST";
  }

  void controlLoop()
  {
    const double agl_m = currentAglM();
    const double agl_ft = agl_m * kMetersToFeet;
    const double fence_ft = this->get_parameter("fence_limit_ft").as_double();
    const double warn_ft = this->get_parameter("altitude_warn_ft").as_double();
    const double max_auto_m = this->get_parameter("max_auto_agl_ft").as_double() * kFeetToMeters;
    const bool within_ceiling = agl_ft <= fence_ft;

    if (agl_ft >= warn_ft) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "ALTITUDE GUARD: %.1f ft AGL (competition fence %.1f ft)", agl_ft, fence_ft);
    }

    if (!auto_execute_) {
      runManualAssist(agl_m, agl_ft, within_ceiling);
      return;
    }

    if (!has_odom_ && !has_gps_) {
      return;
    }

    const Eigen::Vector2d pos = currentEnu();
    BodyVelCmd cmd;
    const double tol_ft = this->get_parameter("sample_alt_tolerance_ft").as_double();
    const int min_samples = static_cast<int>(this->get_parameter("min_samples_per_zone").as_int());
    const bool ring_fresh = (this->now() - last_ring_seen_).seconds() < 1.0;
    std::string status_txt = "Autonomous ISDC mission active";

    switch (phase_) {
      case Phase::TAKEOFF: {
        const double target_z = zones_.empty() ? 3.05 : zones_[0].alt_ft * kFeetToMeters;
        cmd = computeTargetBodyVelocity(pos, yaw_rad_, agl_m, pos, target_z, 0.8, 0.9, max_auto_m);
        if (std::abs(agl_m - target_z) < 0.35) {
          phase_ = zones_.empty() ? Phase::TRANSIT_DEPLOY : Phase::FLY_ZONE;
          zone_idx_ = 0;
        }
        status_txt = "Climbing to Zone 1 altitude";
        break;
      }
      case Phase::FLY_ZONE: {
        const auto & zg = zones_[zone_idx_];
        const Eigen::Vector2d target_enu = latLonToLocalEnu(zg.lat_deg, zg.lon_deg, home_lat_, home_lon_);
        double herr = 99.0;
        cmd = computeTargetBodyVelocity(
          pos, yaw_rad_, agl_m, target_enu, zg.alt_ft * kFeetToMeters, 1.5, 0.8, max_auto_m, &herr);
        if (herr < 0.85 && std::abs(agl_ft - zg.alt_ft) < tol_ft) {
          phase_ = Phase::SAMPLE_DWELL;
          dwell_start_ = this->now();
          zone_start_sample_seq_ = atmo_sample_seq_;
          triggerStill("zone_" + std::to_string(zone_idx_ + 1));
        }
        status_txt = "En route to Zone " + std::to_string(zone_idx_ + 1);
        break;
      }
      case Phase::SAMPLE_DWELL: {
        const auto & zg = zones_[zone_idx_];
        const Eigen::Vector2d target_enu = latLonToLocalEnu(zg.lat_deg, zg.lon_deg, home_lat_, home_lon_);
        cmd = computeTargetBodyVelocity(
          pos, yaw_rad_, agl_m, target_enu, zg.alt_ft * kFeetToMeters, 0.5, 0.4, max_auto_m);
        const int collected = static_cast<int>(atmo_sample_seq_ - zone_start_sample_seq_);
        const double dwell_s = (this->now() - dwell_start_).seconds();
        if ((collected >= min_samples && dwell_s >= 2.0) || dwell_s >= 6.0) {
          zone_idx_++;
          phase_ = (zone_idx_ < zones_.size()) ? Phase::FLY_ZONE : Phase::TRANSIT_DEPLOY;
        }
        status_txt = "Sampling Zone " + std::to_string(zone_idx_ + 1) + " atmosphere";
        break;
      }
      case Phase::TRANSIT_DEPLOY: {
        const Eigen::Vector2d deploy_enu = latLonToLocalEnu(deploy_lat_, deploy_lon_, home_lat_, home_lon_);
        double herr = 99.0;
        cmd = computeTargetBodyVelocity(
          pos, yaw_rad_, agl_m, deploy_enu, deploy_agl_ft_ * kFeetToMeters, 1.5, 0.7, max_auto_m, &herr);
        if (herr < 1.0) {
          phase_ = Phase::ALIGN_DROP_RING;
          align_start_ = this->now();
          triggerStill("pre_drop_align");
        }
        status_txt = "Transiting to Site 4 30cm drop ring";
        break;
      }
      case Phase::ALIGN_DROP_RING: {
        const double align_tol = this->get_parameter("ring_align_tolerance_m").as_double();
        const double deploy_z_m = deploy_agl_ft_ * kFeetToMeters;
        cmd.vz = clampAutoAglVelocity(agl_m, max_auto_m, std::clamp((deploy_z_m - agl_m) * 0.7, -0.4, 0.4));
        if (ring_fresh) {
          const double off_x = this->get_parameter("dropper_offset_x_m").as_double();
          const double off_y = this->get_parameter("dropper_offset_y_m").as_double();
          const double ring_err = std::hypot(ring_offset_x_m_ - off_x, ring_offset_y_m_ - off_y);
          cmd.vx = std::clamp((ring_offset_x_m_ - off_x) * 0.85, -0.5, 0.5);
          cmd.vy = std::clamp((ring_offset_y_m_ - off_y) * 0.85, -0.5, 0.5);
          if (ring_err <= align_tol && std::abs(agl_m - deploy_z_m) < 0.35) {
            drop_locked_ = true;
            phase_ = Phase::RELEASE_PAYLOAD;
            release_start_ = this->now();
          }
        } else {
          const Eigen::Vector2d deploy_enu = latLonToLocalEnu(deploy_lat_, deploy_lon_, home_lat_, home_lon_);
          double herr = 99.0;
          cmd = computeTargetBodyVelocity(pos, yaw_rad_, agl_m, deploy_enu, deploy_z_m, 0.6, 0.4, max_auto_m, &herr);
          if (herr < 0.20 && (this->now() - align_start_).seconds() > 3.0) {
            drop_locked_ = true;
            phase_ = Phase::RELEASE_PAYLOAD;
            release_start_ = this->now();
          }
        }
        status_txt = ring_fresh ? "Visual servoing onto 30cm drop ring" : "Holding over Site 4 drop coordinates";
        break;
      }
      case Phase::RELEASE_PAYLOAD: {
        if (!payload_released_) {
          std_msgs::msg::Bool rel;
          rel.data = true;
          payload_pub_->publish(rel);
          payload_released_ = true;
          triggerStill("aa_battery_drop");
          RCLCPP_INFO(this->get_logger(), "AA battery payload released over Site 4 crater ring!");
        }
        if ((this->now() - release_start_).seconds() >= 1.5) {
          phase_ = Phase::RTL_HOME;
        }
        status_txt = "AA battery payload released";
        break;
      }
      case Phase::RTL_HOME: {
        double herr = 99.0;
        cmd = computeTargetBodyVelocity(
          pos, yaw_rad_, agl_m, Eigen::Vector2d(0.0, 0.0), 3.6, 1.5, 0.7, max_auto_m, &herr);
        if (herr < 0.65) {
          phase_ = Phase::LAND;
        }
        status_txt = "Returning to home pad";
        break;
      }
      case Phase::LAND: {
        cmd.vz = -0.55;
        if (agl_m < 0.28) {
          phase_ = Phase::COMPLETE;
          std_msgs::msg::String exp;
          exp.data = "AUTO_MISSION_COMPLETE";
          export_pub_->publish(exp);
          RCLCPP_INFO(this->get_logger(), "ISDC autonomous science mission COMPLETE! Export triggered.");
        }
        status_txt = "Landing at home pad";
        break;
      }
      case Phase::COMPLETE: {
        cmd = BodyVelCmd{};
        status_txt = "Mission complete - landed";
        break;
      }
    }

    if (cmd_vel_pub_) {
      geometry_msgs::msg::TwistStamped tw;
      tw.header.stamp = this->now();
      tw.header.frame_id = "base_link";
      tw.twist.linear.x = cmd.vx;
      tw.twist.linear.y = cmd.vy;
      tw.twist.linear.z = clampAutoAglVelocity(agl_m, max_auto_m, cmd.vz);
      tw.twist.angular.z = cmd.yaw_rate;
      cmd_vel_pub_->publish(tw);
    }

    publishStatus(agl_m, within_ceiling, status_txt, "AUTO_GUIDED", phaseLabel());
  }

  void runManualAssist(double agl_m, double agl_ft, bool within_ceiling)
  {
    const bool ring_fresh = (this->now() - last_ring_seen_).seconds() < 1.0;
    const double align_tol = this->get_parameter("ring_align_tolerance_m").as_double();
    if (ring_fresh) {
      const double ring_err = std::hypot(ring_offset_x_m_, ring_offset_y_m_);
      drop_locked_ = (ring_err <= align_tol);
    } else {
      drop_locked_ = false;
    }

    // Track passive zone altitude compliance during pilot flight (10 / 15 / 20 ft)
    if (zone_idx_ < zones_.size()) {
      const double tol_ft = this->get_parameter("sample_alt_tolerance_ft").as_double();
      if (std::abs(agl_ft - zones_[zone_idx_].alt_ft) <= tol_ft && last_atmo_.valid) {
        if ((this->now() - last_manual_still_).seconds() > 6.0) {
          triggerStill("manual_zone_" + std::to_string(zone_idx_ + 1));
          last_manual_still_ = this->now();
          zone_idx_++;
        }
      }
    }

    const std::string text = drop_locked_
      ? "DROP RING ALIGNED (<12cm) - SAFE TO RELEASE"
      : (!within_ceiling ? "DESCEND: EXCEEDED 25 FT CEILING" : "MANUAL ASSIST: Monitoring AGL, BME280 & Ring");
    publishStatus(agl_m, within_ceiling, text, "MANUAL_ASSIST", "PILOT_CONTROL");
  }

  void publishStatus(
    double agl_m,
    bool within_ceiling,
    const std::string & text,
    const std::string & mode_label,
    const std::string & phase_label)
  {
    drone_interfaces::msg::IsdcMissionStatus st;
    st.stamp = this->now();
    st.autonomy_mode = mode_label;
    st.phase = phase_label;
    st.active_zone_idx = static_cast<uint8_t>(std::min<size_t>(zone_idx_ + 1, 4));
    st.agl_m = static_cast<float>(agl_m);
    st.within_25ft_ceiling = within_ceiling;
    st.drop_zone_locked = drop_locked_;
    st.payload_released = payload_released_;
    st.saved_stills_count = saved_stills_;
    st.status_text = text;
    mission_status_pub_->publish(st);

    drone_interfaces::msg::MissionState ms;
    ms.state = phase_label;
    ms.current_waypoint_idx = static_cast<uint32_t>(zone_idx_);
    ms.battery_percent = 100.0f;
    ms.failsafe_active = !within_ceiling;
    mission_state_pub_->publish(ms);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr rel_alt_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<drone_interfaces::msg::AtmosphereSample>::SharedPtr atmo_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr ring_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt32>::SharedPtr stills_sub_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<drone_interfaces::msg::IsdcMissionStatus>::SharedPtr mission_status_pub_;
  rclcpp::Publisher<drone_interfaces::msg::MissionState>::SharedPtr mission_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr payload_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr save_still_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr export_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  bool auto_execute_ = false;
  Phase phase_ = Phase::TAKEOFF;
  size_t zone_idx_ = 0;
  std::vector<ZoneGoal> zones_;
  double home_lat_ = 12.8231;
  double home_lon_ = 77.5102;
  bool gps_home_locked_ = false;
  double deploy_lat_ = 12.8230188;
  double deploy_lon_ = 77.5103382;
  double deploy_agl_ft_ = 6.5;

  Eigen::Vector2d odom_enu_{0.0, 0.0};
  Eigen::Vector2d gps_enu_{0.0, 0.0};
  bool has_odom_ = false;
  bool has_gps_ = false;
  bool has_rel_alt_ = false;
  double odom_alt_m_ = 0.0;
  double rel_alt_m_ = 0.0;
  double vision_agl_m_ = 0.0;
  double yaw_rad_ = 0.0;

  double ring_offset_x_m_ = 0.0;
  double ring_offset_y_m_ = 0.0;
  bool drop_locked_ = false;
  bool payload_released_ = false;
  uint32_t saved_stills_ = 0;
  uint64_t atmo_sample_seq_ = 0;
  uint64_t zone_start_sample_seq_ = 0;

  drone_interfaces::msg::AtmosphereSample last_atmo_{};
  rclcpp::Time last_vision_agl_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ring_seen_{0, 0, RCL_ROS_TIME};
  rclcpp::Time dwell_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time align_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time release_start_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_manual_still_{0, 0, RCL_ROS_TIME};
};

}  // namespace isdc_science_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<isdc_science_pkg::IsdcScienceController>());
  rclcpp::shutdown();
  return 0;
}
