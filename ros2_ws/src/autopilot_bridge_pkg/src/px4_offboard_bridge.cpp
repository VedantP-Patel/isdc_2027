#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>

#include <Eigen/Geometry>

#include "angles/angles.h"
#include "rclcpp/rclcpp.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "tf2/LinearMath/Matrix3x3.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"

#include "px4_msgs/msg/battery_status.hpp"
#if __has_include("px4_msgs/msg/distance_sensor.hpp")
#include "px4_msgs/msg/distance_sensor.hpp"
#define HAVE_PX4_DISTANCE_SENSOR 1
#endif
#include "px4_msgs/msg/landing_target_pose.hpp"
#include "px4_msgs/msg/offboard_control_mode.hpp"
#if __has_include("px4_msgs/msg/obstacle_distance.hpp")
#include "px4_msgs/msg/obstacle_distance.hpp"
#define HAVE_PX4_OBSTACLE_DISTANCE 1
#endif
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_land_detected.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"

using namespace std::chrono_literals;

class Px4OffboardBridge : public rclcpp::Node {
public:
  Px4OffboardBridge() : Node("px4_offboard_bridge") {
    this->declare_parameter("auto_arm", false);
    this->declare_parameter("relay_visual_odom", false);
    this->declare_parameter("relay_obstacle_scan", true);
    this->declare_parameter("cmd_timeout_sec", 0.5);

    auto px4_qos = rclcpp::SensorDataQoS();

    cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::TwistStamped>(
      "/cmd_vel", 10, [this](const geometry_msgs::msg::TwistStamped & msg) {
        last_cmd_ = msg;
        last_cmd_time_ = this->now();
        has_cmd_ = true;
      });

    landing_target_sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/landing_target", 10, [this](const geometry_msgs::msg::PointStamped & msg) {
        publish_landing_target(msg);
      });

    px4_odom_sub_ = this->create_subscription<px4_msgs::msg::VehicleOdometry>(
      "/fmu/out/vehicle_odometry", px4_qos,
      [this](const px4_msgs::msg::VehicleOdometry & msg) {
        // PX4 NED -> ROS ENU: x_enu = y_ned, y_enu = x_ned, z_enu = -z_ned
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = this->now();
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = msg.position[1];
        odom.pose.pose.position.y = msg.position[0];
        odom.pose.pose.position.z = -msg.position[2];

        // Extract NED yaw from FRD->NED quaternion (w, x, y, z)
        const tf2::Quaternion q_ned(msg.q[1], msg.q[2], msg.q[3], msg.q[0]);
        double r_n = 0.0, p_n = 0.0, yaw_ned = 0.0;
        tf2::Matrix3x3(q_ned).getRPY(r_n, p_n, yaw_ned);
        enu_yaw_ = angles::from_degrees(90.0) - yaw_ned;
        tf2::Quaternion q_enu;
        q_enu.setRPY(0.0, 0.0, enu_yaw_);
        odom.pose.pose.orientation = tf2::toMsg(q_enu);

        odom.twist.twist.linear.x = msg.velocity[1];
        odom.twist.twist.linear.y = msg.velocity[0];
        odom.twist.twist.linear.z = -msg.velocity[2];
        odom.twist.twist.angular.z = -msg.angular_velocity[2];
        odom_pub_->publish(odom);
      });

    px4_bat_sub_ = this->create_subscription<px4_msgs::msg::BatteryStatus>(
      "/fmu/out/battery_status", px4_qos,
      [this](const px4_msgs::msg::BatteryStatus & msg) {
        sensor_msgs::msg::BatteryState bat;
        bat.header.stamp = this->now();
        bat.voltage = msg.voltage_v;
        bat.current = msg.current_a;
        bat.percentage = msg.remaining;
        bat_pub_->publish(bat);
      });

    px4_land_sub_ = this->create_subscription<px4_msgs::msg::VehicleLandDetected>(
      "/fmu/out/vehicle_land_detected", px4_qos,
      [this](const px4_msgs::msg::VehicleLandDetected & msg) {
        std_msgs::msg::Bool landed;
        landed.data = msg.landed;
        land_detected_pub_->publish(landed);
      });

    visual_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/visual_odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        if (!this->get_parameter("relay_visual_odom").as_bool()) {
          return;
        }
        const auto & p = msg.pose.pose.position;
        const auto & v = msg.twist.twist.linear;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(v.x) || !std::isfinite(v.y) || !std::isfinite(v.z))
        {
          return;
        }
        px4_msgs::msg::VehicleOdometry vo{};
        vo.timestamp = now_us();
        vo.timestamp_sample = vo.timestamp;
        vo.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_NED;
        // ROS ENU -> PX4 NED
        vo.position = {
          static_cast<float>(p.y),
          static_cast<float>(p.x),
          static_cast<float>(-p.z)
        };
        const double yaw_enu = tf2::getYaw(msg.pose.pose.orientation);
        const double yaw_ned = angles::from_degrees(90.0) - yaw_enu;
        if (std::isfinite(yaw_ned)) {
          tf2::Quaternion q_ned;
          q_ned.setRPY(0.0, 0.0, yaw_ned);
          vo.q = {
            static_cast<float>(q_ned.w()), static_cast<float>(q_ned.x()),
            static_cast<float>(q_ned.y()), static_cast<float>(q_ned.z())
          };
        } else {
          vo.q = {1.0f, 0.0f, 0.0f, 0.0f};
        }
        vo.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_NED;
        vo.velocity = {
          static_cast<float>(v.y),
          static_cast<float>(v.x),
          static_cast<float>(-v.z)
        };
        vo.position_variance = {0.05f, 0.05f, 0.25f};
        vo.orientation_variance = {0.15f, 0.15f, 0.25f};
        vo.velocity_variance = {0.04f, 0.04f, 0.12f};
        px4_vio_pub_->publish(vo);
      });

#ifdef HAVE_PX4_OBSTACLE_DISTANCE
    mono_scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/mono_scan", 10, [this](const drone_interfaces::msg::MonoScan & msg) {
        if (!this->get_parameter("relay_obstacle_scan").as_bool() || msg.ranges.empty()) {
          return;
        }
        px4_msgs::msg::ObstacleDistance od{};
        od.timestamp = now_us();
        od.frame = px4_msgs::msg::ObstacleDistance::MAV_FRAME_BODY_FRD;
        od.sensor_type = px4_msgs::msg::ObstacleDistance::MAV_DISTANCE_SENSOR_UNKNOWN;
        od.distances.fill(std::numeric_limits<uint16_t>::max());
        od.increment = 5.0f;
        od.min_distance = 25;
        od.max_distance = static_cast<uint16_t>(std::clamp(msg.range_max * 100.0f, 100.0f, 10000.0f));
        od.angle_offset = 0.0f;
        for (size_t k = 0; k < msg.ranges.size(); ++k) {
          if (k < msg.valid.size() && !msg.valid[k]) continue;
          const float r = msg.ranges[k];
          if (!std::isfinite(r) || r <= 0.1f) continue;
          // FLU azimuth (+left) -> FRD clockwise bearing (-flu) wrapped [0, 360)
          const double az_flu = msg.angle_min + (static_cast<double>(k) + 0.5) * msg.angle_increment;
          double deg = -angles::to_degrees(az_flu);
          while (deg < 0.0) deg += 360.0;
          while (deg >= 360.0) deg -= 360.0;
          const size_t bin = static_cast<size_t>(deg / 5.0) % 72;
          const uint16_t cm = static_cast<uint16_t>(std::clamp(r * 100.0f, 25.0f, 10000.0f));
          od.distances[bin] = std::min(od.distances[bin], cm);
        }
        px4_obs_pub_->publish(od);
      });
    px4_obs_pub_ = this->create_publisher<px4_msgs::msg::ObstacleDistance>(
      "/fmu/in/obstacle_distance", 10);
#endif

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    bat_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    land_detected_pub_ = this->create_publisher<std_msgs::msg::Bool>("/land_detected", 10);
#ifdef HAVE_PX4_DISTANCE_SENSOR
    px4_range_sub_ = this->create_subscription<px4_msgs::msg::DistanceSensor>(
      "/fmu/out/distance_sensor", px4_qos,
      [this](const px4_msgs::msg::DistanceSensor & msg) {
        if (!std::isfinite(msg.current_distance) || msg.current_distance <= 0.05f) {
          return;
        }
        sensor_msgs::msg::Range rng;
        rng.header.stamp = this->now();
        rng.header.frame_id = "base_link";
        rng.radiation_type = sensor_msgs::msg::Range::INFRARED;
        rng.field_of_view = msg.h_fov;
        rng.min_range = msg.min_distance;
        rng.max_range = msg.max_distance;
        rng.range = msg.current_distance;
        range_pub_->publish(rng);
      });
    range_pub_ = this->create_publisher<sensor_msgs::msg::Range>("/rangefinder", 10);
#endif

    offboard_mode_pub_ = this->create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", 10);
    traj_pub_ = this->create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", 10);
    veh_cmd_pub_ = this->create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", 10);
    landing_target_pub_ = this->create_publisher<px4_msgs::msg::LandingTargetPose>(
      "/fmu/in/landing_target_pose", 10);
    px4_vio_pub_ = this->create_publisher<px4_msgs::msg::VehicleOdometry>(
      "/fmu/in/vehicle_visual_odometry", 10);

    // 20 Hz offboard heartbeat (>2 Hz required by PX4 failsafe)
    timer_ = this->create_timer(50ms, std::bind(&Px4OffboardBridge::step, this));
    diag_updater_ = std::make_unique<diagnostic_updater::Updater>(this);
    diag_updater_->setHardwareID("pixhawk6c_mini_px4");
    diag_updater_->add("offboard_link", this, &Px4OffboardBridge::produce_diagnostics);
    RCLCPP_INFO(this->get_logger(), "PX4 Offboard Bridge started (uXRCE-DDS Pixhawk 6C Mini HAL)");
  }

private:
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat) {
    const double cmd_age = has_cmd_ ? (this->now() - last_cmd_time_).seconds() : 999.0;
    if (cmd_age > this->get_parameter("cmd_timeout_sec").as_double()) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Velocity cmd stale (zero hold)");
    } else {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "PX4 Offboard streaming");
    }
    stat.add("cmd_age_s", cmd_age);
    stat.add("offboard_ticks", offboard_counter_);
  }
  uint64_t now_us() {
    return static_cast<uint64_t>(this->now().nanoseconds() / 1000LL);
  }

  void send_vehicle_command(uint16_t cmd, float param1 = 0.0f, float param2 = 0.0f) {
    px4_msgs::msg::VehicleCommand msg{};
    msg.timestamp = now_us();
    msg.command = cmd;
    msg.param1 = param1;
    msg.param2 = param2;
    msg.target_system = 1;
    msg.target_component = 1;
    msg.source_system = 1;
    msg.source_component = 1;
    msg.from_external = true;
    veh_cmd_pub_->publish(msg);
  }

  void publish_landing_target(const geometry_msgs::msg::PointStamped & target) {
    px4_msgs::msg::LandingTargetPose msg{};
    msg.timestamp = now_us();
    msg.is_static = false;
    msg.rel_pos_valid = true;
    msg.rel_vel_valid = false;
    // Body FLU -> Body FRD (x_frd = x_flu, y_frd = -y_flu, z_frd = target.z down)
    msg.x_rel = static_cast<float>(target.point.x);
    msg.y_rel = static_cast<float>(-target.point.y);
    msg.z_rel = static_cast<float>(std::max(0.1, target.point.z));
    landing_target_pub_->publish(msg);
  }

  void step() {
    const uint64_t ts = now_us();

    px4_msgs::msg::OffboardControlMode mode{};
    mode.timestamp = ts;
    mode.position = false;
    mode.velocity = true;
    mode.acceleration = false;
    mode.attitude = false;
    mode.body_rate = false;
    offboard_mode_pub_->publish(mode);

    const float nan = std::numeric_limits<float>::quiet_NaN();
    px4_msgs::msg::TrajectorySetpoint sp{};
    sp.timestamp = ts;
    sp.position = {nan, nan, nan};

    const double timeout = this->get_parameter("cmd_timeout_sec").as_double();
    if (has_cmd_ && (this->now() - last_cmd_time_).seconds() <= timeout) {
      // Body FLU -> ENU -> PX4 NED
      const double bx = std::isfinite(last_cmd_.twist.linear.x) ? last_cmd_.twist.linear.x : 0.0;
      const double by = std::isfinite(last_cmd_.twist.linear.y) ? last_cmd_.twist.linear.y : 0.0;
      const double bz = std::isfinite(last_cmd_.twist.linear.z) ? last_cmd_.twist.linear.z : 0.0;
      const double wz = std::isfinite(last_cmd_.twist.angular.z) ? last_cmd_.twist.angular.z : 0.0;
      const Eigen::Vector2d enu_v = Eigen::Rotation2Dd(enu_yaw_) * Eigen::Vector2d(bx, by);
      sp.velocity = {
        static_cast<float>(std::clamp(enu_v.y(), -10.0, 10.0)),   // North
        static_cast<float>(std::clamp(enu_v.x(), -10.0, 10.0)),   // East
        static_cast<float>(std::clamp(-bz, -5.0, 5.0))            // Down
      };
      sp.yaw = nan;
      sp.yawspeed = static_cast<float>(std::clamp(-wz, -3.0, 3.0));
    } else {
      sp.velocity = {0.0f, 0.0f, 0.0f};
      sp.yaw = nan;
      sp.yawspeed = 0.0f;
    }
    traj_pub_->publish(sp);

    if (this->get_parameter("auto_arm").as_bool() && offboard_counter_ == 20) {
      // Switch to OFFBOARD (param1=1 custom, param2=6 PX4_CUSTOM_MAIN_MODE_OFFBOARD) and ARM
      send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
      send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0f);
    }
    if (offboard_counter_ < 1000) {
      ++offboard_counter_;
    }
  }

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr landing_target_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_odom_sub_;
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr px4_bat_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleLandDetected>::SharedPtr px4_land_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr visual_odom_sub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr bat_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr land_detected_pub_;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_mode_pub_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr traj_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr veh_cmd_pub_;
  rclcpp::Publisher<px4_msgs::msg::LandingTargetPose>::SharedPtr landing_target_pub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr px4_vio_pub_;
#ifdef HAVE_PX4_OBSTACLE_DISTANCE
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr mono_scan_sub_;
  rclcpp::Publisher<px4_msgs::msg::ObstacleDistance>::SharedPtr px4_obs_pub_;
#endif
#ifdef HAVE_PX4_DISTANCE_SENSOR
  rclcpp::Subscription<px4_msgs::msg::DistanceSensor>::SharedPtr px4_range_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
#endif

  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<diagnostic_updater::Updater> diag_updater_;
  geometry_msgs::msg::TwistStamped last_cmd_{};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  double enu_yaw_ = 0.0;
  bool has_cmd_ = false;
  int offboard_counter_ = 0;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Px4OffboardBridge>());
  rclcpp::shutdown();
  return 0;
}
