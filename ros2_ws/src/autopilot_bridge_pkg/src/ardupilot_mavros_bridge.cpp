#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <Eigen/Geometry>

#include "rclcpp/rclcpp.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "drone_interfaces/msg/mission_state.hpp"
#include "drone_interfaces/msg/mono_scan.hpp"
#include "mavros_msgs/msg/extended_state.hpp"
#include "mavros_msgs/msg/landing_target.hpp"
#include "mavros_msgs/msg/rc_in.hpp"
#include "mavros_msgs/msg/state.hpp"
#include "mavros_msgs/srv/command_bool.hpp"
#include "mavros_msgs/srv/command_long.hpp"
#include "mavros_msgs/srv/set_mode.hpp"

using namespace std::chrono_literals;

class ArduPilotMavrosBridge : public rclcpp::Node {
public:
  ArduPilotMavrosBridge() : Node("ardupilot_mavros_bridge") {
    this->declare_parameter("auto_arm", false);
    this->declare_parameter("gps_denied", false);
    this->declare_parameter("no_position_mode", false);
    this->declare_parameter("relay_obstacle_scan", false);
    this->declare_parameter("cmd_timeout_sec", 0.5);
    this->declare_parameter("max_agl_ceiling_m", 7.15);
    this->declare_parameter("payload_servo_channel", 9);

    auto sensor_qos = rclcpp::SensorDataQoS();

    // Shared Autonomy Core outputs -> MAVROS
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

    mission_state_sub_ = this->create_subscription<drone_interfaces::msg::MissionState>(
      "/mission_state", 10, [this](const drone_interfaces::msg::MissionState & msg) {
        mission_state_ = msg.state;
      });

    visual_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/visual_odom", 10, [this](const nav_msgs::msg::Odometry & msg) {
        if (!this->get_parameter("gps_denied").as_bool()) {
          return;
        }
        const auto & p = msg.pose.pose.position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
          return;
        }
        geometry_msgs::msg::PoseStamped vp;
        vp.header = msg.header;
        vp.header.frame_id = "map";
        vp.pose = msg.pose.pose;
        const auto & q = vp.pose.orientation;
        const double qnorm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
        if (!std::isfinite(qnorm) || qnorm < 1e-3) {
          vp.pose.orientation.x = 0.0;
          vp.pose.orientation.y = 0.0;
          vp.pose.orientation.z = 0.0;
          vp.pose.orientation.w = 1.0;
        }
        mav_vision_pose_pub_->publish(vp);
      });

    mono_scan_sub_ = this->create_subscription<drone_interfaces::msg::MonoScan>(
      "/mono_scan", 10, [this](const drone_interfaces::msg::MonoScan & msg) {
        if (!this->get_parameter("relay_obstacle_scan").as_bool() || msg.ranges.empty()) {
          return;
        }
        sensor_msgs::msg::LaserScan scan;
        scan.header = msg.header;
        scan.header.frame_id = "base_link";
        scan.angle_min = msg.angle_min;
        scan.angle_increment = msg.angle_increment;
        scan.angle_max = msg.angle_min + msg.angle_increment * static_cast<float>(msg.ranges.size() - 1);
        scan.range_min = 0.25f;
        scan.range_max = msg.range_max;
        scan.ranges.resize(msg.ranges.size());
        for (size_t k = 0; k < msg.ranges.size(); ++k) {
          const bool ray_ok = (k >= msg.valid.size() || msg.valid[k]) &&
            std::isfinite(msg.ranges[k]) && msg.ranges[k] > 0.1f;
          // Emit NaN for invalid rays so ArduPilot never mistakes dark/unmeasured sectors for open free space
          scan.ranges[k] = ray_ok ? msg.ranges[k] : std::numeric_limits<float>::quiet_NaN();
        }
        mav_obstacle_pub_->publish(scan);
      });

    // MAVROS -> Shared Autonomy Core inputs
    mav_odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/mavros/local_position/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry & msg) {
        current_yaw_ = tf2::getYaw(msg.pose.pose.orientation);
        current_alt_ = msg.pose.pose.position.z;
        has_odom_ = true;
        odom_pub_->publish(msg);
      });

    mav_imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/mavros/imu/data", sensor_qos,
      [this](const sensor_msgs::msg::Imu & msg) {
        imu_pub_->publish(msg);
      });

    mav_bat_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      "/mavros/battery", sensor_qos,
      [this](const sensor_msgs::msg::BatteryState & msg) {
        bat_pub_->publish(msg);
      });

    mav_state_sub_ = this->create_subscription<mavros_msgs::msg::State>(
      "/mavros/state", 10, [this](const mavros_msgs::msg::State & msg) {
        fcu_state_ = msg;
      });

    mav_ext_sub_ = this->create_subscription<mavros_msgs::msg::ExtendedState>(
      "/mavros/extended_state", 10, [this](const mavros_msgs::msg::ExtendedState & msg) {
        std_msgs::msg::Bool landed;
        landed.data = (msg.landed_state == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND);
        land_detected_pub_->publish(landed);
      });

    mav_range_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/mavros/distance_sensor/rangefinder_pub", sensor_qos,
      [this](const sensor_msgs::msg::Range & msg) {
        if (std::isfinite(msg.range) && msg.range > 0.05f) {
          range_alt_m_ = msg.range;
          has_range_ = true;
        }
        range_pub_->publish(msg);
      });

    mav_gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/mavros/global_position/global", sensor_qos,
      [this](const sensor_msgs::msg::NavSatFix & msg) {
        gps_pub_->publish(msg);
      });

    mav_rel_alt_sub_ = this->create_subscription<std_msgs::msg::Float64>(
      "/mavros/global_position/rel_alt", sensor_qos,
      [this](const std_msgs::msg::Float64 & msg) {
        if (std::isfinite(msg.data)) {
          rel_alt_m_ = msg.data;
        }
        rel_alt_pub_->publish(msg);
      });

    mav_rc_sub_ = this->create_subscription<mavros_msgs::msg::RCIn>(
      "/mavros/rc/in", sensor_qos,
      [this](const mavros_msgs::msg::RCIn & msg) {
        std_msgs::msg::Int32MultiArray out;
        out.data.reserve(msg.channels.size());
        for (uint16_t ch : msg.channels) {
          out.data.push_back(static_cast<int32_t>(ch));
        }
        rc_pub_->publish(out);
      });

    payload_release_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/payload/release", 10,
      [this](const std_msgs::msg::Bool & msg) {
        if (!cmd_long_client_->service_is_ready()) {
          RCLCPP_WARN(this->get_logger(), "MAVROS cmd/command service not ready for SERVO%ld",
            this->get_parameter("payload_servo_channel").as_int());
          return;
        }
        auto req = std::make_shared<mavros_msgs::srv::CommandLong::Request>();
        req->command = 183;  // MAV_CMD_DO_SET_SERVO
        req->param1 = static_cast<float>(this->get_parameter("payload_servo_channel").as_int());
        req->param2 = msg.data ? 1900.0f : 1100.0f;
        cmd_long_client_->async_send_request(req);
        RCLCPP_INFO(this->get_logger(), "Sent MAV_CMD_DO_SET_SERVO ch=%.0f pwm=%.0f", req->param1, req->param2);
      });

    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/data", 10);
    bat_pub_ = this->create_publisher<sensor_msgs::msg::BatteryState>("/battery", 10);
    land_detected_pub_ = this->create_publisher<std_msgs::msg::Bool>("/land_detected", 10);
    range_pub_ = this->create_publisher<sensor_msgs::msg::Range>("/rangefinder", 10);
    gps_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/drone/gps_wgs84", 10);
    rel_alt_pub_ = this->create_publisher<std_msgs::msg::Float64>("/drone/rel_alt_m", 10);
    rc_pub_ = this->create_publisher<std_msgs::msg::Int32MultiArray>("/drone/rc_channels", 10);

    mav_vel_pub_ = this->create_publisher<geometry_msgs::msg::TwistStamped>(
      "/mavros/setpoint_velocity/cmd_vel", 10);
    mav_landing_pub_ = this->create_publisher<mavros_msgs::msg::LandingTarget>(
      "/mavros/landing_target/raw", 10);
    mav_vision_pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
      "/mavros/vision_pose/pose", 10);
    mav_obstacle_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
      "/mavros/obstacle/send", 10);

    arm_client_ = this->create_client<mavros_msgs::srv::CommandBool>("/mavros/cmd/arming");
    mode_client_ = this->create_client<mavros_msgs::srv::SetMode>("/mavros/set_mode");
    cmd_long_client_ = this->create_client<mavros_msgs::srv::CommandLong>("/mavros/cmd/command");

    // 20 Hz setpoint stream keeps ArduPilot GUIDED mode responsive and failsafe-safe
    timer_ = this->create_timer(50ms, std::bind(&ArduPilotMavrosBridge::step, this));

    diag_updater_ = std::make_unique<diagnostic_updater::Updater>(this);
    diag_updater_->setHardwareID("pixhawk6c_mini_ardupilot");
    diag_updater_->add("fcu_link", this, &ArduPilotMavrosBridge::produce_diagnostics);

    RCLCPP_INFO(this->get_logger(), "ArduPilot MAVROS Bridge started (Pixhawk 6C Mini HAL)");
  }

private:
  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat) {
    const double cmd_age = has_cmd_ ? (this->now() - last_cmd_time_).seconds() : 999.0;
    if (!fcu_state_.connected) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "MAVROS FCU disconnected");
    } else if (cmd_age > this->get_parameter("cmd_timeout_sec").as_double()) {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "Velocity cmd stale (hovering)");
    } else {
      stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "MAVROS FCU active");
    }
    stat.add("fcu_connected", fcu_state_.connected);
    stat.add("fcu_mode", fcu_state_.mode);
    stat.add("fcu_armed", fcu_state_.armed);
    stat.add("cmd_age_s", cmd_age);
  }
  void publish_landing_target(const geometry_msgs::msg::PointStamped & target) {
    // target.point.{x, y} = body FLU horizontal offset (m), z = height AGL estimate (m)
    const double z = std::max(0.25, static_cast<double>(target.point.z));
    mavros_msgs::msg::LandingTarget msg;
    msg.header.stamp = this->now();
    msg.header.frame_id = "base_link";
    msg.target_num = 0;
    msg.frame = mavros_msgs::msg::LandingTarget::BODY_OFFSET_NED;
    msg.type = mavros_msgs::msg::LandingTarget::VISION_FIDUCIAL;
    msg.angle[0] = static_cast<float>(std::atan2(-target.point.y, z));
    msg.angle[1] = static_cast<float>(std::atan2(-target.point.x, z));
    msg.distance = static_cast<float>(z);
    mav_landing_pub_->publish(msg);
  }

  void maybe_request_guided_and_arm() {
    if (!this->get_parameter("auto_arm").as_bool() || !fcu_state_.connected) {
      return;
    }
    // EKF3 ExternalNav (/mavros/vision_pose/pose + EK3_SRC1_POSXY=6) uses GUIDED (GUIDED_NOGPS rejects velocity setpoints)
    const std::string target_mode = this->get_parameter("no_position_mode").as_bool()
      ? "GUIDED_NOGPS" : "GUIDED";

    if (fcu_state_.mode != target_mode && mode_client_->service_is_ready()) {
      if ((this->now() - last_mode_req_).seconds() > 2.0) {
        auto req = std::make_shared<mavros_msgs::srv::SetMode::Request>();
        req->custom_mode = target_mode;
        mode_client_->async_send_request(req);
        last_mode_req_ = this->now();
      }
      return;
    }

    if (!fcu_state_.armed && fcu_state_.mode == target_mode && arm_client_->service_is_ready()) {
      if ((this->now() - last_arm_req_).seconds() > 2.0) {
        auto req = std::make_shared<mavros_msgs::srv::CommandBool::Request>();
        req->value = true;
        arm_client_->async_send_request(req);
        last_arm_req_ = this->now();
      }
    }
  }

  void step() {
    maybe_request_guided_and_arm();

    geometry_msgs::msg::TwistStamped enu_cmd;
    enu_cmd.header.stamp = this->now();
    enu_cmd.header.frame_id = "map";

    const double timeout = this->get_parameter("cmd_timeout_sec").as_double();
    if (has_cmd_ && (this->now() - last_cmd_time_).seconds() <= timeout) {
      // Rotate body FLU /cmd_vel into world ENU for /mavros/setpoint_velocity/cmd_vel
      const double bx = std::isfinite(last_cmd_.twist.linear.x) ? last_cmd_.twist.linear.x : 0.0;
      const double by = std::isfinite(last_cmd_.twist.linear.y) ? last_cmd_.twist.linear.y : 0.0;
      double bz = std::isfinite(last_cmd_.twist.linear.z) ? last_cmd_.twist.linear.z : 0.0;
      const double agl_now = has_range_ ? range_alt_m_ : std::max(current_alt_, rel_alt_m_);
      const double ceiling = this->get_parameter("max_agl_ceiling_m").as_double();
      if (agl_now >= ceiling && bz > 0.0) {
        bz = 0.0;  // Enforce ISDC 25 ft (7.62 m) competition ceiling with margin
      }
      const double wz = std::isfinite(last_cmd_.twist.angular.z) ? last_cmd_.twist.angular.z : 0.0;
      const Eigen::Vector2d enu_v = Eigen::Rotation2Dd(current_yaw_) * Eigen::Vector2d(bx, by);
      enu_cmd.twist.linear.x = std::clamp(enu_v.x(), -10.0, 10.0);
      enu_cmd.twist.linear.y = std::clamp(enu_v.y(), -10.0, 10.0);
      enu_cmd.twist.linear.z = std::clamp(bz, -5.0, 5.0);
      enu_cmd.twist.angular.z = std::clamp(wz, -3.0, 3.0);
    }

    mav_vel_pub_->publish(enu_cmd);
  }

  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr landing_target_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MissionState>::SharedPtr mission_state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr visual_odom_sub_;
  rclcpp::Subscription<drone_interfaces::msg::MonoScan>::SharedPtr mono_scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr mav_odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr mav_imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr mav_bat_sub_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr mav_state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr mav_ext_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr mav_range_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr mav_gps_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr mav_rel_alt_sub_;
  rclcpp::Subscription<mavros_msgs::msg::RCIn>::SharedPtr mav_rc_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr payload_release_sub_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr bat_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr land_detected_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Range>::SharedPtr range_pub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr gps_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr rel_alt_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr rc_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr mav_vel_pub_;
  rclcpp::Publisher<mavros_msgs::msg::LandingTarget>::SharedPtr mav_landing_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mav_vision_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr mav_obstacle_pub_;

  rclcpp::Client<mavros_msgs::srv::CommandBool>::SharedPtr arm_client_;
  rclcpp::Client<mavros_msgs::srv::SetMode>::SharedPtr mode_client_;
  rclcpp::Client<mavros_msgs::srv::CommandLong>::SharedPtr cmd_long_client_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<diagnostic_updater::Updater> diag_updater_;

  geometry_msgs::msg::TwistStamped last_cmd_{};
  mavros_msgs::msg::State fcu_state_{};
  std::string mission_state_ = "TAKEOFF";
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_mode_req_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_arm_req_{0, 0, RCL_ROS_TIME};
  double current_yaw_ = 0.0;
  double current_alt_ = 0.0;
  double rel_alt_m_ = 0.0;
  double range_alt_m_ = 0.0;
  bool has_range_ = false;
  bool has_odom_ = false;
  bool has_cmd_ = false;
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ArduPilotMavrosBridge>());
  rclcpp::shutdown();
  return 0;
}
