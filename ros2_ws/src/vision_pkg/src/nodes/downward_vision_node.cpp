#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Geometry>

#include "cv_bridge/cv_bridge.hpp"
#include "image_geometry/pinhole_camera_model.hpp"
#include "opencv2/core/utility.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/objdetect/aruco_detector.hpp"
#include "opencv2/video/tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "vision_pkg/optical_flow_estimators.hpp"

namespace {
double median_val(std::vector<double> & v) {
  if (v.empty()) return 0.0;
  const size_t mid = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + mid, v.end());
  return v[mid];
}
}  // namespace

namespace vision_pkg
{

class DownwardVisionNode : public rclcpp::Node {
public:
  explicit DownwardVisionNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("downward_vision_node", rclcpp::NodeOptions(options).use_intra_process_comms(true)),
    aruco_detector_(cv::aruco::getPredefinedDictionary(cv::aruco::DICT_4X4_50))
  {
    this->declare_parameter("image_topic", "/camera/downward/image_raw");
    this->declare_parameter("camera_info_topic", "/camera/downward/camera_info");
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("marker_id", 0);
    this->declare_parameter("marker_size_m", 0.90);
    this->declare_parameter("min_scale_alt_m", 0.50);
    this->declare_parameter("flow_fps", 20.0);
    this->declare_parameter("aruco_fps", 6.0);
    this->declare_parameter("cv_num_threads", 1);

    cv::setNumThreads(std::clamp(static_cast<int>(this->get_parameter("cv_num_threads").as_int()), 1, 8));

    auto sensor_qos = rclcpp::SensorDataQoS();
    const std::string topic = this->get_parameter("image_topic").as_string();

    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      topic, sensor_qos,
      std::bind(&DownwardVisionNode::image_callback, this, std::placeholders::_1));

    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      this->get_parameter("camera_info_topic").as_string(), sensor_qos,
      [this](const sensor_msgs::msg::CameraInfo & msg) {
        if (msg.k[0] > 1.0 && msg.width > 0 && msg.height > 0) {
          const double sx = 320.0 / static_cast<double>(msg.width);
          const double sy = 240.0 / static_cast<double>(msg.height);
          sensor_msgs::msg::CameraInfo ci = msg;
          ci.width = 320;
          ci.height = 240;
          ci.k[0] *= sx; ci.k[2] *= sx; ci.k[4] *= sy; ci.k[5] *= sy;
          ci.p = {ci.k[0], 0.0, ci.k[2], 0.0, 0.0, ci.k[4], ci.k[5], 0.0, 0.0, 0.0, 1.0, 0.0};
          cam_model_.fromCameraInfo(ci);
        }
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos, [this](const nav_msgs::msg::Odometry & msg) {
        // Barometer / EKF2 altitude (zero LiDAR)
        baro_z_ = std::max(0.0, msg.pose.pose.position.z);
        yaw_ = tf2::getYaw(msg.pose.pose.orientation);
        const rclcpp::Time stamp = (msg.header.stamp.sec == 0 && msg.header.stamp.nanosec == 0)
          ? this->now()
          : rclcpp::Time(msg.header.stamp);
        if (std::hypot(msg.twist.twist.linear.x, msg.twist.twist.linear.y) > 0.05) {
          vx_world_ = msg.twist.twist.linear.x;
          vy_world_ = msg.twist.twist.linear.y;
        } else if (has_odom_hist_) {
          const double dt_o = (stamp - last_odom_time_).seconds();
          if (dt_o > 0.01 && dt_o < 0.5) {
            vx_world_ = (msg.pose.pose.position.x - prev_odom_x_) / dt_o;
            vy_world_ = (msg.pose.pose.position.y - prev_odom_y_) / dt_o;
          }
        }
        prev_odom_x_ = msg.pose.pose.position.x;
        prev_odom_y_ = msg.pose.pose.position.y;
        last_odom_time_ = stamp;
        has_odom_hist_ = true;
      });

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos, [this](const sensor_msgs::msg::Imu & msg) {
        gyro_x_ = msg.angular_velocity.x;
        gyro_y_ = msg.angular_velocity.y;
      });

    range_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/rangefinder", sensor_qos, [this](const sensor_msgs::msg::Range & msg) {
        if (std::isfinite(msg.range) && msg.range > 0.05f &&
            (msg.max_range <= msg.min_range || (msg.range >= msg.min_range && msg.range <= msg.max_range)))
        {
          range_z_ = msg.range;
          last_range_time_ = this->now();
          has_range_ = true;
        }
      });

    vis_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/visual_odom", 10);
    landing_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/landing_target", 10);
    terrain_pub_ = this->create_publisher<drone_interfaces::msg::TerrainStatus>("/terrain_agl", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "DownwardVisionNode started (4-quadrant AGL + flow + ArUco ID=%ld) on %s",
      this->get_parameter("marker_id").as_int(), topic.c_str());
  }

private:
  void detect_landing_pad(
    const cv::Mat & gray,
    const rclcpp::Time & stamp,
    double fx,
    double fy)
  {
    std::vector<int> ids;
    std::vector<std::vector<cv::Point2f>> corners;
    aruco_detector_.detectMarkers(gray, corners, ids);

    const int target_id = static_cast<int>(this->get_parameter("marker_id").as_int());
    const double marker_size = this->get_parameter("marker_size_m").as_double();

    for (size_t i = 0; i < ids.size(); ++i) {
      if (ids[i] != target_id || corners[i].size() < 4) {
        continue;
      }
      cv::Point2f center(0.0f, 0.0f);
      for (const auto & p : corners[i]) {
        center += p;
      }
      center *= 0.25f;

      // Apparent marker side length in pixels gives metric height without LiDAR
      double perim = 0.0;
      for (size_t k = 0; k < 4; ++k) {
        perim += cv::norm(corners[i][k] - corners[i][(k + 1) % 4]);
      }
      const double side_px = std::max(4.0, perim * 0.25);
      const double est_alt = std::clamp((marker_size * fx) / side_px, 0.15, 25.0);
      last_aruco_alt_ = est_alt;
      last_aruco_time_ = stamp;
      has_aruco_alt_ = true;

      const double cx = gray.cols * 0.5;
      const double cy = gray.rows * 0.5;
      // Camera pitched +90 deg down: optical X (+right) = body -Y, optical Y (+down) = body -X
      geometry_msgs::msg::PointStamped target;
      target.header.stamp = stamp;
      target.header.frame_id = "base_link";
      target.point.x = -((center.y - cy) / fy) * est_alt;
      target.point.y = -((center.x - cx) / fx) * est_alt;
      target.point.z = est_alt;
      landing_pub_->publish(target);
      break;
    }
  }

  void image_callback(const sensor_msgs::msg::Image::SharedPtr msg) {
    const rclcpp::Time stamp = (msg->header.stamp.sec == 0 && msg->header.stamp.nanosec == 0)
      ? this->now()
      : rclcpp::Time(msg->header.stamp);

    if (!prev_pyr_.empty()) {
      const double dt_raw = (stamp - last_stamp_).seconds();
      const double max_fps = this->get_parameter("flow_fps").as_double();
      const double min_dt = (max_fps > 0.0) ? (1.0 / max_fps) : 0.02;
      if (dt_raw >= 0.0 && dt_raw < min_dt * 0.92) {
        return;
      }
    }

    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "mono8");
    } catch (const cv_bridge::Exception &) {
      try {
        cv_ptr = cv_bridge::toCvCopy(msg, "mono8");
      } catch (const cv_bridge::Exception &) {
        return;
      }
    }

    if (cv_ptr->image.cols != 320 || cv_ptr->image.rows != 240) {
      cv::resize(cv_ptr->image, curr_gray_buf_, cv::Size(320, 240), 0, 0, cv::INTER_AREA);
    } else {
      cv_ptr->image.copyTo(curr_gray_buf_);
    }

    static const cv::Size kFlowWin(15, 15);
    constexpr int kMaxLevel = 2;

    const double hfov = this->get_parameter("hfov_rad").as_double();
    const bool has_cam = cam_model_.initialized() && cam_model_.fx() > 1.0;
    const double fx = has_cam ? cam_model_.fx() : (curr_gray_buf_.cols / (2.0 * std::tan(hfov * 0.5)));
    const double fy = has_cam ? cam_model_.fy() : fx;

    const double aruco_fps = this->get_parameter("aruco_fps").as_double();
    const double aruco_period = (aruco_fps > 0.0) ? (1.0 / aruco_fps) * 0.92 : 0.0;
    if (last_aruco_scan_.nanoseconds() == 0 || (stamp - last_aruco_scan_).seconds() >= aruco_period ||
        (stamp - last_aruco_scan_).seconds() < 0.0)
    {
      detect_landing_pad(curr_gray_buf_, stamp, fx, fy);
      last_aruco_scan_ = stamp;
    }

    if (prev_pyr_.empty() || last_stamp_.nanoseconds() == 0 || (stamp - last_stamp_).seconds() <= 0.0) {
      cv::buildOpticalFlowPyramid(curr_gray_buf_, prev_pyr_, kFlowWin, kMaxLevel, true);
      std::swap(prev_gray_buf_, curr_gray_buf_);
      last_stamp_ = stamp;
      return;
    }
    const double dt = (stamp - last_stamp_).seconds();

    prev_pts_buf_.clear();
    cv::goodFeaturesToTrack(prev_gray_buf_, prev_pts_buf_, 60, 0.01, 14.0);
    if (prev_pts_buf_.size() >= 6) {
      cv::buildOpticalFlowPyramid(curr_gray_buf_, next_pyr_, kFlowWin, kMaxLevel, true);
      next_pts_buf_.clear();
      status_buf_.clear();
      err_buf_.clear();
      cv::calcOpticalFlowPyrLK(
        prev_pyr_, next_pyr_, prev_pts_buf_, next_pts_buf_, status_buf_, err_buf_, kFlowWin, kMaxLevel);

      dus_buf_.clear();
      dvs_buf_.clear();
      agl_samples_buf_.clear();
      for (size_t i = 0; i < prev_pts_buf_.size(); ++i) {
        if (status_buf_[i] && err_buf_[i] < 15.0f) {
          const double du_raw = next_pts_buf_[i].x - prev_pts_buf_[i].x;
          const double dv_raw = next_pts_buf_[i].y - prev_pts_buf_[i].y;
          dus_buf_.push_back(du_raw);
          dvs_buf_.push_back(dv_raw);
          agl_samples_buf_.push_back({
            prev_pts_buf_[i].x, prev_pts_buf_[i].y,
            du_raw + gyro_x_ * fx * dt,
            dv_raw + gyro_y_ * fy * dt});
        }
      }

      const bool fresh_aruco = has_aruco_alt_ && ((stamp - last_aruco_time_).seconds() < 0.6);
      const bool fresh_range = has_range_ && ((this->now() - last_range_time_).seconds() < 0.5);
      const auto agl_out = agl_estimator_.update(
        agl_samples_buf_, vx_world_, vy_world_, baro_z_, dt, fx, fy,
        static_cast<double>(curr_gray_buf_.cols), static_cast<double>(curr_gray_buf_.rows),
        fresh_range, range_z_, fresh_aruco, last_aruco_alt_);

      auto terrain_msg = std::make_unique<drone_interfaces::msg::TerrainStatus>();
      terrain_msg->header.stamp = stamp;
      terrain_msg->header.frame_id = "base_link";
      terrain_msg->agl_m = static_cast<float>(agl_out.agl_m);
      terrain_msg->terrain_z_m = static_cast<float>(agl_out.terrain_z_m);
      terrain_msg->slope_pitch_rad = static_cast<float>(agl_out.slope_pitch_rad);
      terrain_msg->slope_roll_rad = static_cast<float>(agl_out.slope_roll_rad);
      terrain_msg->under_belly_clearance_m = static_cast<float>(agl_out.under_belly_clearance_m);
      terrain_msg->safe_to_land = agl_out.safe_to_land;
      terrain_msg->confidence = static_cast<float>(agl_out.confidence);
      terrain_pub_->publish(std::move(terrain_msg));

      if (dus_buf_.size() >= 4) {
        const double raw_du_med = median_val(dus_buf_);
        const double raw_dv_med = median_val(dvs_buf_);
        filtered_du_buf_.clear();
        filtered_dv_buf_.clear();
        for (size_t i = 0; i < dus_buf_.size(); ++i) {
          if (std::abs(dus_buf_[i] - raw_du_med) <= 12.0 &&
              std::abs(dvs_buf_[i] - raw_dv_med) <= 12.0)
          {
            filtered_du_buf_.push_back(dus_buf_[i]);
            filtered_dv_buf_.push_back(dvs_buf_[i]);
          }
        }
        const double clean_du = filtered_du_buf_.empty() ? raw_du_med : median_val(filtered_du_buf_);
        const double clean_dv = filtered_dv_buf_.empty() ? raw_dv_med : median_val(filtered_dv_buf_);

        // Pitch (+gyro_y) shifts ground along image Y (dv < 0); Roll (+gyro_x) shifts ground along image X (du < 0)
        const double du_med = clean_du + gyro_x_ * fx * dt;
        const double dv_med = clean_dv + gyro_y_ * fy * dt;
        const double gated_du = (std::abs(du_med) < 0.30) ? 0.0 : du_med;
        const double gated_dv = (std::abs(dv_med) < 0.30) ? 0.0 : dv_med;

        const double ref_z = agl_out.agl_m;
        const double z_scale = std::max(this->get_parameter("min_scale_alt_m").as_double(), ref_z);

        // Ground image shifts opposite to drone motion
        const Eigen::Vector2d v_body(
          (gated_dv / (fy * dt)) * z_scale,
          (gated_du / (fx * dt)) * z_scale);
        const Eigen::Vector2d v_enu = Eigen::Rotation2Dd(yaw_) * v_body;

        est_x_ += v_enu.x() * dt;
        est_y_ += v_enu.y() * dt;

        tf2::Quaternion q_yaw;
        q_yaw.setRPY(0.0, 0.0, yaw_);

        auto vo = std::make_unique<nav_msgs::msg::Odometry>();
        vo->header.stamp = stamp;
        vo->header.frame_id = "odom";
        vo->child_frame_id = "base_link";
        vo->pose.pose.position.x = est_x_;
        vo->pose.pose.position.y = est_y_;
        vo->pose.pose.position.z = ref_z;
        vo->pose.pose.orientation = tf2::toMsg(q_yaw);
        vo->twist.twist.linear.x = v_enu.x();
        vo->twist.twist.linear.y = v_enu.y();
        const double vel_var = (filtered_du_buf_.size() >= 6) ? 0.04 : 0.25;
        vo->twist.covariance[0] = vel_var;
        vo->twist.covariance[7] = vel_var;
        vo->twist.covariance[14] = 0.25;
        vo->pose.covariance[0] = 0.08;
        vo->pose.covariance[7] = 0.08;
        vo->pose.covariance[14] = 0.25;
        vis_odom_pub_->publish(std::move(vo));
      } else {
        auto vo = std::make_unique<nav_msgs::msg::Odometry>();
        vo->header.stamp = stamp;
        vo->header.frame_id = "odom";
        vo->child_frame_id = "base_link";
        vo->pose.pose.position.x = est_x_;
        vo->pose.pose.position.y = est_y_;
        vo->pose.pose.position.z = baro_z_;
        vo->pose.pose.orientation.z = std::sin(yaw_ * 0.5);
        vo->pose.pose.orientation.w = std::cos(yaw_ * 0.5);
        vo->twist.covariance[0] = 999.0;
        vo->twist.covariance[7] = 999.0;
        vis_odom_pub_->publish(std::move(vo));
      }
      std::swap(prev_pyr_, next_pyr_);
    } else {
      cv::buildOpticalFlowPyramid(curr_gray_buf_, prev_pyr_, kFlowWin, kMaxLevel, true);
    }

    std::swap(prev_gray_buf_, curr_gray_buf_);
    last_stamp_ = stamp;
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr vis_odom_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr landing_pub_;
  rclcpp::Publisher<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_pub_;

  OpticalFlowAglEstimator agl_estimator_;
  cv::aruco::ArucoDetector aruco_detector_;
  cv::Mat prev_gray_buf_;
  cv::Mat curr_gray_buf_;
  std::vector<cv::Mat> prev_pyr_;
  std::vector<cv::Mat> next_pyr_;
  std::vector<cv::Point2f> prev_pts_buf_;
  std::vector<cv::Point2f> next_pts_buf_;
  std::vector<uchar> status_buf_;
  std::vector<float> err_buf_;
  std::vector<double> dus_buf_, dvs_buf_;
  std::vector<double> filtered_du_buf_, filtered_dv_buf_;
  std::vector<FlowSample> agl_samples_buf_;
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_aruco_scan_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_aruco_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_range_time_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_odom_time_{0, 0, RCL_ROS_TIME};
  double baro_z_ = 0.0;
  double vx_world_ = 0.0;
  double vy_world_ = 0.0;
  double prev_odom_x_ = 0.0;
  double prev_odom_y_ = 0.0;
  bool has_odom_hist_ = false;
  double range_z_ = 0.0;
  bool has_range_ = false;
  double last_aruco_alt_ = 0.0;
  bool has_aruco_alt_ = false;
  double yaw_ = 0.0;
  double gyro_x_ = 0.0;
  double gyro_y_ = 0.0;
  double est_x_ = 0.0;
  double est_y_ = 0.0;
  image_geometry::PinholeCameraModel cam_model_;
};

}  // namespace vision_pkg

RCLCPP_COMPONENTS_REGISTER_NODE(vision_pkg::DownwardVisionNode)
