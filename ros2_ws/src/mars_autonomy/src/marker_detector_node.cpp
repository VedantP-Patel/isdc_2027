// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Thin ROS 2 node wiring downward/front cameras to zero-alloc vision & track modules.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>

#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_object.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "mars_autonomy/compat.hpp"
#include "mars_autonomy/core/track_table.hpp"
#include "mars_autonomy/cv_compat.hpp"
#include "mars_autonomy/vision/marker_classifier.hpp"
#include "mars_autonomy/vision/terrain_flow_estimator.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace
{
constexpr int kWorkW = 320;
constexpr int kWorkH = 240;
constexpr int kFrontStartRowSrc = 192;
constexpr int kFrontRoiH = (480 - kFrontStartRowSrc) / 2;  // 144 rows
constexpr double kHfovRad = 1.047;

enum VisionMode : uint8_t
{
  VISION_IDLE = 0,
  VISION_SEARCH_CONE = 1,
  VISION_LOCK_CONE = 2,
  VISION_SEARCH_RING = 3,
  VISION_LOCK_HOME = 4
};
}  // namespace

class MarkerDetectorNode : public rclcpp::Node
{
public:
  MarkerDetectorNode()
  : Node("marker_detector_node"),
    flow_est_(kWorkW, kWorkH, kHfovRad)
  {
    thresh_.min_cone_r = this->declare_parameter("min_cone_r", 160);
    thresh_.min_cone_rg_diff = this->declare_parameter("min_cone_rg_diff", 60);
    thresh_.min_cone_gb_diff = this->declare_parameter("min_cone_gb_diff", 35);
    thresh_.min_ring_luma = this->declare_parameter("min_ring_luma", 180);
    thresh_.max_ring_chroma = this->declare_parameter("max_ring_chroma", 68);
    tracks_.setMinHitsConfirm(this->declare_parameter("min_hits_confirm", 3));
    enable_front_cue_ = this->declare_parameter("enable_front_cue", true);

    down_gray_.create(kWorkH, kWorkW, CV_8UC1);
    down_mask_.create(kWorkH, kWorkW, CV_8UC1);
    front_mask_.create(kFrontRoiH, kWorkW, CV_8UC1);
    morph_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

    dets_msg_.detections.reserve(16);
    marks_msg_.objects.reserve(16);
    terrain_msg_.header.frame_id = "odom";

    const auto cam_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      std::bind(&MarkerDetectorNode::odomCb, this, std::placeholders::_1));
    mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "/science/vision_mode", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) { vision_mode_ = msg->data; });
    down_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/downward/image_raw", cam_qos,
      std::bind(&MarkerDetectorNode::downwardCb, this, std::placeholders::_1));
    front_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/image_raw", cam_qos,
      std::bind(&MarkerDetectorNode::frontCb, this, std::placeholders::_1));

    dets_pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/science/detections", 10);
    marks_pub_ = this->create_publisher<drone_interfaces::msg::WorldObjects>("/science/discovered_marks", 10);
    terrain_pub_ = this->create_publisher<drone_interfaces::msg::TerrainStatus>("/terrain_status", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "MarkerDetector ready (modular zero-alloc: 320x240 integer scan + 16-pt PyrLK terrain)");
  }

private:
  using MarkerKind = mars_autonomy::vision::MarkerKind;

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    odom_x_ = msg->pose.pose.position.x;
    odom_y_ = msg->pose.pose.position.y;
    odom_z_ = std::max(0.0, msg->pose.pose.position.z);
    const auto & q = msg->pose.pose.orientation;
    mars_autonomy::quatToRpy(q.x, q.y, q.z, q.w, roll_rad_, pitch_rad_, yaw_rad_);
    v_xy_ = std::hypot(msg->twist.twist.linear.x, msg->twist.twist.linear.y);
    yaw_rate_ = std::abs(msg->twist.twist.angular.z);
    has_odom_ = true;
  }

  void publishWorldMarks(const rclcpp::Time & stamp)
  {
    marks_msg_.objects.clear();
    for (const auto & t : tracks_.slots()) {
      if (!tracks_.isConfirmed(t)) {
        continue;
      }
      drone_interfaces::msg::WorldObject obj;
      obj.track_id = t.id;
      obj.label = mars_autonomy::vision::markerLabel(static_cast<MarkerKind>(t.kind));
      obj.x_world = static_cast<float>(t.x_world);
      obj.y_world = static_cast<float>(t.y_world);
      obj.distance = static_cast<float>(std::hypot(t.x_world - odom_x_, t.y_world - odom_y_));
      obj.threat_score = static_cast<float>(t.confidence);
      obj.last_seen = stamp;
      marks_msg_.objects.push_back(obj);
    }
    marks_pub_->publish(marks_msg_);
  }

  void publishTerrainStatus(const rclcpp::Time & stamp)
  {
    const double est_agl = std::max(0.0, odom_z_ - flow_est_.terrainZ());
    terrain_msg_.header.stamp = stamp;
    terrain_msg_.agl_m = static_cast<float>(est_agl);
    terrain_msg_.terrain_z_m = static_cast<float>(flow_est_.terrainZ());
    terrain_msg_.slope_pitch_rad = static_cast<float>(pitch_rad_);
    terrain_msg_.slope_roll_rad = static_cast<float>(roll_rad_);
    terrain_msg_.under_belly_clearance_m = static_cast<float>(est_agl);
    terrain_msg_.safe_to_land = (est_agl < 8.0);
    terrain_msg_.confidence = static_cast<float>(flow_est_.confidence());
    terrain_pub_->publish(terrain_msg_);
  }

  void downwardCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!has_odom_) {
      return;
    }
    const rclcpp::Time stamp = this->now();
    const double min_dt = (vision_mode_ == VISION_IDLE) ? 0.45 : (vision_mode_ == VISION_LOCK_CONE ? 0.075 : 0.095);
    if (has_last_down_ && (stamp - last_down_proc_).seconds() < min_dt) {
      return;
    }
    last_down_proc_ = stamp;
    has_last_down_ = true;

    const auto cv_ptr = cv_bridge::toCvShare(msg);
    const cv::Mat & src = cv_ptr->image;
    if (src.rows < 480 || src.cols < 640 || src.channels() != 3) {
      return;
    }

    const bool is_rgb = (msg->encoding == "rgb8" || msg->encoding == "RGB8");
    const int r_i = is_rgb ? 0 : 2;
    const int b_i = is_rgb ? 2 : 0;

    MarkerKind target_kind = MarkerKind::Cone;
    if (vision_mode_ == VISION_SEARCH_RING) {
      target_kind = MarkerKind::DropRing;
    } else if (vision_mode_ == VISION_LOCK_HOME) {
      target_kind = MarkerKind::HomePad;
    }

    for (int y = 0; y < kWorkH; ++y) {
      const uint8_t * srow = src.ptr<uint8_t>(y * 2);
      uint8_t * grow = down_gray_.ptr<uint8_t>(y);
      uint8_t * mrow = down_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + x * 6;
        const int r = px[r_i];
        const int g = px[1];
        const int b = px[b_i];
        grow[x] = static_cast<uint8_t>((r * 77 + g * 150 + b * 29) >> 8);
        mrow[x] = (vision_mode_ != VISION_IDLE &&
                   mars_autonomy::vision::matchPixel(r, g, b, target_kind, thresh_)) ? 255 : 0;
      }
    }

    flow_est_.update(
      down_gray_, stamp.seconds(), vision_mode_ != VISION_IDLE, odom_z_, v_xy_, yaw_rate_);
    publishTerrainStatus(stamp);

    if (vision_mode_ == VISION_IDLE) {
      publishWorldMarks(stamp);
      return;
    }

    cv::morphologyEx(down_mask_, down_mask_, cv::MORPH_CLOSE, morph_kernel_);
    const int n_cc = cv::connectedComponentsWithStats(down_mask_, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);

    const double est_agl = std::max(0.45, odom_z_ - flow_est_.terrainZ());
    const double fx320 = static_cast<double>(kWorkW) / (2.0 * std::tan(kHfovRad * 0.5));
    const char * lbl_str = mars_autonomy::vision::markerLabel(target_kind);

    dets_msg_.detections.clear();
    for (int i = 1; i < n_cc; ++i) {
      const int area = cc_stats_.at<int>(i, cv::CC_STAT_AREA);
      const int bw = cc_stats_.at<int>(i, cv::CC_STAT_WIDTH);
      const int bh = cc_stats_.at<int>(i, cv::CC_STAT_HEIGHT);
      if (!mars_autonomy::vision::passesNadirMetricGate(area, bw, bh, est_agl, fx320, target_kind)) {
        continue;
      }

      const double cx_320 = cc_centroids_.at<double>(i, 0);
      const double cy_320 = cc_centroids_.at<double>(i, 1);
      double dx_e = 0.0, dy_n = 0.0;
      if (mars_autonomy::downwardPixelToWorldOffset(
            cx_320, cy_320, est_agl, yaw_rad_, kWorkW, kWorkH, kHfovRad, dx_e, dy_n))
      {
        tracks_.update(
          static_cast<uint8_t>(target_kind), odom_x_ + dx_e, odom_y_ + dy_n, 0.95, stamp.seconds());
      }

      drone_interfaces::msg::Detection d;
      d.id = i;
      d.label = lbl_str;
      d.confidence = 0.95F;
      d.x = cc_stats_.at<int>(i, cv::CC_STAT_LEFT) * 2;
      d.y = cc_stats_.at<int>(i, cv::CC_STAT_TOP) * 2;
      d.width = bw * 2;
      d.height = bh * 2;
      d.center_x = static_cast<float>(cx_320 * 2.0);
      d.center_y = static_cast<float>(cy_320 * 2.0);
      d.stamp = stamp;
      dets_msg_.detections.push_back(d);
    }

    dets_pub_->publish(dets_msg_);
    publishWorldMarks(stamp);
  }

  void frontCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!has_odom_ || !enable_front_cue_ ||
        (vision_mode_ != VISION_SEARCH_CONE && vision_mode_ != VISION_SEARCH_RING))
    {
      return;
    }
    const rclcpp::Time stamp = this->now();
    if (has_last_front_ && (stamp - last_front_proc_).seconds() < 0.19) {
      return;
    }
    last_front_proc_ = stamp;
    has_last_front_ = true;

    const auto cv_ptr = cv_bridge::toCvShare(msg);
    const cv::Mat & src = cv_ptr->image;
    if (src.rows < 480 || src.cols < 640 || src.channels() != 3) {
      return;
    }

    const bool is_rgb = (msg->encoding == "rgb8" || msg->encoding == "RGB8");
    const int r_i = is_rgb ? 0 : 2;
    const int b_i = is_rgb ? 2 : 0;
    const MarkerKind target_kind =
      (vision_mode_ == VISION_SEARCH_RING) ? MarkerKind::DropRing : MarkerKind::Cone;

    for (int y = 0; y < kFrontRoiH; ++y) {
      const uint8_t * srow = src.ptr<uint8_t>(kFrontStartRowSrc + y * 2);
      uint8_t * mrow = front_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + x * 6;
        mrow[x] = mars_autonomy::vision::matchPixel(
                    px[r_i], px[1], px[b_i], target_kind, thresh_) ? 255 : 0;
      }
    }

    const int n_cc = cv::connectedComponentsWithStats(front_mask_, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);
    const double est_agl = std::max(0.60, odom_z_ - flow_est_.terrainZ());
    const int min_roi_row_240 = kFrontStartRowSrc / 2;

    for (int i = 1; i < n_cc; ++i) {
      const int area = cc_stats_.at<int>(i, cv::CC_STAT_AREA);
      const int bw = cc_stats_.at<int>(i, cv::CC_STAT_WIDTH);
      const int bh = cc_stats_.at<int>(i, cv::CC_STAT_HEIGHT);
      if (area < 6 || area > 2200 || bw > 70 || bh > 70) {
        continue;
      }
      const double u_320 = cc_centroids_.at<double>(i, 0);
      const double v_240 = static_cast<double>(min_roi_row_240) + cc_centroids_.at<double>(i, 1);
      double dx_e = 0.0, dy_n = 0.0;
      if (mars_autonomy::frontPixelToWorldFloor(
            u_320, v_240, est_agl, pitch_rad_, yaw_rad_,
            kWorkW, kWorkH, kHfovRad, 15.0, dx_e, dy_n))
      {
        tracks_.update(
          static_cast<uint8_t>(target_kind), odom_x_ + dx_e, odom_y_ + dy_n, 0.65, stamp.seconds());
      }
    }
    publishWorldMarks(stamp);
  }

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr down_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr front_sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr dets_pub_;
  rclcpp::Publisher<drone_interfaces::msg::WorldObjects>::SharedPtr marks_pub_;
  rclcpp::Publisher<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_pub_;

  cv::Mat down_gray_;
  cv::Mat down_mask_;
  cv::Mat front_mask_;
  cv::Mat morph_kernel_;
  cv::Mat cc_labels_;
  cv::Mat cc_stats_;
  cv::Mat cc_centroids_;

  mars_autonomy::vision::ClassifierThresholds thresh_{};
  mars_autonomy::vision::TerrainFlowEstimator flow_est_;
  mars_autonomy::core::WorldTrackTable<16> tracks_{3};

  drone_interfaces::msg::Detections dets_msg_{};
  drone_interfaces::msg::WorldObjects marks_msg_{};
  drone_interfaces::msg::TerrainStatus terrain_msg_{};

  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_z_ = 0.0;
  double roll_rad_ = 0.0;
  double pitch_rad_ = 0.0;
  double yaw_rad_ = 0.0;
  double v_xy_ = 0.0;
  double yaw_rate_ = 0.0;
  bool has_odom_ = false;
  bool has_last_down_ = false;
  bool has_last_front_ = false;
  bool enable_front_cue_ = true;
  uint8_t vision_mode_ = VISION_SEARCH_CONE;
  rclcpp::Time last_down_proc_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_front_proc_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarkerDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
