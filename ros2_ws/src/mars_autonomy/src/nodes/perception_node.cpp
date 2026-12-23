// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Thin ROS 2 perception node wiring downward/front cameras to marker, terrain AGL, and TTC modules.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/flow_status.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_object.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/marker_tracker.hpp"
#include "mars_autonomy/core/math_projection.hpp"
#include "mars_autonomy/vision/cv_compat.hpp"
#include "mars_autonomy/vision/marker_classifier.hpp"
#include "mars_autonomy/vision/obstacle_flow_ttc.hpp"
#include "mars_autonomy/vision/terrain_flow_agl.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgcodecs.hpp"
#include "opencv2/imgproc.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/range.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace
{
constexpr int kWorkW = 320;
constexpr int kWorkH = 240;
constexpr int kFrontStartRowSrc = 192;
constexpr int kFrontRoiH = (480 - kFrontStartRowSrc) / 2;  // 144 rows
constexpr int kFrontBandStartSrc = 120;
constexpr int kFrontBandH = 120;  // Center horizon band for front TTC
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

class PerceptionNode : public rclcpp::Node
{
public:
  PerceptionNode()
  : Node("perception_node"),
    terrain_est_(kWorkW, kWorkH, kHfovRad),
    ttc_est_(kWorkW, kFrontBandH, 2.2)
  {
    thresh_.min_cone_r = this->declare_parameter("min_cone_r", 160);
    thresh_.min_cone_rg_diff = this->declare_parameter("min_cone_rg_diff", 60);
    thresh_.min_cone_gb_diff = this->declare_parameter("min_cone_gb_diff", 35);
    thresh_.min_ring_luma = this->declare_parameter("min_ring_luma", 180);
    thresh_.max_ring_chroma = this->declare_parameter("max_ring_chroma", 68);
    tracks_.setMinHitsConfirm(this->declare_parameter("min_hits_confirm", 3));
    enable_front_cue_ = this->declare_parameter("enable_front_cue", true);
    evidence_dir_ = this->declare_parameter("evidence_dir", std::string(""));

    down_gray_.create(kWorkH, kWorkW, CV_8UC1);
    down_mask_.create(kWorkH, kWorkW, CV_8UC1);
    down_ring_mask_.create(kWorkH, kWorkW, CV_8UC1);
    front_mask_.create(kFrontRoiH, kWorkW, CV_8UC1);
    front_band_gray_.create(kFrontBandH, kWorkW, CV_8UC1);
    morph_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

    dets_msg_.detections.reserve(16);
    marks_msg_.objects.reserve(16);
    terrain_msg_.header.frame_id = "odom";

    const auto cam_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      std::bind(&PerceptionNode::odomCb, this, std::placeholders::_1));
    mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "/science/vision_mode", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) { vision_mode_ = msg->data; });
    still_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/science/capture_still", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) {
        if (msg->data) {
          pending_still_ = true;
        }
      });
    down_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/downward/image_raw", cam_qos,
      std::bind(&PerceptionNode::downwardCb, this, std::placeholders::_1));
    front_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/image_raw", cam_qos,
      std::bind(&PerceptionNode::frontCb, this, std::placeholders::_1));
    range_sub_ = this->create_subscription<sensor_msgs::msg::Range>(
      "/mavros/distance_sensor/rangefinder_pub",
      rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      [this](const sensor_msgs::msg::Range::SharedPtr msg) {
        if (std::isfinite(msg->range) && msg->range >= std::max(0.08F, msg->min_range) &&
            msg->range <= std::min(30.0F, msg->max_range > 0.5F ? msg->max_range : 30.0F))
        {
          range_agl_m_ = static_cast<double>(msg->range);
          last_range_rx_ = this->now();
          has_range_ = true;
        }
      });

    dets_pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/science/detections", 10);
    marks_pub_ = this->create_publisher<drone_interfaces::msg::WorldObjects>("/science/discovered_marks", 10);
    terrain_pub_ = this->create_publisher<drone_interfaces::msg::TerrainStatus>("/terrain_status", 10);
    flow_pub_ = this->create_publisher<drone_interfaces::msg::FlowStatus>("/science/flow_status", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "PerceptionNode ready (non-zero home_z, signed valley PyrLK, front 3-sector TTC)");
  }

private:
  using MarkerKind = mars_autonomy::vision::MarkerKind;

  void odomCb(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    const double nx = msg->pose.pose.position.x;
    const double ny = msg->pose.pose.position.y;
    const double t_sec = this->now().seconds();
    if (has_odom_) {
      const double dt = t_sec - prev_odom_sec_;
      if (dt > 0.005 && dt < 0.25) {
        vx_world_ = vx_world_ * 0.5 + ((nx - odom_x_) / dt) * 0.5;
        vy_world_ = vy_world_ * 0.5 + ((ny - odom_y_) / dt) * 0.5;
      }
    }
    prev_odom_sec_ = t_sec;
    odom_x_ = nx;
    odom_y_ = ny;
    odom_z_ = msg->pose.pose.position.z;
    if (!home_datum_.settled() && std::abs(msg->twist.twist.linear.z) < 0.15) {
      home_datum_.update(odom_z_);
    }
    const auto & q = msg->pose.pose.orientation;
    mars_autonomy::core::quatToRpy(q.x, q.y, q.z, q.w, roll_rad_, pitch_rad_, yaw_rad_);
    v_xy_ = std::hypot(vx_world_, vy_world_);
    v_fwd_ = vx_world_ * std::cos(yaw_rad_) + vy_world_ * std::sin(yaw_rad_);
    yaw_rate_ = std::abs(msg->twist.twist.angular.z);
    has_odom_ = true;
  }

  void publishWorldMarks(const rclcpp::Time & stamp)
  {
    tracks_.pruneExpired(stamp.seconds(), 6.0);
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
    const double rel_z = home_datum_.relZ(odom_z_);
    const bool range_fresh = has_range_ && ((stamp - last_range_rx_).seconds() < 1.0);
    double terrain_z = terrain_est_.terrainZ();
    double conf = terrain_est_.confidence();
    if (range_fresh) {
      const double tilt_cos = std::max(0.35, std::cos(roll_rad_) * std::cos(pitch_rad_));
      const double lidar_agl = std::max(0.1, range_agl_m_ * tilt_cos);
      const double lidar_terrain_z = rel_z - lidar_agl;
      // Prefer physical rangefinder during low-speed hover or blend gently with PyrLK
      terrain_z = (v_xy_ < 0.45) ? lidar_terrain_z : (0.5 * lidar_terrain_z + 0.5 * terrain_z);
      conf = std::max(conf, 0.90);
    }
    const double est_agl = std::max(0.0, rel_z - terrain_z);
    terrain_msg_.header.stamp = stamp;
    terrain_msg_.agl_m = static_cast<float>(est_agl);
    terrain_msg_.terrain_z_m = static_cast<float>(terrain_z);
    terrain_msg_.slope_pitch_rad = static_cast<float>(pitch_rad_);
    terrain_msg_.slope_roll_rad = static_cast<float>(roll_rad_);
    terrain_msg_.under_belly_clearance_m = static_cast<float>(est_agl);
    terrain_msg_.safe_to_land = (est_agl < 8.0);
    terrain_msg_.confidence = static_cast<float>(conf);
    terrain_pub_->publish(terrain_msg_);
  }

  void downwardCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!has_odom_ || !home_datum_.locked()) {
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

    const bool search_dual = (vision_mode_ == VISION_SEARCH_CONE);
    MarkerKind target_kind = MarkerKind::Cone;
    if (vision_mode_ == VISION_SEARCH_RING) {
      target_kind = MarkerKind::DropRing;
    } else if (vision_mode_ == VISION_LOCK_HOME) {
      target_kind = MarkerKind::HomePad;
    }

    if (pending_still_ && !evidence_dir_.empty()) {
      pending_still_ = false;
      std::error_code ec;
      std::filesystem::create_directories(evidence_dir_, ec);
      cv::Mat bgr;
      if (is_rgb) {
        cv::cvtColor(src, bgr, cv::COLOR_RGB2BGR);
      } else {
        bgr = src;
      }
      const std::string path =
        evidence_dir_ + "/still_" + std::to_string(++still_seq_) + ".jpg";
      cv::imwrite(path, bgr);
    }

    const int src_w = src.cols;
    const int src_h = src.rows;
    const int step_x = std::max(1, src_w / kWorkW);
    const int step_y = std::max(1, src_h / kWorkH);
    const int px_stride = step_x * 3;
    for (int y = 0; y < kWorkH; ++y) {
      const int sy = std::min(src_h - 1, (y * src_h) / kWorkH);
      const uint8_t * srow = src.ptr<uint8_t>(sy);
      uint8_t * grow = down_gray_.ptr<uint8_t>(y);
      uint8_t * mrow = down_mask_.ptr<uint8_t>(y);
      uint8_t * rrow = down_ring_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + std::min(src_w - 1, (x * src_w) / kWorkW) * 3;
        (void)px_stride;
        const int r = px[r_i];
        const int g = px[1];
        const int b = px[b_i];
        grow[x] = static_cast<uint8_t>((r * 77 + g * 150 + b * 29) >> 8);
        mrow[x] = (vision_mode_ != VISION_IDLE &&
                   mars_autonomy::vision::matchPixel(r, g, b, target_kind, thresh_)) ? 255 : 0;
        rrow[x] = (search_dual &&
                   mars_autonomy::vision::matchPixel(r, g, b, MarkerKind::DropRing, thresh_)) ? 255 : 0;
      }
    }

    terrain_est_.update(
      down_gray_, stamp.seconds(), vision_mode_ != VISION_IDLE,
      home_datum_.homeZ(), odom_z_, v_xy_, yaw_rate_);
    publishTerrainStatus(stamp);

    if (vision_mode_ == VISION_IDLE) {
      publishWorldMarks(stamp);
      return;
    }

    const double est_agl = (has_range_ && (stamp - last_range_rx_).seconds() < 1.0)
      ? std::max(0.25, range_agl_m_)
      : std::max(0.45, home_datum_.relZ(odom_z_) - terrain_est_.terrainZ());
    const double fx320 = static_cast<double>(kWorkW) / (2.0 * std::tan(kHfovRad * 0.5));
    dets_msg_.detections.clear();
    extractDownComponents(down_mask_, target_kind, est_agl, fx320, src_w, src_h, stamp, true);
    if (search_dual) {
      extractDownComponents(down_ring_mask_, MarkerKind::DropRing, est_agl, fx320, src_w, src_h, stamp, false);
    }

    dets_pub_->publish(dets_msg_);
    publishWorldMarks(stamp);
  }

  void extractDownComponents(
    cv::Mat & mask, MarkerKind kind, double est_agl, double fx320,
    int src_w, int src_h, const rclcpp::Time & stamp, bool append_dets)
  {
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, morph_kernel_);
    const int n_cc = cv::connectedComponentsWithStats(mask, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);
    const char * lbl_str = mars_autonomy::vision::markerLabel(kind);

    for (int i = 1; i < n_cc; ++i) {
      const int area = cc_stats_.at<int>(i, cv::CC_STAT_AREA);
      const int bw = cc_stats_.at<int>(i, cv::CC_STAT_WIDTH);
      const int bh = cc_stats_.at<int>(i, cv::CC_STAT_HEIGHT);
      if (!mars_autonomy::vision::passesNadirMetricGate(area, bw, bh, est_agl, fx320, kind)) {
        continue;
      }

      const double cx_320 = cc_centroids_.at<double>(i, 0);
      const double cy_320 = cc_centroids_.at<double>(i, 1);
      double dx_e = 0.0, dy_n = 0.0;
      if (mars_autonomy::core::downwardPixelToWorldOffset(
            cx_320, cy_320, est_agl, yaw_rad_, kWorkW, kWorkH, kHfovRad,
            dx_e, dy_n, roll_rad_, pitch_rad_))
      {
        tracks_.update(
          static_cast<uint8_t>(kind), odom_x_ + dx_e, odom_y_ + dy_n, 0.95, stamp.seconds());
      }

      if (append_dets) {
        drone_interfaces::msg::Detection d;
        d.id = i;
        d.label = lbl_str;
        d.confidence = 0.95F;
        d.x = (cc_stats_.at<int>(i, cv::CC_STAT_LEFT) * src_w) / kWorkW;
        d.y = (cc_stats_.at<int>(i, cv::CC_STAT_TOP) * src_h) / kWorkH;
        d.width = (bw * src_w) / kWorkW;
        d.height = (bh * src_h) / kWorkH;
        d.center_x = static_cast<float>((cx_320 * src_w) / static_cast<double>(kWorkW));
        d.center_y = static_cast<float>((cy_320 * src_h) / static_cast<double>(kWorkH));
        d.stamp = stamp;
        dets_msg_.detections.push_back(d);
      }
    }
  }

  void frontCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!has_odom_ || !home_datum_.locked() || !enable_front_cue_ ||
        (vision_mode_ != VISION_SEARCH_CONE && vision_mode_ != VISION_SEARCH_RING))
    {
      return;
    }
    const rclcpp::Time stamp = this->now();
    if (has_last_front_ && (stamp - last_front_proc_).seconds() < 0.16) {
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

    const int fsrc_w = src.cols;
    const int fsrc_h = src.rows;
    // 1. Center horizon band grayscale for 3-sector TTC obstacle looming
    for (int y = 0; y < kFrontBandH; ++y) {
      const int sy = std::min(fsrc_h - 1, ((kFrontBandStartSrc + y * 2) * fsrc_h) / 480);
      const uint8_t * srow = src.ptr<uint8_t>(sy);
      uint8_t * grow = front_band_gray_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + std::min(fsrc_w - 1, (x * fsrc_w) / kWorkW) * 3;
        grow[x] = static_cast<uint8_t>((px[r_i] * 77 + px[1] * 150 + px[b_i] * 29) >> 8);
      }
    }
    const auto flow_out = ttc_est_.update(
      front_band_gray_, stamp.seconds(), v_fwd_ >= 0.40, std::max(0.0, v_fwd_));
    flow_msg_.left_ttc = static_cast<float>(flow_out.left_ttc);
    flow_msg_.center_ttc = static_cast<float>(flow_out.center_ttc);
    flow_msg_.right_ttc = static_cast<float>(flow_out.right_ttc);
    flow_msg_.steer_bias = static_cast<float>(flow_out.steer_bias);
    flow_msg_.center_distance_est = static_cast<float>(flow_out.center_distance_est);
    flow_msg_.obstacle_looming = flow_out.obstacle_looming;
    flow_msg_.texture_dropout = flow_out.texture_dropout;
    flow_msg_.stamp = stamp;
    flow_pub_->publish(flow_msg_);

    // 2. Lower-half ROI scan for forward cone / drop-ring acquisition
    const MarkerKind target_kind =
      (vision_mode_ == VISION_SEARCH_RING) ? MarkerKind::DropRing : MarkerKind::Cone;
    for (int y = 0; y < kFrontRoiH; ++y) {
      const int sy = std::min(fsrc_h - 1, ((kFrontStartRowSrc + y * 2) * fsrc_h) / 480);
      const uint8_t * srow = src.ptr<uint8_t>(sy);
      uint8_t * mrow = front_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + std::min(fsrc_w - 1, (x * fsrc_w) / kWorkW) * 3;
        mrow[x] = mars_autonomy::vision::matchPixel(
                    px[r_i], px[1], px[b_i], target_kind, thresh_) ? 255 : 0;
      }
    }

    const int n_cc = cv::connectedComponentsWithStats(front_mask_, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);
    const double est_agl = std::max(0.60, home_datum_.relZ(odom_z_) - terrain_est_.terrainZ());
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
      if (mars_autonomy::core::frontPixelToWorldFloor(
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
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr still_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr down_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr front_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr range_sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr dets_pub_;
  rclcpp::Publisher<drone_interfaces::msg::WorldObjects>::SharedPtr marks_pub_;
  rclcpp::Publisher<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_pub_;
  rclcpp::Publisher<drone_interfaces::msg::FlowStatus>::SharedPtr flow_pub_;

  cv::Mat down_gray_;
  cv::Mat down_mask_;
  cv::Mat down_ring_mask_;
  cv::Mat front_mask_;
  cv::Mat front_band_gray_;
  cv::Mat morph_kernel_;
  cv::Mat cc_labels_;
  cv::Mat cc_stats_;
  cv::Mat cc_centroids_;

  mars_autonomy::core::HomeDatumEstimator home_datum_{8};
  mars_autonomy::vision::ClassifierThresholds thresh_{};
  mars_autonomy::vision::TerrainFlowEstimator terrain_est_;
  mars_autonomy::vision::ObstacleFlowTtcEstimator ttc_est_;
  mars_autonomy::core::WorldTrackTable<16> tracks_{3};

  drone_interfaces::msg::Detections dets_msg_{};
  drone_interfaces::msg::WorldObjects marks_msg_{};
  drone_interfaces::msg::TerrainStatus terrain_msg_{};
  drone_interfaces::msg::FlowStatus flow_msg_{};

  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_z_ = 0.0;
  double vx_world_ = 0.0;
  double vy_world_ = 0.0;
  double prev_odom_sec_ = 0.0;
  double roll_rad_ = 0.0;
  double pitch_rad_ = 0.0;
  double yaw_rad_ = 0.0;
  double v_xy_ = 0.0;
  double v_fwd_ = 0.0;
  double yaw_rate_ = 0.0;
  double range_agl_m_ = 0.0;
  bool has_range_ = false;
  rclcpp::Time last_range_rx_{0, 0, RCL_ROS_TIME};
  bool has_odom_ = false;
  bool has_last_down_ = false;
  bool has_last_front_ = false;
  bool enable_front_cue_ = true;
  bool pending_still_ = false;
  uint32_t still_seq_ = 0;
  std::string evidence_dir_{};
  uint8_t vision_mode_ = VISION_SEARCH_CONE;
  rclcpp::Time last_down_proc_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_front_proc_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionNode>());
  rclcpp::shutdown();
  return 0;
}
