// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Power-optimized Zero-Allocation Dual-Camera Marker & Optical-Flow Terrain Node.
// Designed for Raspberry Pi 4B / Pi 5 (Ubuntu 22/24/26 portable via cv_compat.hpp).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "drone_interfaces/msg/world_object.hpp"
#include "drone_interfaces/msg/world_objects.hpp"
#include "mars_autonomy/compat.hpp"
#include "mars_autonomy/cv_compat.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace
{
constexpr int kWorkW = 320;
constexpr int kWorkH = 240;
constexpr int kFrontStartRowSrc = 192;  // Crop top 40% sky on 640x480 front camera
constexpr int kFrontRoiH = (480 - kFrontStartRowSrc) / 2;  // 144 rows
constexpr double kHfovRad = 1.047;      // 60 deg from isdc_drone/model.sdf
constexpr int kMaxTracks = 16;
constexpr int kFlowGridN = 16;          // 4x4 grid

enum VisionMode : uint8_t
{
  VISION_IDLE = 0,
  VISION_SEARCH_CONE = 1,
  VISION_LOCK_CONE = 2,
  VISION_SEARCH_RING = 3,
  VISION_LOCK_HOME = 4
};

struct TrackSlot
{
  bool active = false;
  int32_t id = 0;
  uint8_t kind = 0;  // 1=cone, 2=drop_ring, 3=home_pad
  double x_world = 0.0;
  double y_world = 0.0;
  double confidence = 0.0;
  int hits = 0;
  rclcpp::Time last_seen{0, 0, RCL_ROS_TIME};
};

inline double medianSorted(std::vector<double> & vals)
{
  if (vals.empty()) {
    return 0.0;
  }
  const size_t mid = vals.size() / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  return vals[mid];
}
}  // namespace

class MarkerDetectorNode : public rclcpp::Node
{
public:
  MarkerDetectorNode() : Node("marker_detector_node")
  {
    min_cone_r_ = this->declare_parameter("min_cone_r", 160);
    min_cone_rg_ = this->declare_parameter("min_cone_rg_diff", 60);
    min_cone_gb_ = this->declare_parameter("min_cone_gb_diff", 35);
    min_hits_confirm_ = this->declare_parameter("min_hits_confirm", 3);
    enable_front_cue_ = this->declare_parameter("enable_front_cue", true);

    // Pre-allocate all OpenCV buffers once (zero dynamic allocs in frame callbacks)
    down_gray_.create(kWorkH, kWorkW, CV_8UC1);
    prev_gray_.create(kWorkH, kWorkW, CV_8UC1);
    down_mask_.create(kWorkH, kWorkW, CV_8UC1);
    front_mask_.create(kFrontRoiH, kWorkW, CV_8UC1);
    morph_kernel_ = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(3, 3));

    // Fixed 4x4 sparse grid centered in downward 320x240 frame for symmetric yaw rejection
    flow_pts_prev_.reserve(kFlowGridN);
    flow_pts_curr_.reserve(kFlowGridN);
    flow_du_.reserve(kFlowGridN);
    flow_dv_.reserve(kFlowGridN);
    for (int gy = 0; gy < 4; ++gy) {
      for (int gx = 0; gx < 4; ++gx) {
        flow_pts_prev_.emplace_back(
          static_cast<float>(96 + gx * 42),
          static_cast<float>(72 + gy * 32));
      }
    }

    dets_msg_.detections.reserve(16);
    marks_msg_.objects.reserve(kMaxTracks);
    terrain_msg_.header.frame_id = "odom";

    const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(1)).best_effort();
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
      std::bind(&MarkerDetectorNode::odomCb, this, std::placeholders::_1));
    mode_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
      "/science/vision_mode", 10,
      [this](const std_msgs::msg::UInt8::SharedPtr msg) { vision_mode_ = msg->data; });

    down_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/downward/image_raw", sensor_qos,
      std::bind(&MarkerDetectorNode::downwardCb, this, std::placeholders::_1));
    front_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/camera/front/image_raw", sensor_qos,
      std::bind(&MarkerDetectorNode::frontCb, this, std::placeholders::_1));

    dets_pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/science/detections", 10);
    marks_pub_ = this->create_publisher<drone_interfaces::msg::WorldObjects>("/science/discovered_marks", 10);
    terrain_pub_ = this->create_publisher<drone_interfaces::msg::TerrainStatus>("/terrain_status", 10);

    RCLCPP_INFO(
      this->get_logger(),
      "MarkerDetector ready (Pi 4B/5 power-gated: 320x240 integer scan + 16-pt PyrLK terrain AGL)");
  }

private:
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

  inline bool matchClassifier(int r, int g, int b, uint8_t target_kind) const
  {
    if (target_kind == 1) {
      // Bright orange field cone: strong red, high R-G & G-B excess, minimal blue (< R/4)
      return r >= min_cone_r_ && (r - g) >= min_cone_rg_ && (g - b) >= min_cone_gb_ && b <= (r >> 2);
    }
    if (target_kind == 2) {
      // White 30 cm deployment ring under warm Martian sunlight: bright, low-to-moderate chroma
      const int mn = std::min(r, std::min(g, b));
      const int mx = std::max(r, std::max(g, b));
      return mn >= 180 && (mx - mn) <= 68;
    }
    // Yellow H Home pad
    return r >= 170 && g >= 150 && std::abs(r - g) <= 55 && b <= (r >> 2);
  }

  void updateTrack(uint8_t kind, double wx, double wy, double conf, const rclcpp::Time & stamp)
  {
    const double merge_r = (conf > 0.85) ? 1.4 : 2.4;
    int empty_idx = -1;
    int best_idx = -1;
    double best_d = 1e9;
    for (int i = 0; i < kMaxTracks; ++i) {
      if (!tracks_[i].active) {
        if (empty_idx < 0) {
          empty_idx = i;
        }
        continue;
      }
      if (tracks_[i].kind != kind) {
        continue;
      }
      const double d = std::hypot(tracks_[i].x_world - wx, tracks_[i].y_world - wy);
      if (d < merge_r && d < best_d) {
        best_d = d;
        best_idx = i;
      }
    }
    if (best_idx >= 0) {
      TrackSlot & t = tracks_[best_idx];
      const double alpha = (conf > t.confidence) ? 0.55 : 0.20;
      t.x_world = t.x_world * (1.0 - alpha) + wx * alpha;
      t.y_world = t.y_world * (1.0 - alpha) + wy * alpha;
      t.confidence = std::max(t.confidence, conf);
      t.hits = std::min(100, t.hits + 1);
      t.last_seen = stamp;
      return;
    }
    if (empty_idx < 0) {
      // Overwrite oldest unconfirmed track or oldest overall
      empty_idx = 0;
      for (int i = 1; i < kMaxTracks; ++i) {
        if (tracks_[i].last_seen < tracks_[empty_idx].last_seen) {
          empty_idx = i;
        }
      }
    }
    TrackSlot & slot = tracks_[empty_idx];
    slot.active = true;
    slot.id = next_track_id_++;
    slot.kind = kind;
    slot.x_world = wx;
    slot.y_world = wy;
    slot.confidence = conf;
    slot.hits = (conf > 0.85) ? min_hits_confirm_ : 1;
    slot.last_seen = stamp;
  }

  void publishWorldMarks(const rclcpp::Time & stamp)
  {
    marks_msg_.objects.clear();
    for (const auto & t : tracks_) {
      if (!t.active || t.hits < min_hits_confirm_) {
        continue;
      }
      drone_interfaces::msg::WorldObject obj;
      obj.track_id = t.id;
      obj.label = (t.kind == 1) ? "cone" : (t.kind == 2 ? "drop_ring" : "home_pad");
      obj.x_world = static_cast<float>(t.x_world);
      obj.y_world = static_cast<float>(t.y_world);
      obj.distance = static_cast<float>(std::hypot(t.x_world - odom_x_, t.y_world - odom_y_));
      obj.velocity_x = 0.0F;
      obj.velocity_y = 0.0F;
      obj.threat_score = static_cast<float>(t.confidence);
      obj.last_seen = stamp;
      marks_msg_.objects.push_back(obj);
    }
    marks_pub_->publish(marks_msg_);
  }

  void estimateTerrainFlow(const rclcpp::Time & stamp)
  {
    const double fx320 = static_cast<double>(kWorkW) / (2.0 * std::tan(kHfovRad * 0.5));
    if (has_prev_gray_ && vision_mode_ != VISION_IDLE && odom_z_ > 0.8 && v_xy_ >= 0.40 && yaw_rate_ < 0.35) {
      const double dt = (stamp - prev_down_stamp_).seconds();
      if (dt > 0.03 && dt < 0.35) {
        cv::buildOpticalFlowPyramid(down_gray_, pyr_curr_, cv::Size(15, 15), 2, false);
        cv::calcOpticalFlowPyrLK(
          pyr_prev_, pyr_curr_, flow_pts_prev_, flow_pts_curr_,
          flow_status_, flow_err_, cv::Size(15, 15), 2);
        flow_du_.clear();
        flow_dv_.clear();
        for (int i = 0; i < kFlowGridN; ++i) {
          if (flow_status_[i] && flow_err_[i] < 16.0F) {
            flow_du_.push_back(flow_pts_curr_[i].x - flow_pts_prev_[i].x);
            flow_dv_.push_back(flow_pts_curr_[i].y - flow_pts_prev_[i].y);
          }
        }
        if (flow_du_.size() >= 6) {
          const double med_du = medianSorted(flow_du_);
          const double med_dv = medianSorted(flow_dv_);
          const double med_px = std::hypot(med_du, med_dv);
          if (med_px > 0.8 && med_px < 45.0) {
            const double h_flow = (fx320 * v_xy_ * dt) / med_px;
            if (h_flow > 0.45 && h_flow < 10.0) {
              const double z_meas = std::clamp(odom_z_ - h_flow, 0.0, std::max(0.0, odom_z_ - 0.35));
              terrain_z_m_ = terrain_z_m_ * 0.72 + z_meas * 0.28;
              terrain_conf_ = std::min(1.0, terrain_conf_ * 0.7 + 0.3 * (static_cast<double>(flow_du_.size()) / 12.0));
            }
          }
        } else {
          terrain_conf_ *= 0.90;
        }
        std::swap(pyr_prev_, pyr_curr_);
      } else {
        cv::buildOpticalFlowPyramid(down_gray_, pyr_prev_, cv::Size(15, 15), 2, false);
      }
    } else if (!has_prev_gray_ || vision_mode_ == VISION_IDLE) {
      cv::buildOpticalFlowPyramid(down_gray_, pyr_prev_, cv::Size(15, 15), 2, false);
      terrain_conf_ *= 0.98;
    } else {
      cv::buildOpticalFlowPyramid(down_gray_, pyr_prev_, cv::Size(15, 15), 2, false);
    }

    std::swap(prev_gray_, down_gray_);
    has_prev_gray_ = true;

    const double est_agl = std::max(0.0, odom_z_ - terrain_z_m_);
    terrain_msg_.header.stamp = stamp;
    terrain_msg_.agl_m = static_cast<float>(est_agl);
    terrain_msg_.terrain_z_m = static_cast<float>(terrain_z_m_);
    terrain_msg_.slope_pitch_rad = static_cast<float>(pitch_rad_);
    terrain_msg_.slope_roll_rad = static_cast<float>(roll_rad_);
    terrain_msg_.under_belly_clearance_m = static_cast<float>(est_agl);
    terrain_msg_.safe_to_land = (est_agl < 8.0);
    terrain_msg_.confidence = static_cast<float>(terrain_conf_);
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
    const int g_i = 1;
    const int b_i = is_rgb ? 2 : 0;

    uint8_t target_kind = 1;
    if (vision_mode_ == VISION_SEARCH_RING) {
      target_kind = 2;
    } else if (vision_mode_ == VISION_LOCK_HOME) {
      target_kind = 3;
    }

    // Single cache-friendly 2x2 strided pass: builds gray320 AND target binary mask
    for (int y = 0; y < kWorkH; ++y) {
      const uint8_t * srow = src.ptr<uint8_t>(y * 2);
      uint8_t * grow = down_gray_.ptr<uint8_t>(y);
      uint8_t * mrow = down_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + x * 6;
        const int r = px[r_i];
        const int g = px[g_i];
        const int b = px[b_i];
        grow[x] = static_cast<uint8_t>((r * 77 + g * 150 + b * 29) >> 8);
        mrow[x] = (vision_mode_ != VISION_IDLE && matchClassifier(r, g, b, target_kind)) ? 255 : 0;
      }
    }

    estimateTerrainFlow(stamp);
    prev_down_stamp_ = stamp;

    if (vision_mode_ == VISION_IDLE) {
      publishWorldMarks(stamp);
      return;
    }

    cv::morphologyEx(down_mask_, down_mask_, cv::MORPH_CLOSE, morph_kernel_);
    const int n_cc = cv::connectedComponentsWithStats(down_mask_, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);

    const double est_agl = std::max(0.45, odom_z_ - terrain_z_m_);
    const double fx320 = static_cast<double>(kWorkW) / (2.0 * std::tan(kHfovRad * 0.5));
    const double min_size_m = (target_kind == 1) ? 0.10 : (target_kind == 2 ? 0.30 : 0.25);
    const double max_size_m = (target_kind == 1) ? 0.78 : (target_kind == 2 ? 1.00 : 1.45);
    const char * lbl_str = (target_kind == 1) ? "cone" : (target_kind == 2 ? "drop_ring" : "home_pad");

    dets_msg_.detections.clear();
    for (int i = 1; i < n_cc; ++i) {
      const int area = cc_stats_.at<int>(i, cv::CC_STAT_AREA);
      const int bw = cc_stats_.at<int>(i, cv::CC_STAT_WIDTH);
      const int bh = cc_stats_.at<int>(i, cv::CC_STAT_HEIGHT);
      if (area < 9 || bw <= 1 || bh <= 1) {
        continue;
      }
      const double aspect = static_cast<double>(bw) / static_cast<double>(bh);
      if (aspect < 0.35 || aspect > 2.8) {
        continue;
      }
      const double size_m = static_cast<double>(std::max(bw, bh)) * (est_agl / fx320);
      if (size_m < min_size_m || size_m > max_size_m) {
        continue;
      }

      const double cx_320 = cc_centroids_.at<double>(i, 0);
      const double cy_320 = cc_centroids_.at<double>(i, 1);
      double dx_e = 0.0, dy_n = 0.0;
      if (mars_autonomy::downwardPixelToWorldOffset(
            cx_320, cy_320, est_agl, yaw_rad_, kWorkW, kWorkH, kHfovRad, dx_e, dy_n))
      {
        updateTrack(target_kind, odom_x_ + dx_e, odom_y_ + dy_n, 0.95, stamp);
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
    // Power gate: pause front camera except when searching for cones or drop ring
    if (!has_odom_ || !enable_front_cue_ ||
        (vision_mode_ != VISION_SEARCH_CONE && vision_mode_ != VISION_SEARCH_RING))
    {
      return;
    }
    const rclcpp::Time stamp = this->now();
    if (has_last_front_ && (stamp - last_front_proc_).seconds() < 0.19) {
      return;  // Cap at ~5 Hz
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
    const int g_i = 1;
    const int b_i = is_rgb ? 2 : 0;
    const uint8_t target_kind = (vision_mode_ == VISION_SEARCH_RING) ? 2 : 1;

    // Sky-cropped lower-half ROI scan only (320x144 = 46k px vs 307k px)
    for (int y = 0; y < kFrontRoiH; ++y) {
      const uint8_t * srow = src.ptr<uint8_t>(kFrontStartRowSrc + y * 2);
      uint8_t * mrow = front_mask_.ptr<uint8_t>(y);
      for (int x = 0; x < kWorkW; ++x) {
        const uint8_t * px = srow + x * 6;
        mrow[x] = matchClassifier(px[r_i], px[g_i], px[b_i], target_kind) ? 255 : 0;
      }
    }

    const int n_cc = cv::connectedComponentsWithStats(front_mask_, cc_labels_, cc_stats_, cc_centroids_, 8, CV_32S);
    const double est_agl = std::max(0.60, odom_z_ - terrain_z_m_);
    const int min_roi_row_240 = kFrontStartRowSrc / 2;

    for (int i = 1; i < n_cc; ++i) {
      const int area = cc_stats_.at<int>(i, cv::CC_STAT_AREA);
      const int bw = cc_stats_.at<int>(i, cv::CC_STAT_WIDTH);
      const int bh = cc_stats_.at<int>(i, cv::CC_STAT_HEIGHT);
      // Reject wide soil smears and tiny speckles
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
        updateTrack(target_kind, odom_x_ + dx_e, odom_y_ + dy_n, 0.65, stamp);
      }
    }
    publishWorldMarks(stamp);
  }

  // ROS handles
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr mode_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr down_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr front_sub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr dets_pub_;
  rclcpp::Publisher<drone_interfaces::msg::WorldObjects>::SharedPtr marks_pub_;
  rclcpp::Publisher<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_pub_;

  // Reusable OpenCV & message buffers
  cv::Mat down_gray_;
  cv::Mat prev_gray_;
  cv::Mat down_mask_;
  cv::Mat front_mask_;
  cv::Mat morph_kernel_;
  cv::Mat cc_labels_;
  cv::Mat cc_stats_;
  cv::Mat cc_centroids_;
  std::vector<cv::Mat> pyr_prev_;
  std::vector<cv::Mat> pyr_curr_;
  std::vector<cv::Point2f> flow_pts_prev_;
  std::vector<cv::Point2f> flow_pts_curr_;
  std::vector<uint8_t> flow_status_;
  std::vector<float> flow_err_;
  std::vector<double> flow_du_;
  std::vector<double> flow_dv_;

  drone_interfaces::msg::Detections dets_msg_{};
  drone_interfaces::msg::WorldObjects marks_msg_{};
  drone_interfaces::msg::TerrainStatus terrain_msg_{};
  std::array<TrackSlot, kMaxTracks> tracks_{};
  int32_t next_track_id_ = 1;

  // Odometry & terrain state
  double odom_x_ = 0.0;
  double odom_y_ = 0.0;
  double odom_z_ = 0.0;
  double roll_rad_ = 0.0;
  double pitch_rad_ = 0.0;
  double yaw_rad_ = 0.0;
  double v_xy_ = 0.0;
  double yaw_rate_ = 0.0;
  double terrain_z_m_ = 0.0;
  double terrain_conf_ = 0.0;
  bool has_odom_ = false;
  bool has_prev_gray_ = false;
  bool has_last_down_ = false;
  bool has_last_front_ = false;
  uint8_t vision_mode_ = VISION_SEARCH_CONE;

  rclcpp::Time prev_down_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_down_proc_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_front_proc_{0, 0, RCL_ROS_TIME};

  int min_cone_r_ = 160;
  int min_cone_rg_ = 60;
  int min_cone_gb_ = 35;
  int min_hits_confirm_ = 3;
  bool enable_front_cue_ = true;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarkerDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
