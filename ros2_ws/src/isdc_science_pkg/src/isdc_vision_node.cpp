// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "drone_interfaces/msg/detection.hpp"
#include "drone_interfaces/msg/detections.hpp"
#include "drone_interfaces/msg/terrain_status.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "opencv2/imgcodecs.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "std_msgs/msg/string.hpp"
#include "std_msgs/msg/u_int32.hpp"

#include "isdc_science_pkg/science_core.hpp"

namespace fs = std::filesystem;

namespace isdc_science_pkg
{

class IsdcVisionNode : public rclcpp::Node
{
public:
  IsdcVisionNode() : Node("isdc_vision_node")
  {
    this->declare_parameter("downward_image_topic", "/camera/downward/image_raw");
    this->declare_parameter("hfov_rad", 1.047);
    this->declare_parameter("dropper_offset_x_m", 0.0);
    this->declare_parameter("dropper_offset_y_m", 0.0);
    this->declare_parameter("evidence_dir", "/home/vedan/isdc_2027/evidence_out");
    this->declare_parameter("cv_num_threads", 1);

    cv::setNumThreads(std::clamp(
      static_cast<int>(this->get_parameter("cv_num_threads").as_int()), 1, 4));

    auto sensor_qos = rclcpp::SensorDataQoS();
    image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      this->get_parameter("downward_image_topic").as_string(), sensor_qos,
      std::bind(&IsdcVisionNode::imageCallback, this, std::placeholders::_1));

    terrain_sub_ = this->create_subscription<drone_interfaces::msg::TerrainStatus>(
      "/terrain_status", 10,
      [this](const drone_interfaces::msg::TerrainStatus & msg) {
        if (std::isfinite(msg.agl_m) && msg.agl_m > 0.05f) {
          agl_m_ = static_cast<double>(msg.agl_m);
        }
      });

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", sensor_qos,
      [this](const nav_msgs::msg::Odometry & msg) {
        if (agl_m_ <= 0.1 && std::isfinite(msg.pose.pose.position.z)) {
          agl_m_ = std::max(0.2, msg.pose.pose.position.z);
        }
        odom_z_m_ = msg.pose.pose.position.z;
      });

    gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "/drone/gps_wgs84", sensor_qos,
      [this](const sensor_msgs::msg::NavSatFix & msg) {
        if (std::isfinite(msg.latitude) && std::isfinite(msg.longitude)) {
          gps_lat_ = msg.latitude;
          gps_lon_ = msg.longitude;
          has_gps_ = true;
        }
      });

    still_cmd_sub_ = this->create_subscription<std_msgs::msg::String>(
      "/science/save_still", 10,
      [this](const std_msgs::msg::String & msg) {
        if (!last_bgr_.empty()) {
          saveFullResStill(last_bgr_, msg.data.empty() ? "manual_capture" : msg.data);
        }
      });

    cone_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/science/cone_target", 10);
    ring_pub_ = this->create_publisher<geometry_msgs::msg::PointStamped>("/science/drop_ring_target", 10);
    detections_pub_ = this->create_publisher<drone_interfaces::msg::Detections>("/science/detections", 10);
    stills_count_pub_ = this->create_publisher<std_msgs::msg::UInt32>("/science/saved_stills_count", 10);

    RCLCPP_INFO(this->get_logger(), "ISDC Vision Node started (9-inch cone + 30cm drop ring + lossless stills)");
  }

private:
  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "cv_bridge error: %s", e.what());
      return;
    }

    last_bgr_ = cv_ptr->image.clone();
    const double agl = (agl_m_ > 0.15) ? agl_m_ : std::max(0.5, odom_z_m_);
    const double hfov = this->get_parameter("hfov_rad").as_double();
    const double off_x = this->get_parameter("dropper_offset_x_m").as_double();
    const double off_y = this->get_parameter("dropper_offset_y_m").as_double();

    const ConeRingDetection res = detectOrangeConeAndDropRing(cv_ptr->image, agl, hfov, off_x, off_y);
    const double span = 2.0 * std::max(0.4, agl) * std::tan(0.5 * hfov);

    drone_interfaces::msg::Detections det_msg;
    const auto stamp = this->now();
    const int w = cv_ptr->image.cols;
    const int h = cv_ptr->image.rows;

    if (res.cone_found) {
      geometry_msgs::msg::PointStamped pt;
      pt.header.stamp = stamp;
      pt.header.frame_id = "base_link";
      pt.point.x = -res.cone_v_norm * span;
      pt.point.y = -res.cone_u_norm * span;
      pt.point.z = agl;
      cone_pub_->publish(pt);

      drone_interfaces::msg::Detection d;
      d.id = 1;
      d.label = "orange_cone";
      d.confidence = res.cone_conf;
      d.x = static_cast<int>(res.cone_bbox_norm[0] * w);
      d.y = static_cast<int>(res.cone_bbox_norm[1] * h);
      d.width = static_cast<int>((res.cone_bbox_norm[2] - res.cone_bbox_norm[0]) * w);
      d.height = static_cast<int>((res.cone_bbox_norm[3] - res.cone_bbox_norm[1]) * h);
      d.center_x = static_cast<float>(0.5 * (res.cone_bbox_norm[0] + res.cone_bbox_norm[2]) * w);
      d.center_y = static_cast<float>(0.5 * (res.cone_bbox_norm[1] + res.cone_bbox_norm[3]) * h);
      d.stamp = stamp;
      det_msg.detections.push_back(d);

      if ((stamp - last_cone_still_).seconds() > 8.0) {
        saveFullResStill(last_bgr_, "cone_acquire");
        last_cone_still_ = stamp;
      }
    }

    if (res.ring_found) {
      geometry_msgs::msg::PointStamped pt;
      pt.header.stamp = stamp;
      pt.header.frame_id = "base_link";
      pt.point.x = res.ring_offset_x_m;
      pt.point.y = res.ring_offset_y_m;
      pt.point.z = agl;
      ring_pub_->publish(pt);

      drone_interfaces::msg::Detection d;
      d.id = 2;
      d.label = "drop_ring_30cm";
      d.confidence = res.ring_conf;
      d.x = static_cast<int>(res.ring_bbox_norm[0] * w);
      d.y = static_cast<int>(res.ring_bbox_norm[1] * h);
      d.width = static_cast<int>((res.ring_bbox_norm[2] - res.ring_bbox_norm[0]) * w);
      d.height = static_cast<int>((res.ring_bbox_norm[3] - res.ring_bbox_norm[1]) * h);
      d.center_x = static_cast<float>(0.5 * (res.ring_bbox_norm[0] + res.ring_bbox_norm[2]) * w);
      d.center_y = static_cast<float>(0.5 * (res.ring_bbox_norm[1] + res.ring_bbox_norm[3]) * h);
      d.stamp = stamp;
      det_msg.detections.push_back(d);

      if ((stamp - last_ring_still_).seconds() > 8.0) {
        saveFullResStill(last_bgr_, "drop_ring_acquire");
        last_ring_still_ = stamp;
      }
    }

    detections_pub_->publish(det_msg);
  }

  void saveFullResStill(const cv::Mat & bgr, const std::string & tag)
  {
    const fs::path stills_dir = fs::path(this->get_parameter("evidence_dir").as_string()) / "stills";
    std::error_code ec;
    fs::create_directories(stills_dir, ec);

    std::ostringstream stem;
    stem << "nadir_" << tag << "_" << std::setw(4) << std::setfill('0') << (++stills_count_);
    const fs::path img_path = stills_dir / (stem.str() + ".png");
    const fs::path meta_path = stills_dir / (stem.str() + ".json");

    if (cv::imwrite(img_path.string(), bgr)) {
      std::ofstream mf(meta_path);
      if (mf.is_open()) {
        mf << "{\n"
           << "  \"tag\": \"" << tag << "\",\n"
           << "  \"seq\": " << stills_count_ << ",\n"
           << "  \"width\": " << bgr.cols << ",\n"
           << "  \"height\": " << bgr.rows << ",\n"
           << "  \"agl_m\": " << std::fixed << std::setprecision(3) << ((agl_m_ > 0.15) ? agl_m_ : odom_z_m_) << ",\n"
           << "  \"has_gps\": " << (has_gps_ ? "true" : "false") << ",\n"
           << "  \"gps_lat\": " << std::setprecision(7) << gps_lat_ << ",\n"
           << "  \"gps_lon\": " << std::setprecision(7) << gps_lon_ << "\n"
           << "}\n";
      }
      std_msgs::msg::UInt32 cnt_msg;
      cnt_msg.data = stills_count_;
      stills_count_pub_->publish(cnt_msg);
      RCLCPP_INFO(this->get_logger(), "Saved full-res still [%s] (%ux%u)", img_path.c_str(), bgr.cols, bgr.rows);
    }
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<drone_interfaces::msg::TerrainStatus>::SharedPtr terrain_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr still_cmd_sub_;

  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr cone_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr ring_pub_;
  rclcpp::Publisher<drone_interfaces::msg::Detections>::SharedPtr detections_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt32>::SharedPtr stills_count_pub_;

  cv::Mat last_bgr_;
  double agl_m_ = 0.0;
  double odom_z_m_ = 0.0;
  double gps_lat_ = 0.0;
  double gps_lon_ = 0.0;
  bool has_gps_ = false;
  uint32_t stills_count_ = 0;
  rclcpp::Time last_cone_still_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_ring_still_{0, 0, RCL_ROS_TIME};
};

}  // namespace isdc_science_pkg

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<isdc_science_pkg::IsdcVisionNode>());
  rclcpp::shutdown();
  return 0;
}
