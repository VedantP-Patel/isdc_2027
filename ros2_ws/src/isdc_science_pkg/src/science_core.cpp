// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "isdc_science_pkg/science_core.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <Eigen/Geometry>
#include <opencv2/imgproc.hpp>

namespace isdc_science_pkg
{

double clampAutoAglVelocity(
  double current_agl_m,
  double max_agl_m,
  double requested_vz_mps,
  double descend_margin_m)
{
  if (!std::isfinite(current_agl_m) || !std::isfinite(requested_vz_mps)) {
    return 0.0;
  }
  if (current_agl_m >= max_agl_m + descend_margin_m) {
    return std::min(requested_vz_mps, -0.35);
  }
  if (current_agl_m >= max_agl_m && requested_vz_mps > 0.0) {
    return 0.0;
  }
  // Taper upward climb velocity inside the final 0.5 m below ceiling to avoid overshoot
  if (current_agl_m > max_agl_m - 0.5 && requested_vz_mps > 0.0) {
    const double ratio = std::clamp((max_agl_m - current_agl_m) / 0.5, 0.0, 1.0);
    return requested_vz_mps * ratio;
  }
  return requested_vz_mps;
}

Eigen::Vector2d latLonToLocalEnu(
  double lat_deg,
  double lon_deg,
  double home_lat_deg,
  double home_lon_deg)
{
  constexpr double kEarthRadiusM = 6378137.0;
  constexpr double kDegToRad = M_PI / 180.0;
  const double d_lat = (lat_deg - home_lat_deg) * kDegToRad;
  const double d_lon = (lon_deg - home_lon_deg) * kDegToRad;
  const double cos_lat = std::cos(home_lat_deg * kDegToRad);
  return Eigen::Vector2d(d_lon * kEarthRadiusM * cos_lat, d_lat * kEarthRadiusM);
}

BodyVelCmd computeTargetBodyVelocity(
  const Eigen::Vector2d & drone_enu,
  double drone_yaw_rad,
  double current_agl_m,
  const Eigen::Vector2d & target_enu,
  double target_agl_m,
  double max_horiz_mps,
  double max_vert_mps,
  double max_agl_m,
  double * horiz_err_out)
{
  BodyVelCmd cmd;
  const Eigen::Vector2d delta = target_enu - drone_enu;
  const double dist = delta.norm();
  if (horiz_err_out) {
    *horiz_err_out = dist;
  }

  if (dist > 0.05) {
    const double speed = std::clamp(dist * 0.75, 0.15, max_horiz_mps);
    const Eigen::Vector2d world_v = (delta / dist) * speed;
    const Eigen::Vector2d body_v = Eigen::Rotation2Dd(-drone_yaw_rad) * world_v;
    cmd.vx = body_v.x();
    cmd.vy = body_v.y();
  }

  const double safe_target_z = std::min(target_agl_m, max_agl_m - 0.10);
  const double dz = safe_target_z - current_agl_m;
  const double raw_vz = std::clamp(dz * 0.85, -max_vert_mps, max_vert_mps);
  cmd.vz = clampAutoAglVelocity(current_agl_m, max_agl_m, raw_vz);
  return cmd;
}

BodyVelCmd pixelOffsetToBodyVelocity(
  double err_u_px_norm,
  double err_v_px_norm,
  double agl_m,
  double hfov_rad,
  double dropper_offset_x_m,
  double dropper_offset_y_m,
  double kp,
  double max_v_mps,
  double deadband_m)
{
  BodyVelCmd cmd;
  const double z = std::max(0.4, agl_m);
  const double ground_span_x_m = 2.0 * z * std::tan(0.5 * hfov_rad);
  // Nadir optical mapping: image +u (right) = body -Y; image +v (down) = body -X.
  const double target_x_m = (-err_v_px_norm * ground_span_x_m) - dropper_offset_x_m;
  const double target_y_m = (-err_u_px_norm * ground_span_x_m) - dropper_offset_y_m;

  if (std::hypot(target_x_m, target_y_m) <= deadband_m) {
    return cmd;
  }
  cmd.vx = std::clamp(target_x_m * kp, -max_v_mps, max_v_mps);
  cmd.vy = std::clamp(target_y_m * kp, -max_v_mps, max_v_mps);
  return cmd;
}

ConeRingDetection detectOrangeConeAndDropRing(
  const cv::Mat & bgr,
  double agl_m,
  double hfov_rad,
  double dropper_offset_x_m,
  double dropper_offset_y_m)
{
  ConeRingDetection out;
  if (bgr.empty() || bgr.cols < 32 || bgr.rows < 32) {
    return out;
  }

  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  // 1. 9-inch High-Vis Orange Safety Cone (Hue 3..25 deg in OpenCV 0..179 scale, plus upper red wrap 170..179)
  cv::Mat mask_low, mask_high, orange_mask;
  cv::inRange(hsv, cv::Scalar(3, 120, 90), cv::Scalar(24, 255, 255), mask_low);
  cv::inRange(hsv, cv::Scalar(170, 120, 90), cv::Scalar(179, 255, 255), mask_high);
  cv::bitwise_or(mask_low, mask_high, orange_mask);

  cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
  cv::morphologyEx(orange_mask, orange_mask, cv::MORPH_OPEN, kernel);
  cv::morphologyEx(orange_mask, orange_mask, cv::MORPH_CLOSE, kernel);

  std::vector<std::vector<cv::Point>> cone_contours;
  cv::findContours(orange_mask, cone_contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  double best_cone_area = 0.0;
  cv::Rect best_cone_rect;
  const double img_area = static_cast<double>(bgr.cols) * static_cast<double>(bgr.rows);
  for (const auto & c : cone_contours) {
    const double area = cv::contourArea(c);
    if (area < std::max(45.0, img_area * 0.0004) || area > img_area * 0.35) {
      continue;
    }
    const cv::Rect r = cv::boundingRect(c);
    const double aspect = static_cast<double>(r.width) / std::max(1, r.height);
    if (aspect < 0.35 || aspect > 2.8) {
      continue;
    }
    if (area > best_cone_area) {
      best_cone_area = area;
      best_cone_rect = r;
    }
  }

  if (best_cone_area > 0.0) {
    const double cx = best_cone_rect.x + 0.5 * best_cone_rect.width;
    const double cy = best_cone_rect.y + 0.5 * best_cone_rect.height;
    out.cone_found = true;
    out.cone_u_norm = (cx / bgr.cols) - 0.5;
    out.cone_v_norm = (cy / bgr.rows) - 0.5;
    out.cone_conf = static_cast<float>(std::clamp(0.55 + (best_cone_area / img_area) * 12.0, 0.55, 0.98));
    out.cone_bbox_norm = {
      static_cast<float>(best_cone_rect.x) / bgr.cols,
      static_cast<float>(best_cone_rect.y) / bgr.rows,
      static_cast<float>(best_cone_rect.x + best_cone_rect.width) / bgr.cols,
      static_cast<float>(best_cone_rect.y + best_cone_rect.height) / bgr.rows,
    };
  }

  // 2. Site 4 30 cm AA-Battery Crater Deployment Ring (high-contrast bright/blue/white annulus ring)
  cv::Mat ring_mask, bright_neutral, cyan_blue;
  cv::inRange(hsv, cv::Scalar(0, 0, 200), cv::Scalar(179, 55, 255), bright_neutral);
  cv::inRange(hsv, cv::Scalar(90, 90, 90), cv::Scalar(130, 255, 255), cyan_blue);
  cv::bitwise_or(bright_neutral, cyan_blue, ring_mask);
  cv::morphologyEx(ring_mask, ring_mask, cv::MORPH_CLOSE, kernel);

  std::vector<std::vector<cv::Point>> ring_contours;
  std::vector<cv::Vec4i> hierarchy;
  cv::findContours(ring_mask, ring_contours, hierarchy, cv::RETR_CCOMP, cv::CHAIN_APPROX_SIMPLE);

  double best_ring_score = 0.0;
  cv::Rect best_ring_rect;
  for (size_t i = 0; i < ring_contours.size(); ++i) {
    const double area = cv::contourArea(ring_contours[i]);
    if (area < std::max(120.0, img_area * 0.001) || area > img_area * 0.50) {
      continue;
    }
    const double perim = cv::arcLength(ring_contours[i], true);
    if (perim < 1e-3) {
      continue;
    }
    const double circularity = (4.0 * M_PI * area) / (perim * perim);
    const cv::Rect r = cv::boundingRect(ring_contours[i]);
    const double aspect = static_cast<double>(r.width) / std::max(1, r.height);
    const bool has_inner_hole = (i < hierarchy.size() && hierarchy[i][2] >= 0);
    if (circularity < 0.45 || aspect < 0.65 || aspect > 1.55) {
      continue;
    }
    // Strongly prefer ringed crater markers with an inner hollow cavity over solid glare patches
    const double score = circularity * std::sqrt(area) * (has_inner_hole ? 2.5 : 1.0);
    if (has_inner_hole && score > best_ring_score) {
      best_ring_score = score;
      best_ring_rect = r;
    }
  }

  if (best_ring_score > 0.0) {
    const double cx = best_ring_rect.x + 0.5 * best_ring_rect.width;
    const double cy = best_ring_rect.y + 0.5 * best_ring_rect.height;
    const double u_n = (cx / bgr.cols) - 0.5;
    const double v_n = (cy / bgr.rows) - 0.5;
    const double ground_span_m = 2.0 * std::max(0.4, agl_m) * std::tan(0.5 * hfov_rad);
    out.ring_found = true;
    out.ring_u_norm = u_n;
    out.ring_v_norm = v_n;
    out.ring_offset_x_m = (-v_n * ground_span_m) - dropper_offset_x_m;
    out.ring_offset_y_m = (-u_n * ground_span_m) - dropper_offset_y_m;
    out.ring_conf = static_cast<float>(std::clamp(0.70 + std::min(0.28, best_ring_score * 0.002), 0.70, 0.99));
    out.ring_bbox_norm = {
      static_cast<float>(best_ring_rect.x) / bgr.cols,
      static_cast<float>(best_ring_rect.y) / bgr.rows,
      static_cast<float>(best_ring_rect.x + best_ring_rect.width) / bgr.cols,
      static_cast<float>(best_ring_rect.y + best_ring_rect.height) / bgr.rows,
    };
  }

  return out;
}

}  // namespace isdc_science_pkg
