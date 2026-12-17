// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef DRONE_COMMON__MONOCULAR_IPM_HPP_
#define DRONE_COMMON__MONOCULAR_IPM_HPP_

#include <algorithm>
#include <cmath>

#include "image_geometry/pinhole_camera_model.hpp"

namespace drone_common
{

/// Compute vertical optical ray depression slope (rad) below optical axis at pixel row y_px.
inline double raySlopeRad(
  double y_px,
  double cx,
  double cy,
  double fy,
  const image_geometry::PinholeCameraModel * cam_model = nullptr)
{
  if (cam_model != nullptr && cam_model->initialized() && cam_model->fy() > 1.0) {
    const cv::Point3d ray = cam_model->projectPixelTo3dRay(cv::Point2d(cx, y_px));
    return std::atan2(ray.y, ray.z);
  }
  return std::atan((y_px - cy) / std::max(1.0, fy));
}

/// Floor-contact Inverse Perspective Mapping (IPM) distance along flat or sloped terrain.
/// ground_pitch_rad > 0 indicates uphill terrain rising ahead of the drone.
inline double floorContactDistance(
  double y_bot,
  double horizon_y,
  double drone_agl,
  double pitch_rad,
  double cx,
  double cy,
  double fy,
  double min_dist = 0.35,
  double max_dist = 25.0,
  const image_geometry::PinholeCameraModel * cam_model = nullptr,
  double ground_pitch_rad = 0.0)
{
  if (drone_agl <= 0.45 || y_bot <= horizon_y + 24.0) {
    return max_dist;
  }
  const double depress = pitch_rad + raySlopeRad(y_bot, cx, cy, fy, cam_model);
  const double denom = std::tan(depress) + std::tan(std::clamp(ground_pitch_rad, -0.5, 0.5));
  if (depress <= 0.04 || denom <= 0.055) {
    return max_dist;
  }
  return std::clamp(drone_agl / denom, min_dist, max_dist);
}

/// Estimate world top elevation (meters) of a detected obstacle from its top pixel row y_top.
/// Returns 99.0 when the bounding box is clipped at the top of the frame (tall building / wall).
inline double estimateObstacleTopZ(
  double y_top,
  double cam_world_z,
  double dist_m,
  double pitch_rad,
  double cx,
  double cy,
  double fy,
  const image_geometry::PinholeCameraModel * cam_model = nullptr)
{
  if (y_top <= 8.0) {
    return 99.0;
  }
  const double depress_top = pitch_rad + raySlopeRad(y_top, cx, cy, fy, cam_model);
  const double elev_rad = std::clamp(-depress_top, -1.2, 1.2);
  return std::clamp(cam_world_z + dist_m * std::tan(elev_rad), cam_world_z - 10.0, 98.0);
}

/// Clipped wall distance when wall bottom extends past bottom of camera frame.
inline double clippedWallDistance(
  double y_bot,
  int box_height_px,
  double wall_k,
  double drone_z,
  double pitch_rad,
  double cx,
  double cy,
  double fy,
  double min_dist = 0.35,
  double max_dist = 25.0,
  const image_geometry::PinholeCameraModel * cam_model = nullptr)
{
  const double depress_bot = pitch_rad + raySlopeRad(y_bot, cx, cy, fy, cam_model);
  double fov_bound = max_dist;
  if (drone_z > 0.45 && depress_bot > 0.055) {
    fov_bound = std::clamp(drone_z / std::tan(depress_bot), min_dist, max_dist);
  }
  const double wall_close = wall_k / static_cast<double>(std::max(1, box_height_px));
  return std::min(fov_bound, std::clamp(wall_close * 1.4, 1.35, 3.2));
}

/// Convert image pixel column x_px into FLU yaw bearing (positive left, negative right).
inline double bearingRadFromPixelX(
  double x_px,
  double img_w,
  double hfov_rad,
  double cx = -1.0,
  double fx = -1.0)
{
  const double center_x = (cx > 0.0) ? cx : (img_w * 0.5);
  const double focal_x = (fx > 1.0) ? fx : (img_w / (2.0 * std::tan(hfov_rad * 0.5)));
  return -std::atan2(x_px - center_x, std::max(1.0, focal_x));
}

}  // namespace drone_common

#endif  // DRONE_COMMON__MONOCULAR_IPM_HPP_
