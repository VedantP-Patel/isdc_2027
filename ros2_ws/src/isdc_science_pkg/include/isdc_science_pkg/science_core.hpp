// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef ISDC_SCIENCE_PKG__SCIENCE_CORE_HPP_
#define ISDC_SCIENCE_PKG__SCIENCE_CORE_HPP_

#include <array>
#include <Eigen/Core>
#include <opencv2/core.hpp>

namespace isdc_science_pkg
{

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 3.280839895;

struct BodyVelCmd
{
  double vx = 0.0;
  double vy = 0.0;
  double vz = 0.0;
  double yaw_rate = 0.0;
};

struct ConeRingDetection
{
  bool cone_found = false;
  double cone_u_norm = 0.0;
  double cone_v_norm = 0.0;
  float cone_conf = 0.0f;
  std::array<float, 4> cone_bbox_norm{0.0f, 0.0f, 0.0f, 0.0f};

  bool ring_found = false;
  double ring_u_norm = 0.0;
  double ring_v_norm = 0.0;
  double ring_offset_x_m = 0.0;
  double ring_offset_y_m = 0.0;
  float ring_conf = 0.0f;
  std::array<float, 4> ring_bbox_norm{0.0f, 0.0f, 0.0f, 0.0f};
};

/// Clamps vertical climb velocity to enforce the ISDC 25 ft (7.62 m) AGL ceiling with safety margin.
double clampAutoAglVelocity(
  double current_agl_m,
  double max_agl_m,
  double requested_vz_mps,
  double descend_margin_m = 0.25);

/// Converts WGS-84 (lat, lon) in degrees to local ENU (east_m, north_m) around home datum.
Eigen::Vector2d latLonToLocalEnu(
  double lat_deg,
  double lon_deg,
  double home_lat_deg,
  double home_lon_deg);

/// Computes smooth FLU body-frame velocity to reach a 3D zone target while respecting AGL limits.
BodyVelCmd computeTargetBodyVelocity(
  const Eigen::Vector2d & drone_enu,
  double drone_yaw_rad,
  double current_agl_m,
  const Eigen::Vector2d & target_enu,
  double target_agl_m,
  double max_horiz_mps = 1.4,
  double max_vert_mps = 0.8,
  double max_agl_m = 7.01,
  double * horiz_err_out = nullptr);

/// Converts downward pinhole image offset relative to gripper into FLU body-frame centering velocities.
BodyVelCmd pixelOffsetToBodyVelocity(
  double err_u_px_norm,
  double err_v_px_norm,
  double agl_m,
  double hfov_rad,
  double dropper_offset_x_m = 0.0,
  double dropper_offset_y_m = 0.0,
  double kp = 0.85,
  double max_v_mps = 0.55,
  double deadband_m = 0.05);

/// Detects 9-inch orange Martian surface cones and 30 cm AA-battery deployment crater rings in nadir BGR frames.
ConeRingDetection detectOrangeConeAndDropRing(
  const cv::Mat & bgr,
  double agl_m,
  double hfov_rad = 1.047,
  double dropper_offset_x_m = 0.0,
  double dropper_offset_y_m = 0.0);

}  // namespace isdc_science_pkg

#endif  // ISDC_SCIENCE_PKG__SCIENCE_CORE_HPP_
