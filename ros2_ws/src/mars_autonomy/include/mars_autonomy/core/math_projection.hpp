// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Pure C++17 coordinate math, velocity slewing, and pinhole camera-to-world projections.

#ifndef MARS_AUTONOMY__CORE__MATH_PROJECTION_HPP_
#define MARS_AUTONOMY__CORE__MATH_PROJECTION_HPP_

#include <algorithm>
#include <cmath>

namespace mars_autonomy::core
{

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 3.280839895;
constexpr double kPi = 3.14159265358979323846;

/// Wrap angle into [-pi, pi].
inline double wrapAnglePi(double angle)
{
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

/// Rate-limit control changes to avoid high-current ESC spikes and pitch/roll swings.
inline double slewLimit(double current, double target, double max_delta)
{
  const double diff = target - current;
  if (diff > max_delta) {
    return current + max_delta;
  }
  if (diff < -max_delta) {
    return current - max_delta;
  }
  return target;
}

/// Pure C++ quaternion -> roll/pitch/yaw (no tf2_geometry_msgs header churn across ROS distros).
inline void quatToRpy(
  double x, double y, double z, double w,
  double & roll, double & pitch, double & yaw)
{
  const double sinr_cosp = 2.0 * (w * x + y * z);
  const double cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
  roll = std::atan2(sinr_cosp, cosr_cosp);

  const double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
  pitch = std::asin(sinp);

  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  yaw = std::atan2(siny_cosp, cosy_cosp);
}

/// Rotate world ENU velocity (vx_east, vy_north) into body FLU frame (vx_fwd, vy_left).
inline void worldVelToBodyFlu(
  double vx_east, double vy_north, double yaw_rad,
  double & vx_fwd, double & vy_left)
{
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  vx_fwd = c * vx_east + s * vy_north;
  vy_left = -s * vx_east + c * vy_north;
}

/// Downward nadir camera pixel (u, v) -> ENU ground offset (dx_east, dy_north) with roll/pitch tilt compensation.
inline bool downwardPixelToWorldOffset(
  double u_px, double v_px, double agl_m, double yaw_rad,
  double img_w, double img_h, double hfov_rad,
  double & dx_east, double & dy_north,
  double roll_rad = 0.0, double pitch_rad = 0.0)
{
  if (!std::isfinite(agl_m) || agl_m < 0.25 || img_w <= 1.0 || img_h <= 1.0) {
    return false;
  }
  const double fx = img_w / (2.0 * std::tan(hfov_rad * 0.5));
  const double cx = img_w * 0.5;
  const double cy = img_h * 0.5;

  const double rx_b = -((v_px - cy) / fx);
  const double ry_b = -((u_px - cx) / fx);
  const double rz_b = -1.0;

  // Rotate body ray to level frame: R_y(pitch) * R_x(roll)
  const double cr = std::cos(roll_rad);
  const double sr = std::sin(roll_rad);
  const double ry1 = ry_b * cr - rz_b * sr;
  const double rz1 = ry_b * sr + rz_b * cr;

  const double cp = std::cos(pitch_rad);
  const double sp = std::sin(pitch_rad);
  const double rx2 = rx_b * cp + rz1 * sp;
  const double ry2 = ry1;
  const double rz2 = -rx_b * sp + rz1 * cp;

  if (rz2 >= -0.15) {
    return false;
  }
  const double scale = agl_m / (-rz2);
  const double dx_level = rx2 * scale;
  const double dy_level = ry2 * scale;

  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  dx_east = c * dx_level - s * dy_level;
  dy_north = s * dx_level + c * dy_level;
  return true;
}

/// Front-facing camera flat-ground IPM projection for long-range marker acquisition.
inline bool frontPixelToWorldFloor(
  double u_px, double v_px, double agl_m, double pitch_rad, double yaw_rad,
  double img_w, double img_h, double hfov_rad, double max_range_m,
  double & dx_east, double & dy_north, double cam_x_offset_m = 0.24)
{
  if (!std::isfinite(agl_m) || agl_m < 0.45 || img_w <= 1.0 || img_h <= 1.0) {
    return false;
  }
  const double fx = img_w / (2.0 * std::tan(hfov_rad * 0.5));
  const double cx = img_w * 0.5;
  const double cy = img_h * 0.5;

  const double depress = pitch_rad + std::atan2(v_px - cy, fx);
  if (depress <= 0.06) {
    return false;
  }
  const double fwd_m = agl_m / std::tan(depress);
  if (fwd_m < 0.40 || fwd_m > max_range_m) {
    return false;
  }
  const double dx_body = cam_x_offset_m + fwd_m;
  const double dy_body = -((u_px - cx) / fx) * fwd_m;
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  dx_east = c * dx_body - s * dy_body;
  dy_north = s * dx_body + c * dy_body;
  return true;
}

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__MATH_PROJECTION_HPP_
