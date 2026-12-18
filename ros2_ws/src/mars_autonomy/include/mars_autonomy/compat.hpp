// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Portable C++17 math, camera-to-world projection & terrain safety helpers (zero OpenCV/tf2 headers).

#ifndef MARS_AUTONOMY__COMPAT_HPP_
#define MARS_AUTONOMY__COMPAT_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

namespace mars_autonomy
{

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 3.280839895;
constexpr double kMaxAutoAglM = 23.0 * kFeetToMeters;  // Safety margin under ISDC 25.0 ft (7.62 m) ceiling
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

/// Rate-limit control changes to avoid high-current ESC spikes and sudden pitch/roll swings.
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

/// Pure C++ quaternion -> roll/pitch/yaw (avoids tf2_geometry_msgs header churn across ROS 2 distros).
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

/// Hard competition AGL ceiling clamp (zero overshoot above max_agl_m).
inline double clampCeilingVz(double agl_m, double vz_mps, double max_agl_m = kMaxAutoAglM)
{
  if (!std::isfinite(agl_m) || !std::isfinite(vz_mps)) {
    return 0.0;
  }
  if (agl_m >= max_agl_m + 0.25) {
    return std::min(vz_mps, -0.35);
  }
  if (agl_m >= max_agl_m && vz_mps > 0.0) {
    return 0.0;
  }
  if (agl_m > max_agl_m - 0.5 && vz_mps > 0.0) {
    return vz_mps * std::clamp((max_agl_m - agl_m) / 0.5, 0.0, 1.0);
  }
  return vz_mps;
}

/// Clamp a list of user-supplied sampling altitudes (ft) safely inside competition ceiling limits.
inline void clampAltitudeListFt(
  std::vector<double> & alts_ft,
  double min_ft = 4.0,
  double max_ft = 23.0)
{
  if (alts_ft.empty()) {
    alts_ft.push_back(10.0);
  }
  for (double & a : alts_ft) {
    if (!std::isfinite(a)) {
      a = 10.0;
    }
    a = std::clamp(a, min_ft, max_ft);
  }
}

struct SafeTargetResult
{
  bool reachable;
  bool saturated;
  double target_odom_z_m;
  double target_agl_m;
};

/// Compute safe target odom.z and local AGL over uneven/rising ground under the ceiling cap.
inline SafeTargetResult computeSafeTargetZ(
  double terrain_z_m,
  double req_agl_m,
  double max_auto_z_m = kMaxAutoAglM,
  double min_sample_agl_m = 4.0 * kFeetToMeters,
  bool ceiling_is_local_agl = false)
{
  const double safe_terrain = std::isfinite(terrain_z_m) ? std::max(0.0, terrain_z_m) : 0.0;
  if (ceiling_is_local_agl) {
    const double clamped_agl = std::clamp(req_agl_m, min_sample_agl_m, max_auto_z_m);
    const bool sat = std::abs(clamped_agl - req_agl_m) > 1e-3;
    return {true, sat, safe_terrain + clamped_agl, clamped_agl};
  }

  const double max_avail_agl = max_auto_z_m - safe_terrain;
  if (max_avail_agl < min_sample_agl_m) {
    return {false, true, max_auto_z_m, std::max(0.0, max_avail_agl)};
  }
  const double clamped_agl = std::clamp(req_agl_m, min_sample_agl_m, max_avail_agl);
  const bool sat = std::abs(clamped_agl - req_agl_m) > 1e-3;
  return {true, sat, safe_terrain + clamped_agl, clamped_agl};
}

/// Downward nadir camera pixel (u, v) -> ENU ground offset (dx_east, dy_north) from drone.
/// Follows Gazebo model.sdf nadir mount (pitch +90 deg: -v = body +X fwd, -u = body +Y left).
inline bool downwardPixelToWorldOffset(
  double u_px, double v_px, double agl_m, double yaw_rad,
  double img_w, double img_h, double hfov_rad,
  double & dx_east, double & dy_north)
{
  if (!std::isfinite(agl_m) || agl_m < 0.25 || img_w <= 1.0 || img_h <= 1.0) {
    return false;
  }
  const double fx = img_w / (2.0 * std::tan(hfov_rad * 0.5));
  const double cx = img_w * 0.5;
  const double cy = img_h * 0.5;

  const double dx_body = -((v_px - cy) / fx) * agl_m;
  const double dy_body = -((u_px - cx) / fx) * agl_m;
  const double c = std::cos(yaw_rad);
  const double s = std::sin(yaw_rad);
  dx_east = c * dx_body - s * dy_body;
  dy_north = s * dx_body + c * dy_body;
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
    return false;  // Above or too near horizon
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

}  // namespace mars_autonomy

#endif  // MARS_AUTONOMY__COMPAT_HPP_
