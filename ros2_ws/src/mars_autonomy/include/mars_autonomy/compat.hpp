// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Portable C++17 math & safety helpers (zero OpenCV/tf2 headers for minimal flight nodes).

#ifndef MARS_AUTONOMY__COMPAT_HPP_
#define MARS_AUTONOMY__COMPAT_HPP_

#include <algorithm>
#include <cmath>

namespace mars_autonomy
{

constexpr double kFeetToMeters = 0.3048;
constexpr double kMetersToFeet = 3.280839895;
constexpr double kMaxAutoAglM = 23.0 * kFeetToMeters;  // Safety margin under ISDC 25.0 ft (7.62 m) ceiling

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

/// Hard competition AGL ceiling clamp (zero overshoot above kMaxAutoAglM).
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

}  // namespace mars_autonomy

#endif  // MARS_AUTONOMY__COMPAT_HPP_
