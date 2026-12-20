// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Non-zero elevation datum capture, competition 25ft ceiling guard, and touchdown detector.

#ifndef MARS_AUTONOMY__CORE__ALTITUDE_SAFETY_HPP_
#define MARS_AUTONOMY__CORE__ALTITUDE_SAFETY_HPP_

#include <algorithm>
#include <cmath>
#include <vector>

#include "mars_autonomy/core/math_projection.hpp"

namespace mars_autonomy::core
{

constexpr double kMaxAutoAglM = 23.0 * kFeetToMeters;  // 2 ft margin below ISDC 25.0 ft ceiling

/// Hard competition ceiling clamp relative to launch datum (or local AGL).
inline double clampCeilingVz(double rel_z_m, double vz_mps, double max_rel_z_m = kMaxAutoAglM)
{
  if (!std::isfinite(rel_z_m) || !std::isfinite(vz_mps)) {
    return 0.0;
  }
  if (rel_z_m >= max_rel_z_m + 0.25) {
    return std::min(vz_mps, -0.35);
  }
  if (rel_z_m >= max_rel_z_m && vz_mps > 0.0) {
    return 0.0;
  }
  if (rel_z_m > max_rel_z_m - 0.5 && vz_mps > 0.0) {
    return vz_mps * std::clamp((max_rel_z_m - rel_z_m) / 0.5, 0.0, 1.0);
  }
  return vz_mps;
}

/// Clamp a list of user-supplied sampling altitudes (ft) inside competition limits.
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

/// Compute safe target odom.z and local AGL for non-zero home_z and signed terrain_z (valleys < 0).
inline SafeTargetResult computeSafeTargetZ(
  double home_z_m,
  double terrain_z_m,
  double req_agl_m,
  double max_auto_rel_z_m = kMaxAutoAglM,
  double min_sample_agl_m = 4.0 * kFeetToMeters,
  bool ceiling_is_local_agl = false)
{
  const double safe_home = std::isfinite(home_z_m) ? home_z_m : 0.0;
  const double safe_terrain = std::isfinite(terrain_z_m) ? terrain_z_m : 0.0;
  const double surface_z = safe_home + safe_terrain;

  if (ceiling_is_local_agl) {
    const double clamped_agl = std::clamp(req_agl_m, min_sample_agl_m, max_auto_rel_z_m);
    const bool sat = std::abs(clamped_agl - req_agl_m) > 1e-3;
    return {true, sat, surface_z + clamped_agl, clamped_agl};
  }

  const double max_odom_z = safe_home + max_auto_rel_z_m;
  const double max_avail_agl = max_odom_z - surface_z;
  if (max_avail_agl < min_sample_agl_m) {
    return {false, true, max_odom_z, std::max(0.0, max_avail_agl)};
  }
  const double clamped_agl = std::clamp(req_agl_m, min_sample_agl_m, max_avail_agl);
  const bool sat = std::abs(clamped_agl - req_agl_m) > 1e-3;
  return {true, sat, surface_z + clamped_agl, clamped_agl};
}

/// Captures stationary launch elevation (works at z=0, +1.5m ridge, or 900m baro AMSL).
class HomeDatumEstimator
{
public:
  explicit HomeDatumEstimator(int lock_samples = 8) : lock_samples_(std::max(1, lock_samples)) {}

  void update(double odom_z_m)
  {
    if (!std::isfinite(odom_z_m) || locked_) {
      return;
    }
    sum_z_ += odom_z_m;
    ++count_;
    home_z_m_ = sum_z_ / static_cast<double>(count_);
    if (count_ >= lock_samples_) {
      locked_ = true;
    }
  }

  bool locked() const { return count_ > 0; }
  bool settled() const { return locked_; }
  double homeZ() const { return home_z_m_; }
  double relZ(double odom_z_m) const { return odom_z_m - home_z_m_; }

private:
  int lock_samples_;
  int count_ = 0;
  double sum_z_ = 0.0;
  double home_z_m_ = 0.0;
  bool locked_ = false;
};

/// Elevation-independent landing touchdown detector (AGL < threshold + low vertical speed).
class TouchdownDetector
{
public:
  explicit TouchdownDetector(double hold_sec = 0.55) : hold_sec_(hold_sec) {}

  void reset()
  {
    low_vel_time_ = 0.0;
    landed_ = false;
  }

  bool update(double agl_m, double vz_mps, double dt_s)
  {
    if (agl_m < 0.35 && std::abs(vz_mps) < 0.09) {
      low_vel_time_ += std::max(0.0, dt_s);
      if (low_vel_time_ >= hold_sec_) {
        landed_ = true;
      }
    } else {
      low_vel_time_ = 0.0;
    }
    return landed_;
  }

  bool landed() const { return landed_; }

private:
  double hold_sec_;
  double low_vel_time_ = 0.0;
  bool landed_ = false;
};

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__ALTITUDE_SAFETY_HPP_
