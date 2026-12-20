// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Lightweight zero-allocation onboard wind estimator (fallback when Pixhawk EKF3 wind is absent).

#ifndef MARS_AUTONOMY__CORE__WIND_ESTIMATOR_HPP_
#define MARS_AUTONOMY__CORE__WIND_ESTIMATOR_HPP_

#include <algorithm>
#include <cmath>

namespace mars_autonomy::core
{

/// Estimates horizontal wind (ENU m/s) from commanded vs measured velocity residuals.
class WindEstimator
{
public:
  explicit WindEstimator(double tau_sec = 1.2, double max_wind_mps = 12.0)
  : tau_sec_(tau_sec), max_wind_mps_(max_wind_mps) {}

  void reset()
  {
    wind_vx_ = 0.0;
    wind_vy_ = 0.0;
    has_estimate_ = false;
  }

  void update(
    double cmd_vx_e,
    double cmd_vy_n,
    double odom_vx_e,
    double odom_vy_n,
    double yaw_rate_rps,
    double agl_m,
    double dt_sec)
  {
    // Gate out ground contact, takeoff transients, and fast yaw turns
    if (agl_m <= 0.8 || std::abs(yaw_rate_rps) >= 0.30 || dt_sec < 0.005 || dt_sec > 0.25) {
      return;
    }
    const double meas_vx = std::clamp(odom_vx_e - cmd_vx_e, -max_wind_mps_, max_wind_mps_);
    const double meas_vy = std::clamp(odom_vy_n - cmd_vy_n, -max_wind_mps_, max_wind_mps_);
    const double alpha = std::clamp(dt_sec / std::max(0.2, tau_sec_), 0.01, 0.25);
    if (!has_estimate_) {
      wind_vx_ = meas_vx * alpha;
      wind_vy_ = meas_vy * alpha;
      has_estimate_ = true;
    } else {
      wind_vx_ += alpha * (meas_vx - wind_vx_);
      wind_vy_ += alpha * (meas_vy - wind_vy_);
    }
  }

  double windVx() const { return wind_vx_; }
  double windVy() const { return wind_vy_; }
  double speed() const { return std::hypot(wind_vx_, wind_vy_); }
  double directionRad() const { return std::atan2(wind_vy_, wind_vx_); }
  bool hasEstimate() const { return has_estimate_; }

private:
  double tau_sec_;
  double max_wind_mps_;
  double wind_vx_ = 0.0;
  double wind_vy_ = 0.0;
  bool has_estimate_ = false;
};

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__WIND_ESTIMATOR_HPP_
