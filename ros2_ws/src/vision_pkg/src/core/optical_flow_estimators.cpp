// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include "vision_pkg/optical_flow_estimators.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace vision_pkg
{

namespace
{

double medianVec(std::vector<double> & vals, double fallback = 0.0)
{
  if (vals.empty()) {
    return fallback;
  }
  const size_t mid = vals.size() / 2;
  std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
  return vals[mid];
}

}  // namespace

void OpticalFlowAglEstimator::reset()
{
  initialized_ = false;
  agl_est_ = 2.0;
  terrain_z_est_ = 0.0;
  last_baro_z_ = 0.0;
  high_innovation_streak_ = 0;
}

DownwardAglOutput OpticalFlowAglEstimator::update(
  const std::vector<FlowSample> & derotated_samples,
  double vx_world,
  double vy_world,
  double baro_z,
  double dt,
  double fx,
  double fy,
  double img_w,
  double img_h,
  bool has_range,
  double range_z,
  bool has_aruco,
  double aruco_alt)
{
  DownwardAglOutput out;
  const double safe_dt = std::max(1e-3, dt);
  const double safe_f = std::max(50.0, 0.5 * (fx + fy));

  if (!initialized_) {
    agl_est_ = std::max(0.25, baro_z);
    last_baro_z_ = baro_z;
    terrain_z_est_ = 0.0;
    initialized_ = true;
  } else {
    // Anchor hover/climb altitude shifts via barometer vertical delta
    agl_est_ = std::clamp(agl_est_ + (baro_z - last_baro_z_), 0.15, 25.0);
    last_baro_z_ = baro_z;
  }

  double flow_confidence = 0.0;
  const double speed_xy = std::hypot(vx_world, vy_world);

  // Split flow magnitudes across 4 quadrants to sense terrain slopes & rooftop step-edges
  std::vector<double> all_mags, front_mags, back_mags, left_mags, right_mags;
  all_mags.reserve(derotated_samples.size());
  front_mags.reserve(derotated_samples.size() / 2 + 1);
  back_mags.reserve(derotated_samples.size() / 2 + 1);
  left_mags.reserve(derotated_samples.size() / 2 + 1);
  right_mags.reserve(derotated_samples.size() / 2 + 1);

  for (const auto & s : derotated_samples) {
    const double mag = std::hypot(s.du, s.dv);
    all_mags.push_back(mag);
    if (s.y < img_h * 0.45) {
      front_mags.push_back(mag);
    } else if (s.y > img_h * 0.55) {
      back_mags.push_back(mag);
    }
    if (s.x < img_w * 0.45) {
      left_mags.push_back(mag);
    } else if (s.x > img_w * 0.55) {
      right_mags.push_back(mag);
    }
  }

  const double med_mag = medianVec(all_mags, 0.0);
  double quad_rel_spread = 0.0;
  double z_front = agl_est_;
  double z_back = agl_est_;

  if (has_aruco && aruco_alt > 0.15) {
    agl_est_ = 0.92 * aruco_alt + 0.08 * agl_est_;
    flow_confidence = 0.95;
    high_innovation_streak_ = 0;
  } else if (has_range && range_z > 0.10) {
    agl_est_ = 0.92 * range_z + 0.08 * agl_est_;
    flow_confidence = 0.90;
    high_innovation_streak_ = 0;
  } else if (speed_xy >= 0.75 && med_mag >= 2.2 && all_mags.size() >= 8) {
    // Motion-scaled monocular Z_AGL = f * ||V_xy|| * dt / ||flow_px||
    const double z_meas = std::clamp((safe_f * speed_xy * safe_dt) / med_mag, 0.45, 12.0);
    const double innov = std::abs(z_meas - agl_est_);
    if (innov <= 1.5) {
      agl_est_ = 0.20 * z_meas + 0.80 * agl_est_;
      high_innovation_streak_ = 0;
    } else {
      high_innovation_streak_++;
      if (high_innovation_streak_ >= 3) {
        // Persistent roof / plateau height change confirmed across multiple frames
        agl_est_ = 0.35 * z_meas + 0.65 * agl_est_;
        high_innovation_streak_ = 0;
      }
    }
    flow_confidence = std::clamp(static_cast<double>(all_mags.size()) / 24.0, 0.25, 0.85);
  }

  if (speed_xy >= 0.75 && med_mag >= 2.2 && all_mags.size() >= 8) {
    const double mf = medianVec(front_mags, med_mag);
    const double mb = medianVec(back_mags, med_mag);
    const double ml = medianVec(left_mags, med_mag);
    const double mr = medianVec(right_mags, med_mag);

    if (front_mags.size() >= 3 && back_mags.size() >= 3 && mf > 1.2 && mb > 1.2) {
      z_front = std::clamp((safe_f * speed_xy * safe_dt) / mf, 0.45, 12.0);
      z_back = std::clamp((safe_f * speed_xy * safe_dt) / mb, 0.45, 12.0);
      const double baseline_fb = std::max(0.6, 0.70 * agl_est_);
      out.slope_pitch_rad = std::clamp(std::atan2(z_back - z_front, baseline_fb), -0.35, 0.35);
    }
    if (left_mags.size() >= 3 && right_mags.size() >= 3 && ml > 1.2 && mr > 1.2) {
      const double z_left = std::clamp((safe_f * speed_xy * safe_dt) / ml, 0.45, 12.0);
      const double z_right = std::clamp((safe_f * speed_xy * safe_dt) / mr, 0.45, 12.0);
      const double baseline_lr = std::max(0.6, 0.70 * agl_est_);
      out.slope_roll_rad = std::clamp(std::atan2(z_right - z_left, baseline_lr), -0.35, 0.35);
    }
    quad_rel_spread = std::max(std::abs(mf - mb), std::abs(ml - mr)) / std::max(1.0, med_mag);
  }

  const double raw_terrain_z = std::clamp(baro_z - agl_est_, 0.0, 4.5);
  terrain_z_est_ = 0.15 * raw_terrain_z + 0.85 * terrain_z_est_;

  out.agl_m = agl_est_;
  out.terrain_z_m = terrain_z_est_;
  out.under_belly_clearance_m = std::min({agl_est_, z_front, z_back});
  out.confidence = flow_confidence;
  out.safe_to_land =
    has_aruco ||
    (std::abs(out.slope_pitch_rad) < 0.22 && std::abs(out.slope_roll_rad) < 0.22 &&
     quad_rel_spread < 0.38);
  return out;
}

FrontSlopeOutput FrontFlowSlopeAnalyzer::analyze(
  const std::vector<double> & ground_divs,
  const std::vector<double> & ground_expected_divs,
  bool forward_moving,
  bool attitude_steady)
{
  FrontSlopeOutput out;
  if (!forward_moving || !attitude_steady || ground_divs.size() < 4 ||
    ground_divs.size() != ground_expected_divs.size())
  {
    return out;
  }

  std::vector<double> ratios;
  std::vector<double> pos_divs;
  ratios.reserve(ground_divs.size());
  pos_divs.reserve(ground_divs.size());

  for (size_t i = 0; i < ground_divs.size(); ++i) {
    if (ground_divs[i] > 0.04) {
      pos_divs.push_back(ground_divs[i]);
    }
    if (ground_expected_divs[i] > 0.05) {
      ratios.push_back(ground_divs[i] / ground_expected_divs[i]);
    }
  }

  if (!pos_divs.empty()) {
    const double med_div = medianVec(pos_divs, 0.05);
    if (med_div > 0.05) {
      out.floor_ttc_s = std::clamp(1.0 / med_div, 0.2, 20.0);
    }
  }
  if (ratios.size() >= 4) {
    const double med_ratio = std::clamp(medianVec(ratios, 1.0), 0.3, 3.0);
    // Rising ground has faster expansion than flat-plane expectation -> positive pitch
    out.ahead_pitch_rad = std::clamp(0.42 * (med_ratio - 1.0), -0.45, 0.45);
    out.rising_ground_ahead = (out.ahead_pitch_rad > 0.10) || (out.floor_ttc_s < 1.25);
    out.confidence = std::clamp(static_cast<double>(ratios.size()) / 12.0, 0.25, 0.85);
  }
  return out;
}

}  // namespace vision_pkg
