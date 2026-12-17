// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef VISION_PKG__OPTICAL_FLOW_ESTIMATORS_HPP_
#define VISION_PKG__OPTICAL_FLOW_ESTIMATORS_HPP_

#include <vector>

namespace vision_pkg
{

/// Single gyro-derotated PyrLK optical flow sample in pixels.
struct FlowSample
{
  double x = 0.0;
  double y = 0.0;
  double du = 0.0;
  double dv = 0.0;
};

/// Result of downward 2D camera 4-quadrant AGL, slope & landing safety analysis.
struct DownwardAglOutput
{
  double agl_m = 2.0;
  double terrain_z_m = 0.0;
  double slope_pitch_rad = 0.0;
  double slope_roll_rad = 0.0;
  double under_belly_clearance_m = 2.0;
  bool safe_to_land = true;
  double confidence = 0.0;
};

/// Result of forward 2D camera lower-band ground slope & expansion analysis.
struct FrontSlopeOutput
{
  double ahead_pitch_rad = 0.0;
  double floor_ttc_s = 20.0;
  bool rising_ground_ahead = false;
  double confidence = 0.0;
};

/// Computes motion-scaled Z_AGL, under-belly slopes, rooftop hold & landing safety from downward 2D flow.
class OpticalFlowAglEstimator
{
public:
  DownwardAglOutput update(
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
    double aruco_alt);

  void reset();

private:
  bool initialized_ = false;
  double agl_est_ = 2.0;
  double terrain_z_est_ = 0.0;
  double last_baro_z_ = 0.0;
  int high_innovation_streak_ = 0;
};

/// Estimates forward terrain pitch slope & floor TTC from the front camera's lower ground band.
class FrontFlowSlopeAnalyzer
{
public:
  static FrontSlopeOutput analyze(
    const std::vector<double> & ground_divs,
    const std::vector<double> & ground_expected_divs,
    bool forward_moving,
    bool attitude_steady);
};

}  // namespace vision_pkg

#endif  // VISION_PKG__OPTICAL_FLOW_ESTIMATORS_HPP_
