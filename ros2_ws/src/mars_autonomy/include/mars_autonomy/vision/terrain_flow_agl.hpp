// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Signed 16-point downward PyrLK optical-flow terrain elevation & true-AGL estimator.
// Supports non-zero home_z and negative valleys below takeoff elevation.

#ifndef MARS_AUTONOMY__VISION__TERRAIN_FLOW_AGL_HPP_
#define MARS_AUTONOMY__VISION__TERRAIN_FLOW_AGL_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"

namespace mars_autonomy::vision
{

/// Tracks signed terrain elevation relative to home_z using a 4x4 downward PyrLK grid.
class TerrainFlowEstimator
{
public:
  TerrainFlowEstimator(int work_w, int work_h, double hfov_rad)
  : work_w_(work_w), work_h_(work_h), hfov_rad_(hfov_rad)
  {
    prev_gray_.create(work_h_, work_w_, CV_8UC1);
    pts_prev_.reserve(16);
    pts_curr_.reserve(16);
    flow_du_.reserve(16);
    flow_dv_.reserve(16);
    for (int gy = 0; gy < 4; ++gy) {
      for (int gx = 0; gx < 4; ++gx) {
        pts_prev_.emplace_back(
          static_cast<float>(96 + gx * 42),
          static_cast<float>(72 + gy * 32));
      }
    }
  }

  void update(
    cv::Mat & curr_gray,
    double stamp_sec,
    bool active_flight,
    double home_z_m,
    double odom_z_m,
    double v_xy_mps,
    double yaw_rate_rps)
  {
    const double rel_z = odom_z_m - home_z_m;
    const double fx = static_cast<double>(work_w_) / (2.0 * std::tan(hfov_rad_ * 0.5));
    if (has_prev_ && active_flight && v_xy_mps >= 0.40 && yaw_rate_rps < 0.35) {
      const double dt = stamp_sec - prev_stamp_sec_;
      if (dt > 0.03 && dt < 0.35) {
        cv::buildOpticalFlowPyramid(curr_gray, pyr_curr_, cv::Size(15, 15), 2, false);
        cv::calcOpticalFlowPyrLK(
          pyr_prev_, pyr_curr_, pts_prev_, pts_curr_, status_, err_, cv::Size(15, 15), 2);
        flow_du_.clear();
        flow_dv_.clear();
        for (size_t i = 0; i < pts_prev_.size(); ++i) {
          if (status_[i] && err_[i] < 16.0F) {
            flow_du_.push_back(pts_curr_[i].x - pts_prev_[i].x);
            flow_dv_.push_back(pts_curr_[i].y - pts_prev_[i].y);
          }
        }
        if (flow_du_.size() >= 6) {
          const double med_px = std::hypot(medianVal(flow_du_), medianVal(flow_dv_));
          if (med_px > 0.8 && med_px < 45.0) {
            const double h_flow = (fx * v_xy_mps * dt) / med_px;
            if (h_flow > 0.45 && h_flow < 12.0) {
              // Signed terrain elevation relative to home_z (negative in valleys below launchpad)
              const double z_meas = std::clamp(rel_z - h_flow, -8.0, rel_z - 0.35);
              terrain_z_m_ = terrain_z_m_ * 0.72 + z_meas * 0.28;
              confidence_ = std::min(
                1.0, confidence_ * 0.7 + 0.3 * (static_cast<double>(flow_du_.size()) / 12.0));
            }
          }
        } else {
          confidence_ *= 0.90;
        }
        std::swap(pyr_prev_, pyr_curr_);
      } else {
        cv::buildOpticalFlowPyramid(curr_gray, pyr_prev_, cv::Size(15, 15), 2, false);
      }
    } else {
      cv::buildOpticalFlowPyramid(curr_gray, pyr_prev_, cv::Size(15, 15), 2, false);
      if (!active_flight) {
        confidence_ *= 0.98;
      }
    }

    std::swap(prev_gray_, curr_gray);
    prev_stamp_sec_ = stamp_sec;
    has_prev_ = true;
  }

  double terrainZ() const { return terrain_z_m_; }
  double confidence() const { return confidence_; }

private:
  static double medianVal(std::vector<double> & vals)
  {
    if (vals.empty()) {
      return 0.0;
    }
    const size_t mid = vals.size() / 2;
    std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
    return vals[mid];
  }

  int work_w_;
  int work_h_;
  double hfov_rad_;
  cv::Mat prev_gray_;
  std::vector<cv::Mat> pyr_prev_;
  std::vector<cv::Mat> pyr_curr_;
  std::vector<cv::Point2f> pts_prev_;
  std::vector<cv::Point2f> pts_curr_;
  std::vector<uint8_t> status_;
  std::vector<float> err_;
  std::vector<double> flow_du_;
  std::vector<double> flow_dv_;

  bool has_prev_ = false;
  double prev_stamp_sec_ = 0.0;
  double terrain_z_m_ = 0.0;
  double confidence_ = 0.0;
};

}  // namespace mars_autonomy::vision

#endif  // MARS_AUTONOMY__VISION__TERRAIN_FLOW_AGL_HPP_
