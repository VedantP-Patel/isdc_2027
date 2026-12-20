// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Zero-allocation 3-sector front optical-flow TTC & lateral avoidance estimator.

#ifndef MARS_AUTONOMY__VISION__OBSTACLE_FLOW_TTC_HPP_
#define MARS_AUTONOMY__VISION__OBSTACLE_FLOW_TTC_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

#include "opencv2/imgproc.hpp"
#include "opencv2/video/tracking.hpp"

namespace mars_autonomy::vision
{

struct FlowObstacleOutput
{
  double left_ttc = 15.0;
  double center_ttc = 15.0;
  double right_ttc = 15.0;
  double steer_bias = 0.0;
  double center_distance_est = 15.0;
  bool obstacle_looming = false;
  bool texture_dropout = false;
};

/// Computes Left/Center/Right expansion TTC from a 320x120 forward horizon band.
class ObstacleFlowTtcEstimator
{
public:
  ObstacleFlowTtcEstimator(int work_w, int band_h, double ttc_thresh_s = 2.2)
  : work_w_(work_w), band_h_(band_h), ttc_thresh_s_(ttc_thresh_s)
  {
    prev_gray_.create(band_h_, work_w_, CV_8UC1);
    pts_prev_.reserve(15);
    pts_curr_.reserve(15);
    // 5 points per sector: Left [0..4], Center [5..9], Right [10..14]
    constexpr float kSecX[3][5] = {
      {34.0F, 52.0F, 72.0F, 44.0F, 64.0F},
      {134.0F, 150.0F, 166.0F, 182.0F, 160.0F},
      {250.0F, 268.0F, 286.0F, 258.0F, 278.0F}
    };
    constexpr float kSecY[5] = {38.0F, 58.0F, 78.0F, 48.0F, 68.0F};
    for (int s = 0; s < 3; ++s) {
      for (int k = 0; k < 5; ++k) {
        pts_prev_.emplace_back(kSecX[s][k], kSecY[k]);
      }
    }
  }

  FlowObstacleOutput update(
    cv::Mat & curr_gray,
    double stamp_sec,
    bool active_forward,
    double v_fwd_mps)
  {
    FlowObstacleOutput out;
    if (has_prev_ && active_forward && v_fwd_mps >= 0.40) {
      const double dt = stamp_sec - prev_stamp_sec_;
      if (dt > 0.04 && dt < 0.45) {
        cv::buildOpticalFlowPyramid(curr_gray, pyr_curr_, cv::Size(15, 15), 2, false);
        cv::calcOpticalFlowPyrLK(
          pyr_prev_, pyr_curr_, pts_prev_, pts_curr_, status_, err_, cv::Size(15, 15), 2);

        std::array<double, 3> ttc_sec = {15.0, 15.0, 15.0};
        int total_inliers = 0;
        int center_inliers = 0;
        const float cx = static_cast<float>(work_w_) * 0.5F;
        const float cy = static_cast<float>(band_h_) * 0.5F;

        for (int s = 0; s < 3; ++s) {
          double sum_div = 0.0;
          int cnt = 0;
          for (int k = 0; k < 5; ++k) {
            const size_t idx = static_cast<size_t>(s * 5 + k);
            if (!status_[idx] || err_[idx] >= 18.0F) {
              continue;
            }
            const float rx = pts_prev_[idx].x - cx;
            const float ry = pts_prev_[idx].y - cy;
            const float r2 = std::max(120.0F, rx * rx + ry * ry);
            const float du = pts_curr_[idx].x - pts_prev_[idx].x;
            const float dv = pts_curr_[idx].y - pts_prev_[idx].y;
            const double div = static_cast<double>((du * rx + dv * ry) / r2);
            if (div > 0.005) {
              sum_div += div;
            }
            ++cnt;
            ++total_inliers;
            if (s == 1) {
              ++center_inliers;
            }
          }
          if (cnt >= 2 && sum_div > 1e-3) {
            const double mean_div_rate = (sum_div / static_cast<double>(cnt)) / dt;
            ttc_sec[static_cast<size_t>(s)] = std::clamp(1.0 / mean_div_rate, 0.25, 15.0);
          }
        }

        out.left_ttc = ttc_sec[0];
        out.center_ttc = ttc_sec[1];
        out.right_ttc = ttc_sec[2];
        out.center_distance_est = std::clamp(out.center_ttc * v_fwd_mps, 0.4, 20.0);
        out.texture_dropout = (total_inliers < 4);
        const bool raw_loom = (!out.texture_dropout && center_inliers >= 2 && out.center_ttc < ttc_thresh_s_);
        loom_streak_ = raw_loom ? std::min(10, loom_streak_ + 1) : 0;
        out.obstacle_looming = (loom_streak_ >= 2);
        out.steer_bias = std::clamp((out.left_ttc - out.right_ttc) / 4.0, -1.0, 1.0);
        std::swap(pyr_prev_, pyr_curr_);
      } else {
        loom_streak_ = 0;
        cv::buildOpticalFlowPyramid(curr_gray, pyr_prev_, cv::Size(15, 15), 2, false);
      }
    } else {
      loom_streak_ = 0;
      cv::buildOpticalFlowPyramid(curr_gray, pyr_prev_, cv::Size(15, 15), 2, false);
    }

    std::swap(prev_gray_, curr_gray);
    prev_stamp_sec_ = stamp_sec;
    has_prev_ = true;
    return out;
  }

private:
  int work_w_;
  int band_h_;
  double ttc_thresh_s_;
  cv::Mat prev_gray_;
  std::vector<cv::Mat> pyr_prev_;
  std::vector<cv::Mat> pyr_curr_;
  std::vector<cv::Point2f> pts_prev_;
  std::vector<cv::Point2f> pts_curr_;
  std::vector<uint8_t> status_;
  std::vector<float> err_;

  bool has_prev_ = false;
  double prev_stamp_sec_ = 0.0;
  int loom_streak_ = 0;
};

}  // namespace mars_autonomy::vision

#endif  // MARS_AUTONOMY__VISION__OBSTACLE_FLOW_TTC_HPP_
