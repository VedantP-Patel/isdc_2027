// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <vector>

#include "vision_pkg/optical_flow_estimators.hpp"

TEST(OpticalFlowAglEstimatorTest, MotionScaledAltitudeAndFlatSlope)
{
  vision_pkg::OpticalFlowAglEstimator est;
  // Drone moving +1.5 m/s at 3.0 m AGL over flat terrain with fx=fy=300 px, dt=0.05 s:
  // Expected flow mag = v * dt * f / Z = 1.5 * 0.05 * 300 / 3.0 = 7.5 px/frame.
  std::vector<vision_pkg::FlowSample> samples;
  for (int x : {40, 100, 160, 220, 280}) {
    for (int y : {40, 90, 150, 200}) {
      samples.push_back(vision_pkg::FlowSample{
        static_cast<double>(x), static_cast<double>(y), -7.5, 0.0});
    }
  }

  vision_pkg::DownwardAglOutput out;
  for (int step = 0; step < 12; ++step) {
    out = est.update(
      samples,
      1.5, 0.0,
      3.0, 0.05,
      300.0, 300.0, 320.0, 240.0,
      false, 0.0,
      false, 0.0);
  }
  EXPECT_NEAR(out.agl_m, 3.0, 0.35);
  EXPECT_TRUE(out.safe_to_land);
  EXPECT_GT(out.confidence, 0.5);
}

TEST(OpticalFlowAglEstimatorTest, RangefinderAndArucoAnchorAgl)
{
  vision_pkg::OpticalFlowAglEstimator est;
  std::vector<vision_pkg::FlowSample> empty;
  const auto out = est.update(
    empty,
    0.0, 0.0,
    5.0, 0.05,
    300.0, 300.0, 320.0, 240.0,
    true, 4.2,
    true, 4.15);
  EXPECT_GT(out.agl_m, 3.5);
  EXPECT_LT(out.agl_m, 5.2);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
