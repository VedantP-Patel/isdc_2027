// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "isdc_science_pkg/science_core.hpp"

using namespace isdc_science_pkg;

TEST(IsdcScienceCoreTest, Enforces25FtCeilingClamp)
{
  constexpr double kMaxAutoM = 7.01;  // 23.0 ft
  // Well below ceiling: allow upward climb
  EXPECT_DOUBLE_EQ(clampAutoAglVelocity(3.0, kMaxAutoM, 0.8), 0.8);
  // At ceiling: clamp positive climb to 0.0
  EXPECT_DOUBLE_EQ(clampAutoAglVelocity(7.05, kMaxAutoM, 0.8), 0.0);
  // Above hard margin: force gentle descent even if climb requested
  EXPECT_LE(clampAutoAglVelocity(7.35, kMaxAutoM, 0.5), -0.35);
  // Descent below ceiling still permitted
  EXPECT_DOUBLE_EQ(clampAutoAglVelocity(7.05, kMaxAutoM, -0.4), -0.4);
}

TEST(IsdcScienceCoreTest, LatLonToLocalEnuAndVisualServoing)
{
  const auto enu = latLonToLocalEnu(12.8231900, 77.5102920, 12.8231000, 77.5102000);
  EXPECT_NEAR(enu.x(), 9.98, 0.6);  // ~10m East
  EXPECT_NEAR(enu.y(), 10.02, 0.6);  // ~10m North

  // Target top-center of downward camera (-v_norm < 0) should command +vx forward
  const auto cmd = pixelOffsetToBodyVelocity(0.0, -0.25, 2.0, 1.047);
  EXPECT_GT(cmd.vx, 0.15);
  EXPECT_NEAR(cmd.vy, 0.0, 1e-6);

  // Inside 5cm deadband -> zero motion
  const auto hover = pixelOffsetToBodyVelocity(0.005, 0.005, 2.0, 1.047);
  EXPECT_DOUBLE_EQ(hover.vx, 0.0);
  EXPECT_DOUBLE_EQ(hover.vy, 0.0);
}

TEST(IsdcScienceCoreTest, DetectsOrangeConeAnd30CmDropRing)
{
  cv::Mat frame(240, 320, CV_8UC3, cv::Scalar(70, 95, 130));  // Reddish Martian dirt BGR
  // Draw orange 9-inch safety cone on left side
  cv::circle(frame, cv::Point(70, 120), 14, cv::Scalar(15, 130, 245), -1);
  // Draw bright blue/white 30 cm hollow landing ring on right side
  cv::circle(frame, cv::Point(240, 120), 26, cv::Scalar(245, 245, 245), -1);
  cv::circle(frame, cv::Point(240, 120), 13, cv::Scalar(70, 95, 130), -1);

  const auto res = detectOrangeConeAndDropRing(frame, 2.0, 1.047);
  ASSERT_TRUE(res.cone_found);
  EXPECT_LT(res.cone_u_norm, -0.2);

  ASSERT_TRUE(res.ring_found);
  EXPECT_GT(res.ring_u_norm, 0.18);
  EXPECT_LT(res.ring_offset_y_m, -0.2);  // Ring to the right of image center = body negative Y
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
