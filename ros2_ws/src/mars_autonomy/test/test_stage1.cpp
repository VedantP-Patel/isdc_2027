// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <cmath>

#include "mars_autonomy/compat.hpp"
#include "mars_autonomy/cv_compat.hpp"

TEST(MarsAutonomyCompatTest, QuaternionToEulerRoundTrip)
{
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  // 90 deg yaw about Z: q = (0, 0, sin(pi/4), cos(pi/4))
  mars_autonomy::quatToRpy(0.0, 0.0, std::sin(M_PI / 4.0), std::cos(M_PI / 4.0), roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, 1e-6);
  EXPECT_NEAR(pitch, 0.0, 1e-6);
  EXPECT_NEAR(yaw, M_PI / 2.0, 1e-6);
}

TEST(MarsAutonomyCompatTest, Enforces25FtCeilingClamp)
{
  const double cap = mars_autonomy::kMaxAutoAglM;  // 7.0104 m (23.0 ft)
  EXPECT_DOUBLE_EQ(mars_autonomy::clampCeilingVz(3.0, 0.9, cap), 0.9);
  EXPECT_DOUBLE_EQ(mars_autonomy::clampCeilingVz(cap + 0.01, 0.8, cap), 0.0);
  EXPECT_LE(mars_autonomy::clampCeilingVz(cap + 0.30, 0.5, cap), -0.35);
  EXPECT_DOUBLE_EQ(mars_autonomy::clampCeilingVz(cap + 0.01, -0.4, cap), -0.4);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
