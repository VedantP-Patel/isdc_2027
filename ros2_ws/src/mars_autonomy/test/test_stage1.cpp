// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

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

TEST(MarsAutonomyCompatTest, WrapAngleAndSlewLimit)
{
  EXPECT_NEAR(mars_autonomy::wrapAnglePi(3.0 * M_PI), M_PI, 1e-6);
  EXPECT_NEAR(mars_autonomy::wrapAnglePi(-1.5 * M_PI), 0.5 * M_PI, 1e-6);
  EXPECT_DOUBLE_EQ(mars_autonomy::slewLimit(1.0, 2.5, 0.2), 1.2);
  EXPECT_DOUBLE_EQ(mars_autonomy::slewLimit(1.0, -2.5, 0.2), 0.8);
  EXPECT_DOUBLE_EQ(mars_autonomy::slewLimit(1.0, 1.1, 0.2), 1.1);
}

TEST(MarsAutonomyCompatTest, WorldVelToBodyFluRotation)
{
  double vxf = 0.0, vyl = 0.0;
  // Facing North (+pi/2): moving North (vy_north=2.0) -> forward +2.0
  mars_autonomy::worldVelToBodyFlu(0.0, 2.0, M_PI / 2.0, vxf, vyl);
  EXPECT_NEAR(vxf, 2.0, 1e-6);
  EXPECT_NEAR(vyl, 0.0, 1e-6);

  // Facing East (0): moving North -> body left (+2.0)
  mars_autonomy::worldVelToBodyFlu(0.0, 2.0, 0.0, vxf, vyl);
  EXPECT_NEAR(vxf, 0.0, 1e-6);
  EXPECT_NEAR(vyl, 2.0, 1e-6);
}

TEST(MarsAutonomyCompatTest, DownwardAndFrontPixelProjection)
{
  double dxe = 0.0, dyn = 0.0;
  // Facing East (yaw=0): target above center in downward image (v < cy) is ahead (+East)
  EXPECT_TRUE(mars_autonomy::downwardPixelToWorldOffset(160.0, 60.0, 4.0, 0.0, 320.0, 240.0, 1.047, dxe, dyn));
  EXPECT_GT(dxe, 0.5);
  EXPECT_NEAR(dyn, 0.0, 1e-6);

  // Target left of center (u < cx) while facing East is +North (body +Y)
  EXPECT_TRUE(mars_autonomy::downwardPixelToWorldOffset(80.0, 120.0, 4.0, 0.0, 320.0, 240.0, 1.047, dxe, dyn));
  EXPECT_NEAR(dxe, 0.0, 1e-6);
  EXPECT_GT(dyn, 0.5);

  // Front camera sky pixel should fail floor projection; ground pixel should project forward
  EXPECT_FALSE(mars_autonomy::frontPixelToWorldFloor(160.0, 40.0, 4.0, 0.0, 0.0, 320.0, 240.0, 1.047, 15.0, dxe, dyn));
  EXPECT_TRUE(mars_autonomy::frontPixelToWorldFloor(160.0, 200.0, 4.0, 0.0, 0.0, 320.0, 240.0, 1.047, 25.0, dxe, dyn));
  EXPECT_GT(dxe, 5.0);
  EXPECT_NEAR(dyn, 0.0, 1e-6);
}

TEST(MarsAutonomyCompatTest, AltitudeListClampAndRaisedTerrainSafety)
{
  std::vector<double> alts = {2.0, 10.0, 24.5, 30.0};
  mars_autonomy::clampAltitudeListFt(alts, 4.0, 23.0);
  EXPECT_DOUBLE_EQ(alts[0], 4.0);
  EXPECT_DOUBLE_EQ(alts[1], 10.0);
  EXPECT_DOUBLE_EQ(alts[2], 23.0);
  EXPECT_DOUBLE_EQ(alts[3], 23.0);

  const double cap = mars_autonomy::kMaxAutoAglM;  // 7.0104 m (23 ft)
  const double min_sample = 4.0 * mars_autonomy::kFeetToMeters;

  // Flat terrain: 15 ft requested -> 15 ft reachable without saturation
  const auto flat = mars_autonomy::computeSafeTargetZ(0.0, 15.0 * mars_autonomy::kFeetToMeters, cap, min_sample, false);
  EXPECT_TRUE(flat.reachable);
  EXPECT_FALSE(flat.saturated);
  EXPECT_NEAR(flat.target_odom_z_m, 15.0 * mars_autonomy::kFeetToMeters, 1e-4);

  // Raised hill (+2.10 m = 6.9 ft): requesting 20 ft AGL -> saturates cleanly to ceiling (16.1 ft local AGL)
  const auto hill = mars_autonomy::computeSafeTargetZ(2.10, 20.0 * mars_autonomy::kFeetToMeters, cap, min_sample, false);
  EXPECT_TRUE(hill.reachable);
  EXPECT_TRUE(hill.saturated);
  EXPECT_NEAR(hill.target_odom_z_m, cap, 1e-4);
  EXPECT_NEAR(hill.target_agl_m, cap - 2.10, 1e-4);

  // Tall cliff (+6.10 m = 20.0 ft): leaves only 3.0 ft < 4.0 ft minimum sample -> unreachable (skip safely)
  const auto cliff = mars_autonomy::computeSafeTargetZ(6.10, 10.0 * mars_autonomy::kFeetToMeters, cap, min_sample, false);
  EXPECT_FALSE(cliff.reachable);
  EXPECT_TRUE(cliff.saturated);

  // Terrain-relative mode: rises with hill when ceiling_is_local_agl=true
  const auto local_mode = mars_autonomy::computeSafeTargetZ(2.10, 20.0 * mars_autonomy::kFeetToMeters, cap, min_sample, true);
  EXPECT_TRUE(local_mode.reachable);
  EXPECT_FALSE(local_mode.saturated);
  EXPECT_NEAR(local_mode.target_odom_z_m, 2.10 + 20.0 * mars_autonomy::kFeetToMeters, 1e-4);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
