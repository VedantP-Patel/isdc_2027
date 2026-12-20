// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <cmath>
#include <vector>

#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/math_projection.hpp"
#include "mars_autonomy/vision/cv_compat.hpp"

TEST(MathAndSafetyTest, QuaternionToEulerAndBodyFluRotation)
{
  double roll = 0.0, pitch = 0.0, yaw = 0.0;
  mars_autonomy::core::quatToRpy(
    0.0, 0.0, std::sin(M_PI / 4.0), std::cos(M_PI / 4.0), roll, pitch, yaw);
  EXPECT_NEAR(roll, 0.0, 1e-6);
  EXPECT_NEAR(pitch, 0.0, 1e-6);
  EXPECT_NEAR(yaw, M_PI / 2.0, 1e-6);

  double vxf = 0.0, vyl = 0.0;
  mars_autonomy::core::worldVelToBodyFlu(0.0, 2.0, M_PI / 2.0, vxf, vyl);
  EXPECT_NEAR(vxf, 2.0, 1e-6);
  EXPECT_NEAR(vyl, 0.0, 1e-6);
}

TEST(MathAndSafetyTest, NonZeroHomeDatumAndTouchdownDetector)
{
  mars_autonomy::core::HomeDatumEstimator home(4);
  home.update(1.50);
  home.update(1.52);
  home.update(1.48);
  home.update(1.50);
  EXPECT_TRUE(home.settled());
  EXPECT_NEAR(home.homeZ(), 1.50, 1e-4);
  EXPECT_NEAR(home.relZ(4.50), 3.00, 1e-4);

  mars_autonomy::core::TouchdownDetector td(0.5);
  EXPECT_FALSE(td.update(0.80, -0.5, 0.2));
  EXPECT_FALSE(td.update(0.20, -0.02, 0.3));
  EXPECT_TRUE(td.update(0.18, 0.01, 0.3));
}

TEST(MathAndSafetyTest, CeilingAndSignedValleyTerrainSafety)
{
  const double cap = mars_autonomy::core::kMaxAutoAglM;  // 7.0104 m (23 ft)
  const double min_s = 4.0 * mars_autonomy::core::kFeetToMeters;

  // Non-zero launch (home_z=1.5m) over negative valley (terrain_z=-1.2m -> surface=0.3m)
  const auto valley = mars_autonomy::core::computeSafeTargetZ(
    1.5, -1.2, 10.0 * mars_autonomy::core::kFeetToMeters, cap, min_s, false);
  EXPECT_TRUE(valley.reachable);
  EXPECT_FALSE(valley.saturated);
  EXPECT_NEAR(valley.target_odom_z_m, 0.3 + 10.0 * mars_autonomy::core::kFeetToMeters, 1e-4);

  // Raised ridge (+2.1m above home_z=1.5m): 20ft saturates cleanly to ceiling (home_z + 23ft)
  const auto ridge = mars_autonomy::core::computeSafeTargetZ(
    1.5, 2.1, 20.0 * mars_autonomy::core::kFeetToMeters, cap, min_s, false);
  EXPECT_TRUE(ridge.reachable);
  EXPECT_TRUE(ridge.saturated);
  EXPECT_NEAR(ridge.target_odom_z_m, 1.5 + cap, 1e-4);

  // Cliff (+6.2m above home_z): unreachable (< 4ft headroom)
  const auto cliff = mars_autonomy::core::computeSafeTargetZ(
    1.5, 6.2, 10.0 * mars_autonomy::core::kFeetToMeters, cap, min_s, false);
  EXPECT_FALSE(cliff.reachable);
}

TEST(MathAndSafetyTest, PixelProjections)
{
  double dxe = 0.0, dyn = 0.0;
  EXPECT_TRUE(mars_autonomy::core::downwardPixelToWorldOffset(
    160.0, 60.0, 4.0, 0.0, 320.0, 240.0, 1.047, dxe, dyn));
  EXPECT_GT(dxe, 0.5);
  EXPECT_FALSE(mars_autonomy::core::frontPixelToWorldFloor(
    160.0, 40.0, 4.0, 0.0, 0.0, 320.0, 240.0, 1.047, 15.0, dxe, dyn));
  EXPECT_TRUE(mars_autonomy::core::frontPixelToWorldFloor(
    160.0, 200.0, 4.0, 0.0, 0.0, 320.0, 240.0, 1.047, 25.0, dxe, dyn));
  EXPECT_GT(dxe, 5.0);

  // Pitch nose-down (+0.18 rad) shifts nadir center ray backward (-dx_east)
  double pitch_dxe = 0.0, pitch_dyn = 0.0;
  EXPECT_TRUE(mars_autonomy::core::downwardPixelToWorldOffset(
    160.0, 120.0, 4.0, 0.0, 320.0, 240.0, 1.047, pitch_dxe, pitch_dyn, 0.0, 0.18));
  EXPECT_LT(pitch_dxe, -0.6);
  EXPECT_NEAR(pitch_dyn, 0.0, 1e-4);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
