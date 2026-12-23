// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "mars_autonomy/core/mission_fsm.hpp"
#include "mars_autonomy/core/wind_estimator.hpp"

TEST(MissionFsmTest, NonZeroLaunchAndObstacleDodgeAndGeofence)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.search_polygon_xy = {-15.0, -5.0, 15.0, -5.0, 15.0, 15.0, -15.0, 15.0};
  cfg.visit_drop_ring = false;

  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);
  EXPECT_GE(fsm.waypointCount(), 4U);

  // Takeoff from home_z = 1.5 m
  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5;
  in.now_sec = 0.0;
  auto out = fsm.step(in);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::TAKEOFF);
  EXPECT_GT(out.vz_cmd, 0.0);

  // Reach search alt (1.5 + 14 ft = 5.767 m)
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.now_sec = 5.0;
  out = fsm.step(in);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::SEARCH_SWEEP);

  // Cone outside polygon geofence (-30, -30) must be ignored!
  mars_autonomy::core::MarkObservation bad_mark{1, -30.0, -30.0, 0.95};
  in.marks = &bad_mark;
  in.marks_count = 1;
  in.now_sec = 5.1;
  out = fsm.step(in);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::SEARCH_SWEEP);

  // Obstacle looming left clearer (+1.0 steer_bias) should command positive left body velocity
  in.obstacle_looming = true;
  in.steer_bias = 1.0;
  in.now_sec = 5.2;
  out = fsm.step(in);
  EXPECT_GT(out.vy_body, 0.5);
  EXPECT_STREQ(out.status_text, "AVOIDING_OBSTACLE");
}

TEST(MissionFsmTest, WindEstimatorGroundGateAndConvergence)
{
  mars_autonomy::core::WindEstimator est(1.0, 12.0);
  // Ground contact (agl <= 0.8) must not corrupt wind estimate
  est.update(1.5, 0.0, 0.0, 0.0, 0.0, 0.2, 0.05);
  EXPECT_FALSE(est.hasEstimate());

  // Airborne with true wind (2.0, -1.5) m/s: odom = cmd + wind
  for (int i = 0; i < 80; ++i) {
    est.update(1.0, 0.5, 3.0, -1.0, 0.02, 3.5, 0.05);
  }
  EXPECT_TRUE(est.hasEstimate());
  EXPECT_NEAR(est.windVx(), 2.0, 0.10);
  EXPECT_NEAR(est.windVy(), -1.5, 0.10);
}

TEST(MissionFsmTest, DropOnSightWeightSheddingAndCenterPrecision)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.search_polygon_xy = {-15.0, -10.0, 15.0, -10.0, 15.0, 10.0, -15.0, 10.0};
  cfg.visit_drop_ring = true;
  cfg.drop_center_tol_m = 0.06;
  cfg.drop_hold_sec = 0.5;

  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);

  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.now_sec = 1.0;
  fsm.step(in);  // TAKEOFF -> SEARCH_SWEEP

  // Spot drop_ring while cones are still unsampled -> immediate detour to shed load!
  mars_autonomy::core::MarkObservation ring{2, 6.0, -4.0, 0.95};
  in.marks = &ring;
  in.marks_count = 1;
  in.now_sec = 1.05;
  auto out = fsm.step(in);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::CENTER_DROP_RING);
  EXPECT_FALSE(out.payload_released);

  // Off-center (0.20 m away, inside 0.30 m ring but outside 0.06 m center tol) must NOT release!
  in.odom_x = 6.20;
  in.odom_y = -4.0;
  in.odom_z = 1.5 + cfg.drop_release_agl_m;
  in.wind_vx_mps = 2.0;
  in.wind_vy_mps = 0.0;
  for (int i = 0; i < 20; ++i) {
    in.now_sec += 0.05;
    out = fsm.step(in);
    EXPECT_FALSE(out.payload_released);
  }

  // Move to ballistic upwind-compensated aim point (ring_x - k_drag * wind_vx * t_fall)
  const double t_fall = std::sqrt((2.0 * cfg.drop_release_agl_m) / 9.81);
  in.odom_x = 6.0 - cfg.wind_drag_coeff * 2.0 * t_fall;
  in.odom_y = -4.0;
  in.vx_odom = 0.0;
  in.vy_odom = 0.0;
  for (int i = 0; i < 15; ++i) {
    in.now_sec += 0.05;
    out = fsm.step(in);
  }
  EXPECT_TRUE(out.payload_released);
  EXPECT_EQ(out.saved_stills_count, 1U);
  // Resumes SEARCH_SWEEP directly for remaining cones!
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::SEARCH_SWEEP);
}

TEST(MissionFsmTest, CenterDropTimeoutAbortsWithoutReleasingOffCenter)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.search_polygon_xy = {-15.0, -10.0, 15.0, -10.0, 15.0, 10.0, -15.0, 10.0};
  cfg.visit_drop_ring = true;

  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);

  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.now_sec = 1.0;
  fsm.step(in);

  mars_autonomy::core::MarkObservation ring{2, 6.0, -4.0, 0.95};
  in.marks = &ring;
  in.marks_count = 1;
  in.now_sec = 1.05;
  fsm.step(in);  // -> CENTER_DROP_RING

  // Lose ring and sit far away (> 10 s)
  in.marks = nullptr;
  in.marks_count = 0;
  in.odom_x = 0.0;
  in.odom_y = 0.0;
  in.now_sec = 12.0;
  auto out = fsm.step(in);
  EXPECT_FALSE(out.payload_released);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::SEARCH_SWEEP);
}

TEST(MissionFsmTest, BatteryLowRtlAndAvoidHysteresisAndPolygonUpdate)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.avoid_hold_sec = 0.8;
  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);

  // Dynamic polygon update succeeds while in TAKEOFF
  EXPECT_TRUE(fsm.updateSearchPolygon({-8.0, -8.0, 8.0, -8.0, 8.0, 8.0, -8.0, 8.0}));

  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.now_sec = 1.0;
  fsm.step(in);  // -> SEARCH_SWEEP
  // Dynamic SiK polygon upload also succeeds mid-sweep, before terminal RTL_HOME
  EXPECT_TRUE(fsm.updateSearchPolygon({-5.0, -5.0, 5.0, -5.0, 5.0, 5.0, -5.0, 5.0}));

  // Avoidance hysteresis: loom at t=1.1 -> still avoiding at t=1.5 even after looming clears
  in.obstacle_looming = true;
  in.steer_bias = -1.0;
  in.now_sec = 1.1;
  auto out = fsm.step(in);
  EXPECT_STREQ(out.status_text, "AVOIDING_OBSTACLE");

  in.obstacle_looming = false;
  in.now_sec = 1.5;
  out = fsm.step(in);
  EXPECT_STREQ(out.status_text, "AVOIDING_OBSTACLE");

  // Low battery away from home triggers immediate RTL_HOME
  in.odom_x = 8.0;
  in.odom_y = 6.0;
  in.battery_low = true;
  in.now_sec = 2.2;
  out = fsm.step(in);
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::RTL_HOME);
  EXPECT_STREQ(out.status_text, "BATT_LOW_RTL");
  EXPECT_FALSE(fsm.updateSearchPolygon({-5.0, -5.0, 5.0, -5.0, 5.0, 5.0}));

  // Stale odom or stale vision triggers zero-velocity safety hold
  in.battery_low = false;
  in.odom_stale = true;
  out = fsm.step(in);
  EXPECT_STREQ(out.status_text, "ODOM_TIMEOUT_HOLD");
  EXPECT_DOUBLE_EQ(out.vx_body, 0.0);
  EXPECT_DOUBLE_EQ(out.vz_cmd, 0.0);
}

TEST(MissionFsmTest, FovLossInDropCenterClimbsToReacquire)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.search_polygon_xy = {-15.0, -10.0, 15.0, -10.0, 15.0, 10.0, -15.0, 10.0};
  cfg.visit_drop_ring = true;
  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);

  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.now_sec = 1.0;
  fsm.step(in);

  mars_autonomy::core::MarkObservation ring{2, 6.0, -4.0, 0.95};
  in.marks = &ring;
  in.marks_count = 1;
  in.now_sec = 1.05;
  fsm.step(in);  // -> CENTER_DROP_RING

  // Drop_ring lost at low altitude (1.2m AGL) after 1.5s -> climb to widen FOV!
  in.marks = nullptr;
  in.marks_count = 0;
  in.odom_x = 6.0;
  in.odom_y = -4.0;
  in.odom_z = 1.5 + 1.2;
  mars_autonomy::core::MissionOutputs out;
  for (int i = 0; i < 6; ++i) {
    in.now_sec = 2.6 + i * 0.05;
    out = fsm.step(in);
  }
  EXPECT_STREQ(out.status_text, "REACQUIRING_DROP_RING");
  EXPECT_GT(out.vz_cmd, 0.15);
  EXPECT_FALSE(out.payload_released);
}

TEST(MissionFsmTest, PixhawkGuidedDisablesWindVelocityFeedforwardWhileKeepingBallisticLead)
{
  mars_autonomy::core::MissionConfig cfg;
  cfg.target_altitudes_ft = {10.0};
  cfg.search_polygon_xy = {-15.0, -10.0, 15.0, -10.0, 15.0, 10.0, -15.0, 10.0};
  cfg.visit_drop_ring = true;
  cfg.wind_feedforward_gain = 0.0;  // Real Pixhawk GUIDED holds ground velocity via PSC
  cfg.drop_center_tol_m = 0.06;

  mars_autonomy::core::MissionControllerFsm fsm;
  fsm.configure(cfg);

  mars_autonomy::core::MissionInputs in;
  in.home_z = 1.5;
  in.odom_z = 1.5 + cfg.search_agl_m;
  in.wind_vx_mps = 4.0;
  in.wind_vy_mps = 0.0;
  in.now_sec = 1.0;
  fsm.step(in);  // -> SEARCH_SWEEP

  // Spot ring directly below drone while wind is +4.0 m/s East -> aim point MUST lead upwind
  mars_autonomy::core::MarkObservation ring{2, 6.0, -4.0, 0.95};
  in.odom_x = 6.0;
  in.odom_y = -4.0;
  in.marks = &ring;
  in.marks_count = 1;
  in.now_sec = 1.05;
  fsm.step(in);  // -> CENTER_DROP_RING
  in.odom_z = 1.5 + cfg.drop_release_agl_m;
  in.now_sec = 1.10;
  auto out = fsm.step(in);
  // Upwind aim shifts West (-vx) toward ring_x - wind_drag_coeff * wind_vx * t_fall
  EXPECT_LT(out.vx_world_cmd, -0.05);

  // Move to ballistic upwind aim point and stop: with wind_feedforward_gain=0.0, steady hover command MUST be ~0 (not -3.8!)
  const double t_fall = std::sqrt((2.0 * cfg.drop_release_agl_m) / 9.81);
  in.odom_x = 6.0 - cfg.wind_drag_coeff * 4.0 * t_fall;
  // Step just shy of drop_hold_sec (0.6s) so we stay inside CENTER_DROP_RING while zero-vel hold settles
  for (int i = 0; i < 8; ++i) {
    in.now_sec += 0.05;
    out = fsm.step(in);
  }
  EXPECT_EQ(out.phase, mars_autonomy::core::MissionPhase::CENTER_DROP_RING);
  EXPECT_NEAR(out.vx_world_cmd, 0.0, 0.05);

  // Completing drop_hold_sec releases the payload cleanly
  for (int i = 0; i < 6; ++i) {
    in.now_sec += 0.05;
    out = fsm.step(in);
  }
  EXPECT_TRUE(out.payload_released);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
