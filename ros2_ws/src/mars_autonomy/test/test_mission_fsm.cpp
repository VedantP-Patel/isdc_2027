// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "mars_autonomy/core/mission_fsm.hpp"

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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
