// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include <cmath>

#include "drone_common/grid_utils.hpp"
#include "drone_common/monocular_ipm.hpp"

TEST(DroneCommonGridTest, WorldGridRoundTripAndCostSampling)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.info.resolution = 0.5f;
  grid.info.width = 10;
  grid.info.height = 10;
  grid.info.origin.position.x = -2.5;
  grid.info.origin.position.y = -2.5;
  grid.data.assign(100, -1);

  int gx = 0;
  int gy = 0;
  ASSERT_TRUE(drone_common::worldToGrid(grid.info, 0.25, -1.75, gx, gy));
  EXPECT_EQ(gx, 5);
  EXPECT_EQ(gy, 1);

  const auto world_pt = drone_common::gridToWorld(grid.info, gx, gy);
  EXPECT_NEAR(world_pt.first, 0.25, 1e-6);
  EXPECT_NEAR(world_pt.second, -1.75, 1e-6);

  grid.data[static_cast<size_t>(gy) * 10 + static_cast<size_t>(gx)] = 85;
  EXPECT_EQ(drone_common::sampleGridCost(grid, 0.25, -1.75), 85);
  EXPECT_EQ(drone_common::sampleGridCost(grid, 0.0, 0.0, 12), 12);  // unknown -> fallback
  EXPECT_EQ(drone_common::sampleGridCost(grid, 50.0, 50.0, 42), 42);  // out-of-bounds -> fallback
}

TEST(DroneCommonIpmTest, FloorContactDistanceAndBearing)
{
  const double img_w = 640.0;
  const double cy = 240.0;
  const double fy = 554.3;

  // Horizon-grazing ray must return max_dist cleanly
  EXPECT_NEAR(
    drone_common::floorContactDistance(250.0, 240.0, 2.0, 0.0, 320.0, cy, fy, 0.35, 25.0),
    25.0, 1e-6);

  // Downward ray below horizon yields realistic finite metric range
  const double dist = drone_common::floorContactDistance(
    360.0, 240.0, 2.0, 0.0, 320.0, cy, fy, 0.35, 25.0);
  EXPECT_GT(dist, 5.0);
  EXPECT_LT(dist, 12.0);

  // Clipped bottom edge respects upper bound
  const double clipped = drone_common::clippedWallDistance(
    479.0, 420, 700.0, 2.0, 0.0, 320.0, cy, fy, 0.35, 25.0);
  EXPECT_GE(clipped, 1.35);
  EXPECT_LE(clipped, 5.0);

  // Bearing: pixel left of center produces positive FLU yaw bearing
  EXPECT_GT(drone_common::bearingRadFromPixelX(160.0, img_w, 1.047), 0.1);
  EXPECT_LT(drone_common::bearingRadFromPixelX(480.0, img_w, 1.047), -0.1);

  // Uphill terrain ahead must shorten floor-contact distance relative to flat ground
  const double flat_d = drone_common::floorContactDistance(
    360.0, 240.0, 2.0, 0.0, 320.0, cy, fy, 0.35, 25.0, nullptr, 0.0);
  const double uphill_d = drone_common::floorContactDistance(
    360.0, 240.0, 2.0, 0.0, 320.0, cy, fy, 0.35, 25.0, nullptr, 0.20);
  EXPECT_LT(uphill_d, flat_d);

  // Obstacle top height: 2.0m barrier at 8.0m ahead viewed from 2.5m (y_top ~ 274.6 px)
  const double obs_top = drone_common::estimateObstacleTopZ(274.6, 2.5, 8.0, 0.0, 320.0, cy, fy);
  EXPECT_NEAR(obs_top, 2.0, 0.12);
  EXPECT_NEAR(
    drone_common::estimateObstacleTopZ(4.0, 2.5, 8.0, 0.0, 320.0, cy, fy), 99.0, 1e-6);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
