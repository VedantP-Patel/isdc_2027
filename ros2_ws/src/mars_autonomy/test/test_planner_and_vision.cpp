// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>
#include <vector>

#include "mars_autonomy/core/coverage_planner.hpp"
#include "mars_autonomy/core/marker_tracker.hpp"
#include "mars_autonomy/vision/marker_classifier.hpp"
#include "mars_autonomy/vision/obstacle_flow_ttc.hpp"

TEST(PlannerAndVisionTest, PolygonCoverageHandlesNonSquareAndConcaveLShape)
{
  mars_autonomy::core::PolygonSearchPlanner<256, 16> poly;
  // Asymmetric L-shaped search area
  const std::vector<double> l_shape = {
    0.0, 0.0,
    24.0, 0.0,
    24.0, 10.0,
    10.0, 10.0,
    10.0, 22.0,
    0.0, 22.0
  };
  ASSERT_TRUE(poly.buildFromPolygon(l_shape, 4.0, 1.2));
  EXPECT_GE(poly.size(), 6U);
  EXPECT_TRUE(poly.isInside(5.0, 5.0));
  EXPECT_TRUE(poly.isInside(5.0, 18.0));
  EXPECT_FALSE(poly.isInside(18.0, 18.0));  // Concave cutout must be excluded!
}

TEST(PlannerAndVisionTest, TrackTableAndVisitedDeduplication)
{
  mars_autonomy::core::WorldTrackTable<16> table(3);
  table.update(1, 10.0, 12.0, 0.65, 1.0);
  EXPECT_FALSE(table.isConfirmed(table.slots()[0]));
  table.update(1, 10.1, 12.1, 0.65, 1.2);
  table.update(1, 10.2, 11.9, 0.65, 1.4);
  EXPECT_TRUE(table.isConfirmed(table.slots()[0]));

  // Unconfirmed low-conf track expires after TTL while confirmed track persists
  table.update(2, -5.0, -5.0, 0.65, 1.5);
  EXPECT_TRUE(table.slots()[1].active);
  table.pruneExpired(8.0, 6.0);
  EXPECT_TRUE(table.slots()[0].active);
  EXPECT_FALSE(table.slots()[1].active);

  mars_autonomy::core::VisitedMarkMemory<32> mem(2.8);
  mem.add(10.0, 12.0);
  EXPECT_TRUE(mem.isVisited(11.2, 12.8));
  EXPECT_FALSE(mem.isVisited(15.0, 12.0));
}

TEST(PlannerAndVisionTest, MarkerClassifierAndFrontFlowTtc)
{
  using mars_autonomy::vision::MarkerKind;
  EXPECT_TRUE(mars_autonomy::vision::matchPixel(250, 115, 15, MarkerKind::Cone));
  EXPECT_FALSE(mars_autonomy::vision::matchPixel(184, 112, 64, MarkerKind::Cone));
  EXPECT_TRUE(mars_autonomy::vision::matchPixel(245, 225, 200, MarkerKind::DropRing));
  EXPECT_TRUE(mars_autonomy::vision::passesNadirMetricGate(250, 18, 18, 4.27, 277.1, MarkerKind::Cone));

  // Textured synthetic frames: stationary/textured should report no looming at dt=0
  mars_autonomy::vision::ObstacleFlowTtcEstimator ttc(320, 120, 2.2);
  cv::Mat f1(120, 320, CV_8UC1, cv::Scalar(120));
  cv::randu(f1, 40, 220);
  auto out1 = ttc.update(f1, 1.0, true, 1.5);
  EXPECT_FALSE(out1.obstacle_looming);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
