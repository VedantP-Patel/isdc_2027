// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#include <gtest/gtest.h>

#include "mars_autonomy/core/spiral_planner.hpp"
#include "mars_autonomy/core/track_table.hpp"
#include "mars_autonomy/vision/marker_classifier.hpp"

TEST(MarsAutonomyCoreTest, SpiralSearchCoversBoundsAndAdvancesCleanly)
{
  mars_autonomy::core::SpiralSearchPlanner<256> planner;
  planner.build(21.0, 4.2);
  EXPECT_GT(planner.size(), 10U);
  EXPECT_FALSE(planner.finished());
  EXPECT_DOUBLE_EQ(planner.current().x, 0.0);
  EXPECT_DOUBLE_EQ(planner.current().y, 0.0);

  while (!planner.finished()) {
    const auto wp = planner.current();
    EXPECT_LE(std::abs(wp.x), 21.0 + 1e-6);
    EXPECT_LE(std::abs(wp.y), 21.0 + 1e-6);
    planner.advance();
  }
  EXPECT_TRUE(planner.finished());
}

TEST(MarsAutonomyCoreTest, VisitedMarkMemoryDeduplicatesWithinRadius)
{
  mars_autonomy::core::VisitedMarkMemory<32> mem(2.8);
  EXPECT_TRUE(mem.add(10.0, 12.0));
  EXPECT_TRUE(mem.isVisited(10.0, 12.0));
  EXPECT_TRUE(mem.isVisited(11.5, 13.0));   // dist ~1.80m < 2.8m
  EXPECT_FALSE(mem.isVisited(14.0, 12.0));  // dist = 4.0m >= 2.8m
  EXPECT_EQ(mem.count(), 1U);
}

TEST(MarsAutonomyCoreTest, TrackTableConfirmsAfterMinHits)
{
  mars_autonomy::core::WorldTrackTable<16> table(3);
  // Front camera cues (conf=0.65) require 3 hits before confirmation
  table.update(1, 10.0, 12.0, 0.65, 1.0);
  EXPECT_FALSE(table.isConfirmed(table.slots()[0]));
  table.update(1, 10.1, 12.1, 0.65, 1.2);
  EXPECT_FALSE(table.isConfirmed(table.slots()[0]));
  table.update(1, 10.2, 11.9, 0.65, 1.4);
  EXPECT_TRUE(table.isConfirmed(table.slots()[0]));

  // Downward high-confidence lock (conf=0.95) confirms immediately
  table.update(2, 9.25, -11.95, 0.95, 2.0);
  EXPECT_TRUE(table.isConfirmed(table.slots()[1]));
}

TEST(MarsAutonomyVisionTest, ClassifierIsolatesConesAndRejectsMartianSoil)
{
  using mars_autonomy::vision::MarkerKind;
  using mars_autonomy::vision::matchPixel;
  using mars_autonomy::vision::passesNadirMetricGate;

  // Bright orange cone (R=250, G=115, B=15)
  EXPECT_TRUE(matchPixel(250, 115, 15, MarkerKind::Cone));
  // Martian ochre_sand (R=184, G=112, B=64) & rust_regolith (R=158, G=79, B=48) must be rejected
  EXPECT_FALSE(matchPixel(184, 112, 64, MarkerKind::Cone));
  EXPECT_FALSE(matchPixel(158, 79, 48, MarkerKind::Cone));

  // White drop ring under warm sunlight (R=245, G=225, B=200)
  EXPECT_TRUE(matchPixel(245, 225, 200, MarkerKind::DropRing));
  EXPECT_FALSE(matchPixel(250, 115, 15, MarkerKind::DropRing));

  // Yellow H Home pad (R=240, G=215, B=25)
  EXPECT_TRUE(matchPixel(240, 215, 25, MarkerKind::HomePad));

  // Metric gate: 18 px cone at 4.27 m AGL (fx=277) -> 0.277 m (accept); 150 px soil tile -> 2.3 m (reject)
  EXPECT_TRUE(passesNadirMetricGate(250, 18, 18, 4.27, 277.1, MarkerKind::Cone));
  EXPECT_FALSE(passesNadirMetricGate(20000, 150, 150, 4.27, 277.1, MarkerKind::Cone));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
