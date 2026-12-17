// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0

#ifndef DRONE_COMMON__GRID_UTILS_HPP_
#define DRONE_COMMON__GRID_UTILS_HPP_

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "nav_msgs/msg/map_meta_data.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace drone_common
{

/// Convert world (wx, wy) coordinates into discrete occupancy-grid indices.
inline bool worldToGrid(
  const nav_msgs::msg::MapMetaData & info,
  double wx,
  double wy,
  int & gx,
  int & gy)
{
  if (info.resolution <= 0.0f) {
    return false;
  }
  gx = static_cast<int>(std::floor((wx - info.origin.position.x) / info.resolution));
  gy = static_cast<int>(std::floor((wy - info.origin.position.y) / info.resolution));
  return gx >= 0 && gx < static_cast<int>(info.width) &&
         gy >= 0 && gy < static_cast<int>(info.height);
}

/// Convert discrete grid coordinates (gx, gy) to cell-center world coordinates.
inline std::pair<double, double> gridToWorld(
  const nav_msgs::msg::MapMetaData & info,
  int gx,
  int gy)
{
  const double res = static_cast<double>(info.resolution);
  return {
    info.origin.position.x + (static_cast<double>(gx) + 0.5) * res,
    info.origin.position.y + (static_cast<double>(gy) + 0.5) * res
  };
}

/// Sample occupancy cost [0..100] at world (wx, wy), returning fallback_cost if OOB/unknown.
inline int8_t sampleGridCost(
  const nav_msgs::msg::OccupancyGrid & grid,
  double wx,
  double wy,
  int8_t fallback_cost = 0)
{
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(grid.info, wx, wy, gx, gy)) {
    return fallback_cost;
  }
  const size_t idx =
    static_cast<size_t>(gy) * static_cast<size_t>(grid.info.width) + static_cast<size_t>(gx);
  if (idx >= grid.data.size()) {
    return fallback_cost;
  }
  const int8_t val = grid.data[idx];
  return (val < 0) ? fallback_cost : val;
}

/// Sample continuous float value [meters] from a synchronized elevation or height layer.
inline float sampleFloatGrid(
  const nav_msgs::msg::MapMetaData & info,
  const std::vector<float> & layer,
  double wx,
  double wy,
  float fallback = 0.0f)
{
  int gx = 0;
  int gy = 0;
  if (!worldToGrid(info, wx, wy, gx, gy)) {
    return fallback;
  }
  const size_t idx =
    static_cast<size_t>(gy) * static_cast<size_t>(info.width) + static_cast<size_t>(gx);
  if (idx >= layer.size()) {
    return fallback;
  }
  return std::isfinite(layer[idx]) ? layer[idx] : fallback;
}

}  // namespace drone_common

#endif  // DRONE_COMMON__GRID_UTILS_HPP_
