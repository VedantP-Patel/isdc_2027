// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Zero-allocation outward rectangular spiral waypoint planner and visited-mark memory.

#ifndef MARS_AUTONOMY__CORE__SPIRAL_PLANNER_HPP_
#define MARS_AUTONOMY__CORE__SPIRAL_PLANNER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace mars_autonomy::core
{

struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

/// Pre-computes a bounded outward rectangular spiral inside [-half_span, +half_span]^2.
template<size_t MaxWps = 256>
class SpiralSearchPlanner
{
public:
  void build(double half_span_m, double lane_spacing_m)
  {
    count_ = 0;
    idx_ = 0;
    const double span = std::max(2.0, half_span_m);
    const double step = std::max(1.0, lane_spacing_m);
    double cx = 0.0;
    double cy = 0.0;
    constexpr double kDx[4] = {1.0, 0.0, -1.0, 0.0};
    constexpr double kDy[4] = {0.0, 1.0, 0.0, -1.0};
    int dir = 0;
    int seg_len = 1;
    wps_[count_++] = {0.0, 0.0};

    while (count_ < MaxWps) {
      for (int rep = 0; rep < 2 && count_ < MaxWps; ++rep) {
        const double nx = cx + kDx[dir] * (static_cast<double>(seg_len) * step);
        const double ny = cy + kDy[dir] * (static_cast<double>(seg_len) * step);
        cx = std::clamp(nx, -span, span);
        cy = std::clamp(ny, -span, span);
        wps_[count_++] = {cx, cy};
        if (std::abs(nx) > span + step && std::abs(ny) > span + step) {
          return;
        }
        dir = (dir + 1) % 4;
      }
      ++seg_len;
      if (static_cast<double>(seg_len) * step > 2.3 * span) {
        break;
      }
    }
  }

  void resetIndex() { idx_ = 0; }
  bool finished() const { return idx_ >= count_; }
  Point2D current() const { return (idx_ < count_) ? wps_[idx_] : Point2D{0.0, 0.0}; }
  void advance()
  {
    if (idx_ < count_) {
      ++idx_;
    }
  }
  size_t size() const { return count_; }
  size_t index() const { return idx_; }

private:
  std::array<Point2D, MaxWps> wps_{};
  size_t count_ = 0;
  size_t idx_ = 0;
};

/// Fixed-capacity spatial de-duplication memory for visited or skipped field markers.
template<size_t MaxMarks = 32>
class VisitedMarkMemory
{
public:
  explicit VisitedMarkMemory(double dedup_radius_m = 2.8) : dedup_radius_m_(dedup_radius_m) {}

  void setDedupRadius(double radius_m) { dedup_radius_m_ = std::max(0.5, radius_m); }

  bool isVisited(double x, double y) const
  {
    for (size_t i = 0; i < count_; ++i) {
      if (std::hypot(marks_[i].x - x, marks_[i].y - y) < dedup_radius_m_) {
        return true;
      }
    }
    return false;
  }

  bool add(double x, double y)
  {
    if (count_ >= MaxMarks) {
      return false;
    }
    marks_[count_++] = {x, y};
    return true;
  }

  void clear() { count_ = 0; }
  size_t count() const { return count_; }

private:
  std::array<Point2D, MaxMarks> marks_{};
  size_t count_ = 0;
  double dedup_radius_m_ = 2.8;
};

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__SPIRAL_PLANNER_HPP_
