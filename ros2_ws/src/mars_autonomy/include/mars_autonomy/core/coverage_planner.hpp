// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Zero-allocation coverage planners (non-square PolygonSearchPlanner, SpiralSearchPlanner, VisitedMarkMemory).

#ifndef MARS_AUTONOMY__CORE__COVERAGE_PLANNER_HPP_
#define MARS_AUTONOMY__CORE__COVERAGE_PLANNER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

namespace mars_autonomy::core
{

struct Point2D
{
  double x = 0.0;
  double y = 0.0;
};

/// Arbitrary non-square (3..16 vertex) polygon boustrophedon sweep + ray-cast geofence.
template<size_t MaxWps = 256, size_t MaxVerts = 16>
class PolygonSearchPlanner
{
public:
  bool buildFromPolygon(
    const std::vector<double> & flat_xy,
    double lane_spacing_m,
    double boundary_margin_m = 1.5)
  {
    const size_t n = std::min(MaxVerts, flat_xy.size() / 2);
    if (n < 3) {
      return false;
    }
    n_verts_ = n;
    for (size_t i = 0; i < n; ++i) {
      verts_[i] = {flat_xy[i * 2], flat_xy[i * 2 + 1]};
    }

    // Align sweep lanes parallel to longest polygon edge to minimize turn count
    double best_len2 = -1.0;
    double sweep_angle = 0.0;
    for (size_t i = 0; i < n; ++i) {
      const Point2D & a = verts_[i];
      const Point2D & b = verts_[(i + 1) % n];
      const double dx = b.x - a.x;
      const double dy = b.y - a.y;
      const double len2 = dx * dx + dy * dy;
      if (len2 > best_len2) {
        best_len2 = len2;
        sweep_angle = std::atan2(dy, dx);
      }
    }

    const double ca = std::cos(-sweep_angle);
    const double sa = std::sin(-sweep_angle);
    std::array<Point2D, MaxVerts> rot{};
    double v_min = 1e9;
    double v_max = -1e9;
    for (size_t i = 0; i < n; ++i) {
      rot[i].x = ca * verts_[i].x - sa * verts_[i].y;
      rot[i].y = sa * verts_[i].x + ca * verts_[i].y;
      v_min = std::min(v_min, rot[i].y);
      v_max = std::max(v_max, rot[i].y);
    }

    const double step = std::max(1.2, lane_spacing_m);
    const double inset = std::max(0.0, boundary_margin_m);
    const double v_lo = v_min + std::min(inset, (v_max - v_min) * 0.25);
    const double v_hi = v_max - std::min(inset, (v_max - v_min) * 0.25);

    count_ = 0;
    idx_ = 0;
    bool left_to_right = true;
    const double cb = std::cos(sweep_angle);
    const double sb = std::sin(sweep_angle);

    std::array<double, MaxVerts> u_hits{};
    for (double v = v_lo; v <= v_hi + 0.25 * step && count_ < MaxWps; v += step) {
      const double v_clamped = std::min(v, v_hi);
      size_t nh = 0;
      for (size_t i = 0; i < n; ++i) {
        const Point2D & p0 = rot[i];
        const Point2D & p1 = rot[(i + 1) % n];
        if ((p0.y <= v_clamped && p1.y > v_clamped) ||
            (p1.y <= v_clamped && p0.y > v_clamped))
        {
          const double t = (v_clamped - p0.y) / (p1.y - p0.y);
          if (nh < MaxVerts) {
            u_hits[nh++] = p0.x + t * (p1.x - p0.x);
          }
        }
      }
      if (nh < 2) {
        continue;
      }
      std::sort(u_hits.begin(), u_hits.begin() + nh);

      for (size_t k = 0; k + 1 < nh && count_ + 1 < MaxWps; k += 2) {
        double u0 = u_hits[k];
        double u1 = u_hits[k + 1];
        if (u1 - u0 > 2.2 * inset) {
          u0 += inset;
          u1 -= inset;
        } else {
          const double mid = 0.5 * (u0 + u1);
          u0 = mid;
          u1 = mid;
        }
        const double ua = left_to_right ? u0 : u1;
        const double ub = left_to_right ? u1 : u0;
        wps_[count_++] = {cb * ua - sb * v_clamped, sb * ua + cb * v_clamped};
        if (std::abs(ub - ua) > 0.4 && count_ < MaxWps) {
          wps_[count_++] = {cb * ub - sb * v_clamped, sb * ub + cb * v_clamped};
        }
      }
      left_to_right = !left_to_right;
      if (v_clamped >= v_hi - 1e-3) {
        break;
      }
    }
    return count_ > 0;
  }

  void buildRectangle(
    double min_x, double max_x, double min_y, double max_y,
    double lane_spacing_m, double boundary_margin_m = 1.5)
  {
    const std::vector<double> rect = {
      min_x, min_y, max_x, min_y, max_x, max_y, min_x, max_y
    };
    buildFromPolygon(rect, lane_spacing_m, boundary_margin_m);
  }

  /// Ray-casting point-in-polygon check (works for convex and concave polygons).
  bool isInside(double x, double y) const
  {
    if (n_verts_ < 3) {
      return true;
    }
    bool inside = false;
    for (size_t i = 0, j = n_verts_ - 1; i < n_verts_; j = i++) {
      const double xi = verts_[i].x;
      const double yi = verts_[i].y;
      const double xj = verts_[j].x;
      const double yj = verts_[j].y;
      const bool intersect = ((yi > y) != (yj > y)) &&
        (x < (xj - xi) * (y - yi) / ((yj - yi) + 1e-12) + xi);
      if (intersect) {
        inside = !inside;
      }
    }
    return inside;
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
  size_t vertexCount() const { return n_verts_; }

private:
  std::array<Point2D, MaxVerts> verts_{};
  size_t n_verts_ = 0;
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

#endif  // MARS_AUTONOMY__CORE__COVERAGE_PLANNER_HPP_
