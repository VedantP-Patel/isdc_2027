// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Lighting-invariant single-pass integer RGB/BGR marker classifier and AGL metric size gate.

#ifndef MARS_AUTONOMY__VISION__MARKER_CLASSIFIER_HPP_
#define MARS_AUTONOMY__VISION__MARKER_CLASSIFIER_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace mars_autonomy::vision
{

enum class MarkerKind : uint8_t
{
  Cone = 1,
  DropRing = 2,
  HomePad = 3
};

struct ClassifierThresholds
{
  int min_cone_r = 160;
  int min_cone_rg_diff = 60;
  int min_cone_gb_diff = 35;
  int min_ring_luma = 180;
  int max_ring_chroma = 68;
};

/// Single-pixel integer classification (avoids full-frame HSV conversion on Pi 4B/5).
inline bool matchPixel(
  int r, int g, int b, MarkerKind kind, const ClassifierThresholds & cfg = ClassifierThresholds{})
{
  switch (kind) {
    case MarkerKind::Cone:
      return r >= cfg.min_cone_r && (r - g) >= cfg.min_cone_rg_diff &&
             (g - b) >= cfg.min_cone_gb_diff && b <= (r >> 2);
    case MarkerKind::DropRing: {
      const int mn = std::min(r, std::min(g, b));
      const int mx = std::max(r, std::max(g, b));
      return mn >= cfg.min_ring_luma && (mx - mn) <= cfg.max_ring_chroma;
    }
    case MarkerKind::HomePad:
      return r >= 170 && g >= 150 && std::abs(r - g) <= 55 && b <= (r >> 2);
  }
  return false;
}

/// Rejects Martian soil tiles and noise speckles using known marker physical dimensions at est_agl.
inline bool passesNadirMetricGate(
  int area_px, int bw_px, int bh_px, double est_agl_m, double fx_px, MarkerKind kind)
{
  if (area_px < 9 || bw_px <= 1 || bh_px <= 1 || fx_px <= 1.0) {
    return false;
  }
  const double aspect = static_cast<double>(bw_px) / static_cast<double>(bh_px);
  if (aspect < 0.35 || aspect > 2.8) {
    return false;
  }
  const double size_m = static_cast<double>(std::max(bw_px, bh_px)) * (est_agl_m / fx_px);
  switch (kind) {
    case MarkerKind::Cone:
      return size_m >= 0.10 && size_m <= 0.78;
    case MarkerKind::DropRing:
      return size_m >= 0.30 && size_m <= 1.00;
    case MarkerKind::HomePad:
      return size_m >= 0.25 && size_m <= 1.45;
  }
  return false;
}

inline const char * markerLabel(MarkerKind kind)
{
  switch (kind) {
    case MarkerKind::Cone: return "cone";
    case MarkerKind::DropRing: return "drop_ring";
    case MarkerKind::HomePad: return "home_pad";
  }
  return "unknown";
}

}  // namespace mars_autonomy::vision

#endif  // MARS_AUTONOMY__VISION__MARKER_CLASSIFIER_HPP_
