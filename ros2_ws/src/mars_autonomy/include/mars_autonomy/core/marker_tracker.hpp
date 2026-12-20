// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Fixed-capacity world-frame temporal persistence tracker for field markers.

#ifndef MARS_AUTONOMY__CORE__MARKER_TRACKER_HPP_
#define MARS_AUTONOMY__CORE__MARKER_TRACKER_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace mars_autonomy::core
{

struct TrackSlot
{
  bool active = false;
  int32_t id = 0;
  uint8_t kind = 0;  // 1=cone, 2=drop_ring, 3=home_pad
  double x_world = 0.0;
  double y_world = 0.0;
  double confidence = 0.0;
  int hits = 0;
  double last_seen_sec = 0.0;
};

/// Zero-allocation world marker track table with spatial association and hit confirmation.
template<size_t MaxTracks = 16>
class WorldTrackTable
{
public:
  explicit WorldTrackTable(int min_hits_confirm = 3) : min_hits_confirm_(min_hits_confirm) {}

  void setMinHitsConfirm(int min_hits) { min_hits_confirm_ = std::max(1, min_hits); }
  int minHitsConfirm() const { return min_hits_confirm_; }

  void update(uint8_t kind, double wx, double wy, double conf, double stamp_sec)
  {
    const double merge_r = (conf > 0.85) ? 1.4 : 2.4;
    int empty_idx = -1;
    int best_idx = -1;
    double best_d = 1e9;

    for (size_t i = 0; i < MaxTracks; ++i) {
      if (!slots_[i].active) {
        if (empty_idx < 0) {
          empty_idx = static_cast<int>(i);
        }
        continue;
      }
      if (slots_[i].kind != kind) {
        continue;
      }
      const double d = std::hypot(slots_[i].x_world - wx, slots_[i].y_world - wy);
      if (d < merge_r && d < best_d) {
        best_d = d;
        best_idx = static_cast<int>(i);
      }
    }

    if (best_idx >= 0) {
      TrackSlot & t = slots_[static_cast<size_t>(best_idx)];
      const double alpha = (conf > t.confidence) ? 0.55 : 0.20;
      t.x_world = t.x_world * (1.0 - alpha) + wx * alpha;
      t.y_world = t.y_world * (1.0 - alpha) + wy * alpha;
      t.confidence = std::max(t.confidence, conf);
      t.hits = std::min(100, t.hits + 1);
      t.last_seen_sec = stamp_sec;
      return;
    }

    if (empty_idx < 0) {
      empty_idx = 0;
      for (size_t i = 1; i < MaxTracks; ++i) {
        if (slots_[i].last_seen_sec < slots_[static_cast<size_t>(empty_idx)].last_seen_sec) {
          empty_idx = static_cast<int>(i);
        }
      }
    }

    TrackSlot & slot = slots_[static_cast<size_t>(empty_idx)];
    slot.active = true;
    slot.id = next_id_++;
    slot.kind = kind;
    slot.x_world = wx;
    slot.y_world = wy;
    slot.confidence = conf;
    slot.hits = (conf > 0.85) ? min_hits_confirm_ : 1;
    slot.last_seen_sec = stamp_sec;
  }

  const std::array<TrackSlot, MaxTracks> & slots() const { return slots_; }

  bool isConfirmed(const TrackSlot & slot) const
  {
    return slot.active && slot.hits >= min_hits_confirm_;
  }

  /// Drops stale unconfirmed tracks so transient front false positives do not occupy slots.
  void pruneExpired(double now_sec, double unconfirmed_ttl_sec = 6.0)
  {
    for (auto & slot : slots_) {
      if (slot.active && slot.hits < min_hits_confirm_ &&
          (now_sec - slot.last_seen_sec) > unconfirmed_ttl_sec)
      {
        slot = TrackSlot{};
      }
    }
  }

  void clear()
  {
    slots_.fill(TrackSlot{});
    next_id_ = 1;
  }

private:
  std::array<TrackSlot, MaxTracks> slots_{};
  int32_t next_id_ = 1;
  int min_hits_confirm_ = 3;
};

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__MARKER_TRACKER_HPP_
