// Copyright 2026 Vedant Patel
// SPDX-License-Identifier: Apache-2.0
// Pure ROS-free MissionControllerFsm: non-zero home_z, non-square polygon sweep,
// signed valley terrain safety, front optical-flow avoidance, and velocity touchdown.

#ifndef MARS_AUTONOMY__CORE__MISSION_FSM_HPP_
#define MARS_AUTONOMY__CORE__MISSION_FSM_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "mars_autonomy/core/altitude_safety.hpp"
#include "mars_autonomy/core/coverage_planner.hpp"
#include "mars_autonomy/core/math_projection.hpp"

namespace mars_autonomy::core
{

enum class MissionPhase : uint8_t
{
  TAKEOFF = 0,
  SEARCH_SWEEP,
  APPROACH_MARK,
  CENTER_OVER_MARK,
  ALTITUDE_SAMPLE,
  SEARCH_DROP_RING,
  CENTER_DROP_RING,
  RTL_HOME,
  LAND,
  DONE
};

struct MarkObservation
{
  uint8_t kind = 0;  // 1=cone, 2=drop_ring, 3=home_pad
  double x_world = 0.0;
  double y_world = 0.0;
  double confidence = 0.0;
};

struct MissionConfig
{
  std::vector<double> target_altitudes_ft{10.0, 15.0, 20.0};
  double search_agl_m = 14.0 * kFeetToMeters;
  double drop_ring_agl_m = 6.5 * kFeetToMeters;
  double drop_release_agl_m = 4.6 * kFeetToMeters;
  double max_auto_rel_z_m = kMaxAutoAglM;
  double min_belly_clearance_m = 5.0 * kFeetToMeters;
  double min_sample_agl_m = 4.0 * kFeetToMeters;
  double cruise_speed_mps = 2.2;
  double avoid_lat_mps = 1.25;
  double avoid_hold_sec = 0.8;
  double center_tol_m = 0.30;
  double drop_center_tol_m = 0.06;
  double drop_max_vel_mps = 0.14;
  double drop_hold_sec = 0.6;
  double wind_feedforward_gain = 0.95;  // 0.95 for Gazebo kinematic relay; 0.0 for ArduCopter GUIDED velocity loop
  double wind_drag_coeff = 0.18;
  double dropper_offset_x_m = 0.0;
  double dropper_offset_y_m = 0.0;
  double sample_hold_sec = 3.0;
  double dedup_radius_m = 2.8;
  double lane_spacing_m = 4.2;
  double boundary_margin_m = 1.5;
  bool ceiling_is_local_agl = false;
  bool visit_drop_ring = true;
  std::vector<double> search_polygon_xy{};  // [x0, y0, x1, y1, ...]
};

struct MissionInputs
{
  double now_sec = 0.0;
  double dt_sec = 0.05;
  double odom_x = 0.0;
  double odom_y = 0.0;
  double odom_z = 0.0;
  double vx_odom = 0.0;
  double vy_odom = 0.0;
  double vz_odom = 0.0;
  double yaw_rad = 0.0;
  double home_z = 0.0;
  double terrain_z = 0.0;  // Signed relative to home_z (negative in valleys)
  double wind_vx_mps = 0.0;
  double wind_vy_mps = 0.0;
  bool battery_low = false;
  bool odom_stale = false;
  bool vision_stale = false;
  bool obstacle_looming = false;
  double steer_bias = 0.0;
  const MarkObservation * marks = nullptr;
  size_t marks_count = 0;
};

struct MissionOutputs
{
  MissionPhase phase = MissionPhase::TAKEOFF;
  double vx_body = 0.0;
  double vy_body = 0.0;
  double vz_cmd = 0.0;
  double yaw_rate = 0.0;
  double vx_world_cmd = 0.0;
  double vy_world_cmd = 0.0;
  uint8_t vision_mode = 0;
  size_t active_zone_idx = 0;
  double agl_m = 0.0;
  bool within_25ft_ceiling = true;
  bool drop_zone_locked = false;
  bool payload_released = false;
  bool capture_still_pulse = false;
  uint16_t saved_stills_count = 0;
  const char * phase_name = "TAKEOFF";
  const char * status_text = "SEARCH_ACTIVE";
};

class MissionControllerFsm
{
public:
  void configure(MissionConfig cfg)
  {
    cfg_ = std::move(cfg);
    const double max_ft = cfg_.max_auto_rel_z_m * kMetersToFeet;
    clampAltitudeListFt(cfg_.target_altitudes_ft, 4.0, max_ft);
    visited_.setDedupRadius(cfg_.dedup_radius_m);
    if (!planner_.buildFromPolygon(
          cfg_.search_polygon_xy, cfg_.lane_spacing_m, cfg_.boundary_margin_m))
    {
      planner_.buildRectangle(-20.0, 20.0, -20.0, 20.0, cfg_.lane_spacing_m, cfg_.boundary_margin_m);
    }
    phase_ = MissionPhase::TAKEOFF;
    zone_idx_ = 0;
    visited_.clear();
    touchdown_.reset();
    payload_released_ = false;
    drop_ring_cooldown_until_sec_ = -1.0;
    drop_hold_sec_ = 0.0;
    last_ring_seen_sec_ = 0.0;
    saved_stills_count_ = 0;
    capture_still_pulse_ = false;
    avoid_until_sec_ = -1.0;
    last_steer_bias_ = 0.0;
    status_text_ = "SEARCH_ACTIVE";
  }

  bool updateSearchPolygon(const std::vector<double> & poly_xy)
  {
    if ((phase_ != MissionPhase::TAKEOFF && phase_ != MissionPhase::SEARCH_SWEEP) || poly_xy.size() < 6) {
      return false;
    }
    cfg_.search_polygon_xy = poly_xy;
    return planner_.buildFromPolygon(
      cfg_.search_polygon_xy, cfg_.lane_spacing_m, cfg_.boundary_margin_m);
  }

  MissionOutputs step(const MissionInputs & in)
  {
    const double rel_z = in.odom_z - in.home_z;
    const double agl_m = std::max(0.0, rel_z - in.terrain_z);
    double vx_e = 0.0;
    double vy_n = 0.0;
    double vz = 0.0;
    double yaw_rate = 0.0;
    bool apply_avoidance = false;
    capture_still_pulse_ = false;

    if (in.odom_stale) {
      vx_e_cmd_ = vy_n_cmd_ = vz_cmd_ = 0.0;
      MissionOutputs out;
      out.phase = phase_;
      out.vision_mode = activeVisionMode(in);
      out.active_zone_idx = zone_idx_;
      out.agl_m = agl_m;
      out.within_25ft_ceiling = ((cfg_.ceiling_is_local_agl ? agl_m : rel_z) * kMetersToFeet) < 25.0;
      out.payload_released = payload_released_;
      out.saved_stills_count = saved_stills_count_;
      out.phase_name = phaseName();
      out.status_text = "ODOM_TIMEOUT_HOLD";
      return out;
    }

    if (in.vision_stale &&
        (phase_ == MissionPhase::SEARCH_SWEEP ||
         phase_ == MissionPhase::APPROACH_MARK ||
         phase_ == MissionPhase::CENTER_OVER_MARK ||
         phase_ == MissionPhase::SEARCH_DROP_RING ||
         phase_ == MissionPhase::CENTER_DROP_RING))
    {
      vx_e_cmd_ = vy_n_cmd_ = 0.0;
      vz_cmd_ = 0.0;
      MissionOutputs out;
      out.phase = phase_;
      out.vision_mode = activeVisionMode(in);
      out.active_zone_idx = zone_idx_;
      out.agl_m = agl_m;
      out.within_25ft_ceiling = ((cfg_.ceiling_is_local_agl ? agl_m : rel_z) * kMetersToFeet) < 25.0;
      out.payload_released = payload_released_;
      out.saved_stills_count = saved_stills_count_;
      out.phase_name = phaseName();
      out.status_text = "VISION_TIMEOUT_HOLD";
      return out;
    }

    if (in.battery_low &&
        (phase_ == MissionPhase::SEARCH_SWEEP ||
         phase_ == MissionPhase::APPROACH_MARK ||
         phase_ == MissionPhase::SEARCH_DROP_RING))
    {
      phase_ = MissionPhase::RTL_HOME;
      status_text_ = "BATT_LOW_RTL";
    }

    switch (phase_) {
      case MissionPhase::TAKEOFF:
        stepTakeoff(in, vz);
        break;
      case MissionPhase::SEARCH_SWEEP:
        stepSearch(in, vx_e, vy_n, vz, yaw_rate);
        apply_avoidance = true;
        break;
      case MissionPhase::APPROACH_MARK:
        stepApproach(in, vx_e, vy_n, vz, yaw_rate);
        apply_avoidance = true;
        break;
      case MissionPhase::CENTER_OVER_MARK:
        stepCenter(in, vx_e, vy_n, vz, yaw_rate);
        break;
      case MissionPhase::ALTITUDE_SAMPLE:
        stepSample(in, vx_e, vy_n, vz);
        break;
      case MissionPhase::SEARCH_DROP_RING:
        stepSearchDropRing(in, vx_e, vy_n, vz, yaw_rate);
        apply_avoidance = true;
        break;
      case MissionPhase::CENTER_DROP_RING:
        stepCenterDropRing(in, vx_e, vy_n, vz, yaw_rate);
        break;
      case MissionPhase::RTL_HOME:
        stepRtl(in, vx_e, vy_n, vz, yaw_rate);
        apply_avoidance = true;
        break;
      case MissionPhase::LAND:
        stepLand(in, agl_m, vx_e, vy_n, vz);
        break;
      case MissionPhase::DONE:
        break;
    }

    const double dt = std::clamp(in.dt_sec, 0.01, 0.25);
    vx_e_cmd_ = slewLimit(vx_e_cmd_, vx_e, 1.6 * dt);
    vy_n_cmd_ = slewLimit(vy_n_cmd_, vy_n, 1.6 * dt);
    vz_cmd_ = slewLimit(vz_cmd_, vz, 0.9 * dt);

    double vx_body = 0.0;
    double vy_body = 0.0;
    worldVelToBodyFlu(vx_e_cmd_, vy_n_cmd_, in.yaw_rad, vx_body, vy_body);

    if (apply_avoidance) {
      if (in.obstacle_looming) {
        avoid_until_sec_ = in.now_sec + cfg_.avoid_hold_sec;
        last_steer_bias_ = std::clamp(in.steer_bias, -1.0, 1.0);
      }
      if (in.now_sec <= avoid_until_sec_) {
        vx_body *= 0.45;
        vy_body += last_steer_bias_ * cfg_.avoid_lat_mps;
        vz_cmd_ = std::max(vz_cmd_, 0.35);
        status_text_ = "AVOIDING_OBSTACLE";
      }
    }

    const double ceiling_ref = cfg_.ceiling_is_local_agl ? agl_m : rel_z;
    const double safe_vz = clampCeilingVz(ceiling_ref, vz_cmd_, cfg_.max_auto_rel_z_m);

    MissionOutputs out;
    out.phase = phase_;
    out.vx_body = vx_body;
    out.vy_body = vy_body;
    out.vz_cmd = safe_vz;
    out.yaw_rate = yaw_rate;
    out.vx_world_cmd = vx_e_cmd_;
    out.vy_world_cmd = vy_n_cmd_;
    out.vision_mode = activeVisionMode(in);
    out.active_zone_idx = zone_idx_;
    out.agl_m = agl_m;
    out.within_25ft_ceiling = (ceiling_ref * kMetersToFeet) < 25.0;
    out.drop_zone_locked = (phase_ == MissionPhase::CENTER_DROP_RING);
    out.payload_released = payload_released_;
    out.capture_still_pulse = capture_still_pulse_;
    out.saved_stills_count = saved_stills_count_;
    out.phase_name = phaseName();
    out.status_text = status_text_;
    return out;
  }

  MissionPhase phase() const { return phase_; }
  size_t zoneIndex() const { return zone_idx_; }
  size_t waypointCount() const { return planner_.size(); }

private:
  bool findBestMark(
    const MissionInputs & in, uint8_t kind, bool require_nadir,
    double & out_x, double & out_y, double & out_score) const
  {
    if (in.marks == nullptr || in.marks_count == 0) {
      return false;
    }
    bool found = false;
    double best_metric = 1e9;
    for (size_t i = 0; i < in.marks_count; ++i) {
      const auto & m = in.marks[i];
      if (m.kind != kind || (require_nadir && m.confidence < 0.85)) {
        continue;
      }
      if (kind == 1) {
        if (visited_.isVisited(m.x_world, m.y_world) || !planner_.isInside(m.x_world, m.y_world)) {
          continue;
        }
      }
      const double dist = std::hypot(m.x_world - in.odom_x, m.y_world - in.odom_y);
      const double metric = dist - (m.confidence > 0.85 ? 2.5 : 0.0);
      if (metric < best_metric) {
        best_metric = metric;
        out_x = m.x_world;
        out_y = m.y_world;
        out_score = m.confidence;
        found = true;
      }
    }
    return found;
  }

  void flyToward(
    const MissionInputs & in, double tx, double ty, double desired_agl_m, double max_spd,
    double & vx_e, double & vy_n, double & vz_cmd, double & yaw_rate) const
  {
    const double dx = tx - in.odom_x;
    const double dy = ty - in.odom_y;
    const double dist = std::hypot(dx, dy);

    const auto safe_z = computeSafeTargetZ(
      in.home_z, in.terrain_z, desired_agl_m,
      cfg_.max_auto_rel_z_m, cfg_.min_belly_clearance_m, cfg_.ceiling_is_local_agl);
    vz_cmd = std::clamp((safe_z.target_odom_z_m - in.odom_z) * 0.90, -0.55, 0.90);

    if (dist > 1.2) {
      const double desired_yaw = std::atan2(dy, dx);
      const double yaw_err = wrapAnglePi(desired_yaw - in.yaw_rad);
      yaw_rate = std::clamp(yaw_err * 1.4, -0.75, 0.75);
      const double align = std::max(0.25, std::cos(std::min(std::abs(yaw_err), kPi * 0.5)));
      const double spd = std::min(max_spd, dist * 0.85) * align;
      vx_e = (dx / dist) * spd;
      vy_n = (dy / dist) * spd;
    } else if (dist > 0.05) {
      yaw_rate = 0.0;
      const double spd = std::min(max_spd * 0.55, dist * 0.95);
      vx_e = (dx / dist) * spd;
      vy_n = (dy / dist) * spd;
    } else {
      vx_e = vy_n = yaw_rate = 0.0;
    }
    // Wind-rejection feedforward (kinematic testbeds only; 0.0 when FCU PSC tracks ground velocity)
    if (cfg_.wind_feedforward_gain > 0.0) {
      vx_e = std::clamp(vx_e - std::clamp(in.wind_vx_mps, -3.0, 3.0) * cfg_.wind_feedforward_gain, -3.8, 3.8);
      vy_n = std::clamp(vy_n - std::clamp(in.wind_vy_mps, -3.0, 3.0) * cfg_.wind_feedforward_gain, -3.8, 3.8);
    }
  }

  void stepTakeoff(const MissionInputs & in, double & vz)
  {
    const double target_z = in.home_z + cfg_.search_agl_m;
    vz = std::clamp((target_z - in.odom_z) * 0.90, -0.4, 0.95);
    if (std::abs(in.odom_z - target_z) < 0.28) {
      phase_ = MissionPhase::SEARCH_SWEEP;
      status_text_ = "SEARCH_ACTIVE";
    }
  }

  void stepSearch(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double mx = 0.0, my = 0.0, mscore = 0.0;
    // Early weight shedding: drop package as soon as nadir drop_ring is locked
    if (cfg_.visit_drop_ring && !payload_released_ &&
        in.now_sec >= drop_ring_cooldown_until_sec_ &&
        findBestMark(in, 2, true, mx, my, mscore))
    {
      target_x_ = mx;
      target_y_ = my;
      phase_start_sec_ = in.now_sec;
      last_ring_seen_sec_ = in.now_sec;
      drop_hold_sec_ = 0.0;
      phase_ = MissionPhase::CENTER_DROP_RING;
      status_text_ = "DROP_RING_LOCKED";
      return;
    }
    if (zone_idx_ < cfg_.target_altitudes_ft.size() && findBestMark(in, 1, false, mx, my, mscore)) {
      target_x_ = mx;
      target_y_ = my;
      phase_start_sec_ = in.now_sec;
      phase_ = (mscore >= 0.85 && std::hypot(mx - in.odom_x, my - in.odom_y) < 2.5)
        ? MissionPhase::CENTER_OVER_MARK
        : MissionPhase::APPROACH_MARK;
      return;
    }
    if (planner_.finished()) {
      if (cfg_.visit_drop_ring && !payload_released_) {
        planner_.resetIndex();
        status_text_ = "SEARCHING_DROP_RING";
        phase_ = MissionPhase::SEARCH_DROP_RING;
      } else {
        status_text_ = "RETURNING_HOME";
        phase_ = MissionPhase::RTL_HOME;
      }
      return;
    }
    const auto wp = planner_.current();
    flyToward(in, wp.x, wp.y, cfg_.search_agl_m, cfg_.cruise_speed_mps, vx_e, vy_n, vz, yaw_rate);
    if (std::hypot(wp.x - in.odom_x, wp.y - in.odom_y) < 1.1) {
      planner_.advance();
    }
  }

  void stepApproach(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double mx = 0.0, my = 0.0, mscore = 0.0;
    if (findBestMark(in, 1, false, mx, my, mscore)) {
      target_x_ = mx;
      target_y_ = my;
      if (mscore >= 0.85 && std::hypot(mx - in.odom_x, my - in.odom_y) < 2.5) {
        phase_ = MissionPhase::CENTER_OVER_MARK;
        phase_start_sec_ = in.now_sec;
        return;
      }
    }
    flyToward(in, target_x_, target_y_, cfg_.search_agl_m, cfg_.cruise_speed_mps, vx_e, vy_n, vz, yaw_rate);
    if (std::hypot(target_x_ - in.odom_x, target_y_ - in.odom_y) < 1.0 ||
        (in.now_sec - phase_start_sec_) > 14.0)
    {
      visited_.add(target_x_, target_y_);
      phase_ = MissionPhase::SEARCH_SWEEP;
      status_text_ = "SEARCH_ACTIVE";
    }
  }

  void stepCenter(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double mx = 0.0, my = 0.0, mscore = 0.0;
    if (findBestMark(in, 1, true, mx, my, mscore)) {
      target_x_ = mx;
      target_y_ = my;
    }
    flyToward(in, target_x_, target_y_, cfg_.search_agl_m, 1.1, vx_e, vy_n, vz, yaw_rate);
    if (std::hypot(target_x_ - in.odom_x, target_y_ - in.odom_y) < cfg_.center_tol_m ||
        (in.now_sec - phase_start_sec_) > 8.0)
    {
      const double req_agl = cfg_.target_altitudes_ft[zone_idx_] * kFeetToMeters;
      const auto safe = computeSafeTargetZ(
        in.home_z, in.terrain_z, req_agl,
        cfg_.max_auto_rel_z_m, cfg_.min_sample_agl_m, cfg_.ceiling_is_local_agl);
      if (!safe.reachable) {
        status_text_ = "ALTITUDE_UNAVAILABLE_SKIP";
        visited_.add(target_x_, target_y_);
        ++zone_idx_;
        phase_ = (zone_idx_ < cfg_.target_altitudes_ft.size())
          ? MissionPhase::SEARCH_SWEEP
          : (cfg_.visit_drop_ring ? MissionPhase::SEARCH_DROP_RING : MissionPhase::RTL_HOME);
      } else {
        sample_target_z_ = safe.target_odom_z_m;
        status_text_ = safe.saturated ? "ALT_SATURATED_CEILING" : "SAMPLING_TARGET_ALT";
        sample_reached_ = false;
        phase_ = MissionPhase::ALTITUDE_SAMPLE;
      }
    }
  }

  void stepSample(const MissionInputs & in, double & vx_e, double & vy_n, double & vz)
  {
    const double dx = target_x_ - in.odom_x;
    const double dy = target_y_ - in.odom_y;
    const double d = std::hypot(dx, dy);
    if (d > 0.04) {
      const double spd = std::min(0.65, d * 0.8);
      vx_e = (dx / d) * spd;
      vy_n = (dy / d) * spd;
    }
    if (cfg_.wind_feedforward_gain > 0.0) {
      vx_e = std::clamp(vx_e - std::clamp(in.wind_vx_mps, -3.0, 3.0) * cfg_.wind_feedforward_gain, -3.0, 3.0);
      vy_n = std::clamp(vy_n - std::clamp(in.wind_vy_mps, -3.0, 3.0) * cfg_.wind_feedforward_gain, -3.0, 3.0);
    }
    vz = std::clamp((sample_target_z_ - in.odom_z) * 0.90, -0.55, 0.90);
    if (!sample_reached_ && std::abs(in.odom_z - sample_target_z_) < 0.25) {
      sample_reached_ = true;
      phase_start_sec_ = in.now_sec;
      capture_still_pulse_ = true;
      ++saved_stills_count_;
    }
    if (sample_reached_ && (in.now_sec - phase_start_sec_) >= cfg_.sample_hold_sec) {
      visited_.add(target_x_, target_y_);
      ++zone_idx_;
      if (zone_idx_ < cfg_.target_altitudes_ft.size()) {
        status_text_ = "SEARCH_ACTIVE";
        phase_ = MissionPhase::SEARCH_SWEEP;
      } else if (!cfg_.visit_drop_ring || payload_released_) {
        status_text_ = "RETURNING_HOME";
        phase_ = MissionPhase::RTL_HOME;
      } else {
        // Continue from current sweep waypoint instead of restarting at waypoint 0
        status_text_ = "SEARCHING_DROP_RING";
        phase_ = MissionPhase::SEARCH_DROP_RING;
      }
    }
  }

  void stepSearchDropRing(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double mx = 0.0, my = 0.0, mscore = 0.0;
    if (findBestMark(in, 2, false, mx, my, mscore)) {
      target_x_ = mx;
      target_y_ = my;
      if (mscore >= 0.85) {
        phase_start_sec_ = in.now_sec;
        last_ring_seen_sec_ = in.now_sec;
        drop_hold_sec_ = 0.0;
        phase_ = MissionPhase::CENTER_DROP_RING;
        status_text_ = "DROP_RING_LOCKED";
        return;
      }
      flyToward(in, mx, my, cfg_.search_agl_m, cfg_.cruise_speed_mps, vx_e, vy_n, vz, yaw_rate);
      return;
    }
    if (planner_.finished()) {
      status_text_ = "RETURNING_HOME";
      phase_ = MissionPhase::RTL_HOME;
      return;
    }
    const auto wp = planner_.current();
    flyToward(in, wp.x, wp.y, cfg_.search_agl_m, cfg_.cruise_speed_mps, vx_e, vy_n, vz, yaw_rate);
    if (std::hypot(wp.x - in.odom_x, wp.y - in.odom_y) < 1.1) {
      planner_.advance();
    }
  }

  void stepCenterDropRing(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double mx = 0.0, my = 0.0, mscore = 0.0;
    bool ring_visible_now = false;
    if (findBestMark(in, 2, true, mx, my, mscore)) {
      target_x_ = mx;
      target_y_ = my;
      last_ring_seen_sec_ = in.now_sec;
      ring_visible_now = true;
    } else if (findBestMark(in, 2, false, mx, my, mscore) &&
               std::hypot(mx - target_x_, my - target_y_) < 1.2)
    {
      target_x_ = mx;
      target_y_ = my;
      last_ring_seen_sec_ = in.now_sec;
      ring_visible_now = true;
    }

    // Competition IBVS/PBVS pattern: if drop_ring leaves narrow low-AGL FOV (>1.2s), freeze descent & climb to widen FOV
    const double agl_m = std::max(0.4, (in.odom_z - in.home_z) - in.terrain_z);
    if (!ring_visible_now && (in.now_sec - last_ring_seen_sec_) > 1.2) {
      const auto widen = computeSafeTargetZ(
        in.home_z, in.terrain_z, std::max(cfg_.drop_ring_agl_m, 2.2),
        cfg_.max_auto_rel_z_m, cfg_.min_sample_agl_m, cfg_.ceiling_is_local_agl);
      flyToward(in, target_x_, target_y_, widen.target_agl_m, 0.5, vx_e, vy_n, vz, yaw_rate);
      drop_hold_sec_ = std::max(0.0, drop_hold_sec_ - 2.0 * std::max(0.0, in.dt_sec));
      status_text_ = "REACQUIRING_DROP_RING";
      if ((in.now_sec - last_ring_seen_sec_) <= 10.0 && (in.now_sec - phase_start_sec_) <= 25.0) {
        return;
      }
    }

    const double t_fall = std::sqrt((2.0 * agl_m) / 9.81);
    const double lead_x = in.vx_odom * t_fall + cfg_.wind_drag_coeff * in.wind_vx_mps * t_fall;
    const double lead_y = in.vy_odom * t_fall + cfg_.wind_drag_coeff * in.wind_vy_mps * t_fall;
    const double cy = std::cos(in.yaw_rad);
    const double sy = std::sin(in.yaw_rad);
    const double drop_dx = cfg_.dropper_offset_x_m * cy - cfg_.dropper_offset_y_m * sy;
    const double drop_dy = cfg_.dropper_offset_x_m * sy + cfg_.dropper_offset_y_m * cy;

    const double aim_x = target_x_ - lead_x - drop_dx;
    const double aim_y = target_y_ - lead_y - drop_dy;

    const auto safe = computeSafeTargetZ(
      in.home_z, in.terrain_z, cfg_.drop_release_agl_m,
      cfg_.max_auto_rel_z_m, cfg_.min_sample_agl_m, cfg_.ceiling_is_local_agl);
    flyToward(in, aim_x, aim_y, safe.target_agl_m, 0.9, vx_e, vy_n, vz, yaw_rate);

    const double err = std::hypot(aim_x - in.odom_x, aim_y - in.odom_y);
    const double spd = std::hypot(in.vx_odom, in.vy_odom);
    if (err < cfg_.drop_center_tol_m &&
        std::abs(in.odom_z - safe.target_odom_z_m) < 0.22 &&
        spd < cfg_.drop_max_vel_mps)
    {
      drop_hold_sec_ += std::max(0.0, in.dt_sec);
      if (drop_hold_sec_ >= cfg_.drop_hold_sec) {
        payload_released_ = true;
        capture_still_pulse_ = true;
        ++saved_stills_count_;
        status_text_ = "PAYLOAD_RELEASED";
        if (zone_idx_ < cfg_.target_altitudes_ft.size()) {
          phase_ = MissionPhase::SEARCH_SWEEP;
        } else {
          phase_ = MissionPhase::RTL_HOME;
        }
        return;
      }
    } else {
      drop_hold_sec_ = std::max(0.0, drop_hold_sec_ - 2.0 * std::max(0.0, in.dt_sec));
    }

    // Safety abort if ring lost or unable to center: never release off-center on timeout
    if ((in.now_sec - last_ring_seen_sec_) > 10.0 || (in.now_sec - phase_start_sec_) > 25.0) {
      drop_ring_cooldown_until_sec_ = in.now_sec + 12.0;
      if (zone_idx_ < cfg_.target_altitudes_ft.size()) {
        status_text_ = "SEARCH_ACTIVE";
        phase_ = MissionPhase::SEARCH_SWEEP;
      } else {
        status_text_ = "RETURNING_HOME";
        phase_ = MissionPhase::RTL_HOME;
      }
    }
  }

  void stepRtl(
    const MissionInputs & in, double & vx_e, double & vy_n, double & vz, double & yaw_rate)
  {
    double hx = 0.0, hy = 0.0, mx = 0.0, my = 0.0, mscore = 0.0;
    if (std::hypot(in.odom_x, in.odom_y) < 4.5 && findBestMark(in, 3, true, mx, my, mscore)) {
      hx = mx;
      hy = my;
    }
    flyToward(in, hx, hy, cfg_.search_agl_m, cfg_.cruise_speed_mps, vx_e, vy_n, vz, yaw_rate);
    if (std::hypot(hx - in.odom_x, hy - in.odom_y) < 0.35) {
      target_x_ = hx;
      target_y_ = hy;
      touchdown_.reset();
      status_text_ = "LANDING_HOME";
      phase_ = MissionPhase::LAND;
    }
  }

  void stepLand(
    const MissionInputs & in, double agl_m, double & vx_e, double & vy_n, double & vz)
  {
    vx_e = std::clamp((target_x_ - in.odom_x) * 0.6, -0.4, 0.4) -
           std::clamp(in.wind_vx_mps, -2.5, 2.5) * cfg_.wind_feedforward_gain;
    vy_n = std::clamp((target_y_ - in.odom_y) * 0.6, -0.4, 0.4) -
           std::clamp(in.wind_vy_mps, -2.5, 2.5) * cfg_.wind_feedforward_gain;
    vz = -0.55;
    const double land_agl =
      (std::hypot(in.odom_x, in.odom_y) < 1.5) ? std::min(agl_m, in.odom_z - in.home_z) : agl_m;
    if (touchdown_.update(land_agl, in.vz_odom, in.dt_sec)) {
      vx_e = vy_n = vz = 0.0;
      status_text_ = "MISSION_COMPLETE";
      phase_ = MissionPhase::DONE;
    }
  }

  uint8_t activeVisionMode(const MissionInputs & in) const
  {
    switch (phase_) {
      case MissionPhase::TAKEOFF:
      case MissionPhase::ALTITUDE_SAMPLE:
      case MissionPhase::LAND:
      case MissionPhase::DONE:
        return 0;
      case MissionPhase::SEARCH_SWEEP:
      case MissionPhase::APPROACH_MARK:
        return 1;
      case MissionPhase::CENTER_OVER_MARK:
        return 2;
      case MissionPhase::SEARCH_DROP_RING:
      case MissionPhase::CENTER_DROP_RING:
        return 3;
      case MissionPhase::RTL_HOME:
        return (std::hypot(in.odom_x, in.odom_y) < 4.5) ? 4 : 0;
    }
    return 0;
  }

  const char * phaseName() const
  {
    switch (phase_) {
      case MissionPhase::TAKEOFF: return "TAKEOFF";
      case MissionPhase::SEARCH_SWEEP: return "SEARCH_SWEEP";
      case MissionPhase::APPROACH_MARK: return "APPROACH_MARK";
      case MissionPhase::CENTER_OVER_MARK: return "CENTER_OVER_MARK";
      case MissionPhase::ALTITUDE_SAMPLE: return "SAMPLE_ZONE";
      case MissionPhase::SEARCH_DROP_RING: return "SEARCH_DROP_RING";
      case MissionPhase::CENTER_DROP_RING: return "CENTER_DROP_RING";
      case MissionPhase::RTL_HOME: return "RTL_HOME";
      case MissionPhase::LAND: return "LAND";
      case MissionPhase::DONE: return "DONE";
    }
    return "IDLE";
  }

  MissionConfig cfg_{};
  PolygonSearchPlanner<256, 16> planner_{};
  VisitedMarkMemory<32> visited_{2.8};
  TouchdownDetector touchdown_{0.55};

  MissionPhase phase_ = MissionPhase::TAKEOFF;
  size_t zone_idx_ = 0;
  double target_x_ = 0.0;
  double target_y_ = 0.0;
  double sample_target_z_ = 3.048;
  bool sample_reached_ = false;
  bool payload_released_ = false;
  double drop_ring_cooldown_until_sec_ = -1.0;
  double drop_hold_sec_ = 0.0;
  double last_ring_seen_sec_ = 0.0;
  uint16_t saved_stills_count_ = 0;
  bool capture_still_pulse_ = false;
  double avoid_until_sec_ = -1.0;
  double last_steer_bias_ = 0.0;
  double phase_start_sec_ = 0.0;
  double vx_e_cmd_ = 0.0;
  double vy_n_cmd_ = 0.0;
  double vz_cmd_ = 0.0;
  const char * status_text_ = "SEARCH_ACTIVE";
};

}  // namespace mars_autonomy::core

#endif  // MARS_AUTONOMY__CORE__MISSION_FSM_HPP_
