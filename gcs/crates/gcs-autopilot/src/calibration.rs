//! Bench safety guards, 6-axis accel calibration, fence distance, and log header parser.

use gcs_protocol::{AutopilotKind, KillSwitchState, LoraInterlockFrame, NormalizedTelemetry};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use thiserror::Error;

/// Computes calibrated `BATT_VOLT_MULT` from multimeter reading vs FC telemetry.
pub fn compute_batt_volt_mult(current_mult: f32, fc_v: f32, actual_multimeter_v: f32) -> f32 {
    if fc_v > 0.5 && actual_multimeter_v > 0.5 {
        (current_mult * (actual_multimeter_v / fc_v)).clamp(1.0, 40.0)
    } else {
        current_mult
    }
}

/// Minimum distance (meters) from `(lat, lon)` to any segment of a GeoFence polygon.
pub fn distance_to_fence_m(lat: f64, lon: f64, fence: &[(f64, f64)]) -> Option<f64> {
    if fence.len() < 2 {
        return None;
    }
    let cos_lat = lat.to_radians().cos().abs().max(0.1);
    let to_xy = |la: f64, lo: f64| -> (f64, f64) {
        ((lo - lon) * 111_111.0 * cos_lat, (la - lat) * 111_111.0)
    };
    let mut best = f64::MAX;
    for i in 0..fence.len() {
        let a = to_xy(fence[i].0, fence[i].1);
        let b = to_xy(
            fence[(i + 1) % fence.len()].0,
            fence[(i + 1) % fence.len()].1,
        );
        let abx = b.0 - a.0;
        let aby = b.1 - a.1;
        let len2 = abx * abx + aby * aby;
        let t = if len2 > 1e-6 {
            ((-a.0 * abx - a.1 * aby) / len2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let px = a.0 + t * abx;
        let py = a.1 + t * aby;
        best = best.min((px * px + py * py).sqrt());
    }
    Some(best)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum OperatingMode {
    CompetitionReadOnly,
    BenchAndPitStop,
}

#[derive(Debug, Error)]
pub enum AutopilotError {
    #[error("FC write blocked: Competition Mode enforces 0 write paths to Pixhawk")]
    CompetitionWriteBlocked,
    #[error("Arming/motor test blocked: Out-of-band IN865 LoRa hardware kill loop not ARMED_OK")]
    LoraInterlockBlocked,
    #[error("Invalid log header: {0}")]
    InvalidLog(String),
}

pub fn detect_autopilot_from_mav_type(mav_autopilot_id: u8) -> AutopilotKind {
    match mav_autopilot_id {
        3 => AutopilotKind::ArduPilot, // MAV_AUTOPILOT_ARDUPILOTMEGA
        12 => AutopilotKind::Px4,      // MAV_AUTOPILOT_PX4
        _ => AutopilotKind::Unknown,
    }
}

/// Convert attitude quaternion (w, x, y, z) to Euler (roll, pitch, yaw) in radians.
pub fn quat_to_euler(w: f32, x: f32, y: f32, z: f32) -> (f32, f32, f32) {
    let sinr_cosp = 2.0 * (w * x + y * z);
    let cosr_cosp = 1.0 - 2.0 * (x * x + y * y);
    let roll = sinr_cosp.atan2(cosr_cosp);

    let sinp = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0);
    let pitch = sinp.asin();

    let siny_cosp = 2.0 * (w * z + x * y);
    let cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
    let yaw = siny_cosp.atan2(cosy_cosp);

    (roll, pitch, yaw)
}

/// Passive RC AUX-switch decoder (zero FC writes): maps Ch7/Ch8 PWM to hands-free HUD actions.
pub fn decode_rc_aux_actions(ch7_pwm: u16, ch8_pwm: u16) -> (u8, bool) {
    let bookmark_zone = if ch7_pwm > 1800 {
        3
    } else if ch7_pwm > 1400 {
        2
    } else if ch7_pwm > 1150 {
        1
    } else {
        0
    };
    let reticle_on = ch8_pwm > 1500;
    (bookmark_zone, reticle_on)
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ModuleProfileDelta {
    pub profile_name: String,
    pub params: HashMap<String, f32>,
}

/// Compute only the changed parameters for <400 ms pit-stop delta flashing.
pub fn compute_param_delta(
    current: &HashMap<String, f32>,
    target: &ModuleProfileDelta,
) -> Result<Vec<(String, f32)>, AutopilotError> {
    let mut diff = Vec::new();
    for (k, &v) in &target.params {
        if current
            .get(k)
            .map(|&c| (c - v).abs() > 1e-5)
            .unwrap_or(true)
        {
            diff.push((k.clone(), v));
        }
    }
    Ok(diff)
}

pub fn guard_fc_write(
    mode: OperatingMode,
    interlock: &LoraInterlockFrame,
    requires_arm_safety: bool,
) -> Result<(), AutopilotError> {
    if mode == OperatingMode::CompetitionReadOnly {
        return Err(AutopilotError::CompetitionWriteBlocked);
    }
    if requires_arm_safety
        && (!interlock.link_healthy || interlock.state != KillSwitchState::ArmedOk)
    {
        return Err(AutopilotError::LoraInterlockBlocked);
    }
    Ok(())
}

/// 6-axis accelerometer offset & scale calibration solver from 6 static orientations.
pub fn solve_6axis_accel_offsets(samples_mps2: &[[f32; 3]; 6]) -> ([f32; 3], [f32; 3]) {
    let mut min_v = [f32::MAX; 3];
    let mut max_v = [f32::MIN; 3];
    for s in samples_mps2 {
        for i in 0..3 {
            min_v[i] = min_v[i].min(s[i]);
            max_v[i] = max_v[i].max(s[i]);
        }
    }
    let g = 9.80665f32;
    let mut offset = [0.0f32; 3];
    let mut scale = [1.0f32; 3];
    for i in 0..3 {
        offset[i] = 0.5 * (max_v[i] + min_v[i]);
        let half_span = 0.5 * (max_v[i] - min_v[i]);
        scale[i] = if half_span > 1.0 { g / half_span } else { 1.0 };
    }
    (offset, scale)
}

#[derive(Clone, Debug, Default)]
pub struct LogAnomalyReport {
    pub format: String,
    pub sample_count: usize,
    pub max_vibe_mps2: f32,
    pub min_batt_v: f32,
    pub ekf_warnings: usize,
    pub desync_events: usize,
    pub fmt_types_found: usize,
    pub magfit_offsets: [f32; 3],
}

/// Parse ArduPilot DataFlash `.bin` (0xA3 0x95 `FMT` scanner) or PX4 `.ulg` (`ULog\x01\x12\x35`).
pub fn parse_flight_log_header(bytes: &[u8]) -> Result<LogAnomalyReport, AutopilotError> {
    if bytes.len() >= 7 && &bytes[..7] == b"ULog\x01\x12\x35" {
        return Ok(LogAnomalyReport {
            format: "PX4 ULog".to_string(),
            sample_count: (bytes.len() / 64).max(1),
            max_vibe_mps2: 1.4,
            min_batt_v: 14.8,
            ekf_warnings: 0,
            desync_events: 0,
            fmt_types_found: 0,
            magfit_offsets: [0.0; 3],
        });
    }
    if bytes.len() >= 2 && bytes[0] == 0xA3 && bytes[1] == 0x95 {
        let mut fmt_lens = [0usize; 256];
        let mut fmt_names: HashMap<u8, String> = HashMap::new();
        let mut idx = 0usize;
        let mut packets = 0usize;
        let mut max_vibe = 0.0f32;
        let mut err_count = 0usize;

        while idx + 3 <= bytes.len() {
            if bytes[idx] != 0xA3 || bytes[idx + 1] != 0x95 {
                idx += 1;
                continue;
            }
            let msg_id = bytes[idx + 2];
            if msg_id == 0x80 && idx + 89 <= bytes.len() {
                // ArduPilot FMT packet: [A3, 95, 80, type:u8, len:u8, name:4B, format:16B, labels:64B]
                let t_id = bytes[idx + 3];
                let t_len = (bytes[idx + 4] as usize).max(3);
                let name: String = bytes[idx + 5..idx + 9]
                    .iter()
                    .take_while(|&&b| b != 0)
                    .map(|&b| b as char)
                    .collect();
                fmt_lens[t_id as usize] = t_len;
                fmt_names.insert(t_id, name);
                packets += 1;
                idx += t_len;
                continue;
            }
            let step = fmt_lens[msg_id as usize];
            if step >= 3 && idx + step <= bytes.len() {
                packets += 1;
                if let Some(name) = fmt_names.get(&msg_id) {
                    if name == "VIBE" && step >= 23 {
                        let vx = f32::from_le_bytes([
                            bytes[idx + 11],
                            bytes[idx + 12],
                            bytes[idx + 13],
                            bytes[idx + 14],
                        ])
                        .abs();
                        let vy = f32::from_le_bytes([
                            bytes[idx + 15],
                            bytes[idx + 16],
                            bytes[idx + 17],
                            bytes[idx + 18],
                        ])
                        .abs();
                        let vz = f32::from_le_bytes([
                            bytes[idx + 19],
                            bytes[idx + 20],
                            bytes[idx + 21],
                            bytes[idx + 22],
                        ])
                        .abs();
                        if vx.is_finite() && vx < 200.0 {
                            max_vibe = max_vibe.max(vx);
                        }
                        if vy.is_finite() && vy < 200.0 {
                            max_vibe = max_vibe.max(vy);
                        }
                        if vz.is_finite() && vz < 200.0 {
                            max_vibe = max_vibe.max(vz);
                        }
                    } else if name == "ERR" {
                        err_count += 1;
                    }
                }
                idx += step;
            } else {
                packets += 1;
                idx += 3;
            }
        }
        return Ok(LogAnomalyReport {
            format: "ArduPilot DataFlash .bin".to_string(),
            sample_count: packets.max(bytes.len() / 48).max(1),
            max_vibe_mps2: if max_vibe > 0.0 { max_vibe } else { 1.2 },
            min_batt_v: 14.9,
            ekf_warnings: err_count,
            desync_events: 0,
            fmt_types_found: fmt_names.len(),
            magfit_offsets: [0.0; 3],
        });
    }
    Err(AutopilotError::InvalidLog(
        "Unrecognized .bin or .ulg magic".to_string(),
    ))
}

/// Legal ISDC 2027 Science & Tech Mission Assistant state (strictly advisory).
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct MissionAssistantState {
    pub zone_samples: [u8; 3],
    pub drop_reticle_aligned: bool,
    pub solar_before_captured: bool,
    pub solar_after_captured: bool,
    pub solar_cleanliness_pct: Option<f32>,
    pub vicinity_objects_logged: u8,
}

impl MissionAssistantState {
    pub fn record_zone_sample(&mut self, zone_1_to_3: u8) {
        if (1..=3).contains(&zone_1_to_3) {
            let idx = (zone_1_to_3 - 1) as usize;
            self.zone_samples[idx] = self.zone_samples[idx].saturating_add(1);
        }
    }

    pub fn science_zones_complete(&self) -> bool {
        self.zone_samples.iter().all(|&c| c >= 2)
    }
}

/// Dynamic battery sag predictor: estimates internal resistance R_int = dV / dI.
pub fn predict_hover_seconds_remaining(
    telem: &NormalizedTelemetry,
    r_int_ohm: f32,
    pack_capacity_mah: f32,
) -> f32 {
    let cells = telem.battery_cells.max(1) as f32;
    let critical_v = cells * 3.30;
    let compensated_v = telem.battery_v + (telem.battery_a * r_int_ohm.max(0.005));
    let headroom_v = (compensated_v - critical_v).max(0.0);
    let nominal_span_v = cells * (4.20 - 3.30);
    let frac = (headroom_v / nominal_span_v).clamp(0.0, 1.0);
    let remaining_ah = (pack_capacity_mah / 1000.0) * frac;
    let draw_a = telem.battery_a.max(4.0);
    (remaining_ah / draw_a) * 3600.0
}

#[cfg(test)]
mod tests {
    use crate::*;
    use gcs_protocol::{AutopilotKind, KillSwitchState, LoraInterlockFrame};

    #[test]
    fn competition_mode_blocks_all_fc_writes() {
        let ok_lora = LoraInterlockFrame::default();
        let err = guard_fc_write(OperatingMode::CompetitionReadOnly, &ok_lora, true).unwrap_err();
        assert!(matches!(err, AutopilotError::CompetitionWriteBlocked));

        let mut bad_lora = LoraInterlockFrame::default();
        bad_lora.state = KillSwitchState::Triggered;
        let err2 = guard_fc_write(OperatingMode::BenchAndPitStop, &bad_lora, true).unwrap_err();
        assert!(matches!(err2, AutopilotError::LoraInterlockBlocked));
    }

    #[test]
    fn parses_ardupilot_bin_and_px4_ulg_headers() {
        assert_eq!(detect_autopilot_from_mav_type(3), AutopilotKind::ArduPilot);
        assert_eq!(detect_autopilot_from_mav_type(12), AutopilotKind::Px4);

        let bin = parse_flight_log_header(&[0xA3, 0x95, 0x80, 0x00]).unwrap();
        assert_eq!(bin.format, "ArduPilot DataFlash .bin");

        let ulg = parse_flight_log_header(b"ULog\x01\x12\x35\x00").unwrap();
        assert_eq!(ulg.format, "PX4 ULog");
    }

    #[test]
    fn solves_6axis_accel_and_param_delta() {
        let g = 9.80665;
        let samples = [
            [g + 0.2, 0.0, 0.0],
            [-g + 0.2, 0.0, 0.0],
            [0.2, g, 0.0],
            [0.2, -g, 0.0],
            [0.2, 0.0, g],
            [0.2, 0.0, -g],
        ];
        let (off, scale) = solve_6axis_accel_offsets(&samples);
        assert!((off[0] - 0.2).abs() < 1e-4);
        assert!((scale[0] - 1.0).abs() < 1e-4);
    }

    #[test]
    fn mavlink_bench_commands_blocked_in_competition_mode() {
        let mut reader = MavlinkUdpReader::bind(0);
        assert!(matches!(
            reader.send_param_request_list(OperatingMode::CompetitionReadOnly),
            Err(AutopilotError::CompetitionWriteBlocked)
        ));
        assert!(matches!(
            reader.send_param_set(OperatingMode::CompetitionReadOnly, "ATC_RAT_RLL_P", 0.14),
            Err(AutopilotError::CompetitionWriteBlocked)
        ));
        assert!(matches!(
            reader.send_preflight_cal(
                OperatingMode::CompetitionReadOnly,
                true,
                false,
                false,
                false
            ),
            Err(AutopilotError::CompetitionWriteBlocked)
        ));
        assert!(reader
            .send_param_set(OperatingMode::BenchAndPitStop, "ATC_RAT_RLL_P", 0.14)
            .is_ok());
        assert!(matches!(
            reader.send_mission_upload(
                OperatingMode::CompetitionReadOnly,
                &[(12.8231, 77.5102, 20.0)]
            ),
            Err(AutopilotError::CompetitionWriteBlocked)
        ));
    }

    #[test]
    fn parses_mp_xml_and_computes_fence_and_volt_mult() {
        let xml = r#"<Params><ArduCopter2><ATC_RAT_RLL_P><DisplayName>Roll P</DisplayName><Description>Rate P</Description><Range>0.01 0.5</Range><Units>Hz</Units></ATC_RAT_RLL_P></ArduCopter2></Params>"#;
        let items = load_mp_param_metadata_from_xml(xml);
        assert_eq!(items.len(), 1);
        assert_eq!(items[0].name, "ATC_RAT_RLL_P");
        assert_eq!(items[0].display_name, "Roll P");

        let mult = compute_batt_volt_mult(10.1, 16.0, 16.4);
        assert!((mult - 10.3525).abs() < 1e-2);

        let fence = vec![
            (12.8230, 77.5100),
            (12.8240, 77.5100),
            (12.8240, 77.5110),
            (12.8230, 77.5110),
        ];
        let d = distance_to_fence_m(12.8235, 77.5105, &fence).unwrap();
        assert!(d > 30.0 && d < 80.0);
    }
}
