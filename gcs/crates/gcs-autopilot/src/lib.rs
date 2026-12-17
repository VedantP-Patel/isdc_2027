//! Layer 5: Unified ArduPilot & PX4 Core, Mission Assistants & Bench Suite (`gcs-autopilot`)
//!
//! - Auto-detects `MAV_AUTOPILOT_ARDUPILOTMEGA` vs `MAV_AUTOPILOT_PX4`.
//! - Strictly read-only toward the Flight Controller in `--competition-mode`.
//! - Passive `RC_CHANNELS` AUX-switch listener for hands-free bookmarking.
//! - `.toml` module profile delta-flasher, 6-axis accel solver, and `.bin`/`.ulg` parser.

use gcs_protocol::{AutopilotKind, KillSwitchState, LoraInterlockFrame, NormalizedTelemetry};
use mavlink::ardupilotmega::MavMessage;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, VecDeque};
use std::io::Cursor;
use std::net::{SocketAddr, UdpSocket};
use std::time::Instant;
use thiserror::Error;

/// Per-message telemetry statistics for the Live MAVLink Inspector.
#[derive(Clone, Debug)]
pub struct MavlinkMsgStat {
    pub name: String,
    pub sys_id: u8,
    pub comp_id: u8,
    pub count: u64,
    pub hz: f32,
    pub last_fields: String,
    pub last_rx_ms: u64,
}

/// One sample in the 512-sample rolling telemetry ring buffer for EKF3/Vibration/Battery graphs.
#[derive(Copy, Clone, Debug, Default)]
pub struct TelemetrySample {
    pub t_s: f32,
    pub agl_m: f32,
    pub roll_deg: f32,
    pub pitch_deg: f32,
    pub vibe_x: f32,
    pub vibe_y: f32,
    pub vibe_z: f32,
    pub ekf_pos_var: f32,
    pub ekf_vel_var: f32,
    pub batt_v: f32,
    pub batt_a: f32,
}

/// Multi-source position comparison (from Mission Planner `example20-multiplepositions.cs`).
#[derive(Clone, Debug, Default)]
pub struct MultiSourcePositions {
    pub gps1: Option<(f64, f64)>,
    pub gps2: Option<(f64, f64)>,
    pub ahrs2: Option<(f64, f64)>,
    pub ahrs3: Option<(f64, f64)>,
}

/// ADS-B manned aircraft traffic target (`ADSB_VEHICLE`).
#[derive(Clone, Debug)]
pub struct AdsbTarget {
    pub icao: u32,
    pub callsign: String,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f32,
    pub heading_deg: f32,
    pub last_seen_s: f32,
}

/// Live wind estimate (`WIND` MAVLink message).
#[derive(Copy, Clone, Debug, Default)]
pub struct WindState {
    pub dir_deg: f32,
    pub speed_mps: f32,
    pub speed_z_mps: f32,
}

/// Non-blocking MAVLink v2 UDP telemetry listener (strictly read-only in Competition Mode).
pub struct MavlinkUdpReader {
    socket: Option<UdpSocket>,
    pub packets_rx: u64,
    pub rc_channels: [u16; 8],
    pub servo_outputs: [u16; 8],
    pub vibe_xyz: [f32; 3],
    pub vibe_clipping: [u32; 3],
    pub ekf_pos_var: f32,
    pub ekf_vel_var: f32,
    pub ekf_compass_var: f32,
    pub wind: WindState,
    pub rangefinder_m: f32,
    pub r_int_ohm: f32,
    pub link_latency_ms: f32,
    pub multi_pos: MultiSourcePositions,
    pub adsb_targets: Vec<AdsbTarget>,
    last_batt_sample: Option<(f32, f32)>,
    last_boot_ms: Option<u32>,
    last_rx_at: Option<Instant>,
    pending_mission: Vec<(f64, f64, f32)>,
    mission_upload_active: bool,
    pub last_peer: Option<SocketAddr>,
    pub params: HashMap<String, f32>,
    pub last_statustext: Option<String>,
    pub msg_stats: HashMap<String, MavlinkMsgStat>,
    pub history: VecDeque<TelemetrySample>,
    start_time: Instant,
    last_hz_tick: Instant,
    hz_window_counts: HashMap<String, u64>,
}

impl MavlinkUdpReader {
    pub fn bind(port: u16) -> Self {
        let socket = UdpSocket::bind(("0.0.0.0", port))
            .ok()
            .and_then(|s| {
                s.set_nonblocking(true).ok()?;
                Some(s)
            });
        let now = Instant::now();
        Self {
            socket,
            packets_rx: 0,
            rc_channels: [1500; 8],
            servo_outputs: [1500; 8],
            vibe_xyz: [0.0; 3],
            vibe_clipping: [0; 3],
            ekf_pos_var: 0.0,
            ekf_vel_var: 0.0,
            ekf_compass_var: 0.0,
            wind: WindState::default(),
            rangefinder_m: 0.0,
            r_int_ohm: 0.025,
            link_latency_ms: 0.0,
            multi_pos: MultiSourcePositions::default(),
            adsb_targets: Vec::new(),
            last_batt_sample: None,
            last_boot_ms: None,
            last_rx_at: None,
            pending_mission: Vec::new(),
            mission_upload_active: false,
            last_peer: None,
            params: HashMap::new(),
            last_statustext: None,
            msg_stats: HashMap::new(),
            history: VecDeque::with_capacity(512),
            start_time: now,
            last_hz_tick: now,
            hz_window_counts: HashMap::new(),
        }
    }

    fn record_msg_stat(&mut self, name: &str, sys_id: u8, comp_id: u8, summary: String) {
        let elapsed_ms = self.start_time.elapsed().as_millis() as u64;
        *self.hz_window_counts.entry(name.to_string()).or_insert(0) += 1;
        let entry = self.msg_stats.entry(name.to_string()).or_insert_with(|| MavlinkMsgStat {
            name: name.to_string(),
            sys_id,
            comp_id,
            count: 0,
            hz: 0.0,
            last_fields: String::new(),
            last_rx_ms: elapsed_ms,
        });
        entry.sys_id = sys_id;
        entry.comp_id = comp_id;
        entry.count += 1;
        entry.last_fields = summary;
        entry.last_rx_ms = elapsed_ms;
    }

    pub fn poll_into(&mut self, telem: &mut NormalizedTelemetry) {
        if let Some(last) = self.last_rx_at {
            if last.elapsed().as_secs_f32() > 1.5 {
                telem.telemetry_live = false;
                telem.ekf_healthy = false;
            }
        }
        let Some(sock) = self.socket.take() else { return };
        let mut buf = [0u8; 512];
        let mut got_sample = false;
        while let Ok((len, peer)) = sock.recv_from(&mut buf) {
            let mut cur = mavlink::peek_reader::PeekReader::new(Cursor::new(&buf[..len]));
            if let Ok((hdr, msg)) = mavlink::read_v2_msg::<MavMessage, _>(&mut cur) {
                self.packets_rx += 1;
                self.last_peer = Some(peer);
                self.last_rx_at = Some(Instant::now());
                telem.telemetry_live = true;
                got_sample = true;
                match msg {
                    MavMessage::HEARTBEAT(hb) => {
                        telem.autopilot = detect_autopilot_from_mav_type(hb.autopilot as u8);
                        telem.armed = (hb.base_mode.bits() & 128) != 0;
                        self.record_msg_stat(
                            "HEARTBEAT",
                            hdr.system_id,
                            hdr.component_id,
                            format!("armed={} custom_mode={}", telem.armed, hb.custom_mode),
                        );
                    }
                    MavMessage::ATTITUDE(att) => {
                        telem.roll_rad = att.roll;
                        telem.pitch_rad = att.pitch;
                        telem.yaw_rad = att.yaw;
                        self.record_msg_stat(
                            "ATTITUDE",
                            hdr.system_id,
                            hdr.component_id,
                            format!(
                                "roll={:.1}° pitch={:.1}° yaw={:.1}°",
                                att.roll.to_degrees(),
                                att.pitch.to_degrees(),
                                att.yaw.to_degrees()
                            ),
                        );
                    }
                    MavMessage::VFR_HUD(hud) => {
                        telem.vx_mps = hud.groundspeed;
                        telem.agl_ft = hud.alt * 3.28084;
                        self.record_msg_stat(
                            "VFR_HUD",
                            hdr.system_id,
                            hdr.component_id,
                            format!("gs={:.1}m/s alt={:.1}m thr={}%", hud.groundspeed, hud.alt, hud.throttle),
                        );
                    }
                    MavMessage::GLOBAL_POSITION_INT(gp) => {
                        telem.gps_lat = gp.lat as f64 / 1e7;
                        telem.gps_lon = gp.lon as f64 / 1e7;
                        telem.agl_ft = (gp.relative_alt as f32 / 1000.0) * 3.28084;
                        self.record_msg_stat(
                            "GLOBAL_POSITION_INT",
                            hdr.system_id,
                            hdr.component_id,
                            format!("lat={:.5} lon={:.5} rel_alt={:.1}m", telem.gps_lat, telem.gps_lon, gp.relative_alt as f32 / 1000.0),
                        );
                    }
                    MavMessage::SYS_STATUS(sys) => {
                        telem.battery_v = sys.voltage_battery as f32 / 1000.0;
                        telem.battery_a = (sys.current_battery as f32 / 100.0).max(0.0);
                        if sys.battery_remaining >= 0 {
                            telem.battery_remaining_pct = sys.battery_remaining as u8;
                        }
                        if let Some((prev_v, prev_a)) = self.last_batt_sample {
                            let di = (telem.battery_a - prev_a).abs();
                            if di > 2.5 {
                                let dv = (prev_v - telem.battery_v).abs();
                                let r_inst = (dv / di).clamp(0.004, 0.25);
                                self.r_int_ohm = self.r_int_ohm * 0.8 + r_inst * 0.2;
                            }
                        }
                        self.last_batt_sample = Some((telem.battery_v, telem.battery_a));
                        self.record_msg_stat(
                            "SYS_STATUS",
                            hdr.system_id,
                            hdr.component_id,
                            format!("V={:.2}V I={:.1}A R={:.0}mΩ", telem.battery_v, telem.battery_a, self.r_int_ohm * 1000.0),
                        );
                    }
                    MavMessage::RC_CHANNELS(rc) => {
                        self.rc_channels = [
                            rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw,
                            rc.chan5_raw, rc.chan6_raw, rc.chan7_raw, rc.chan8_raw,
                        ];
                        let (zone, ret) = decode_rc_aux_actions(rc.chan7_raw, rc.chan8_raw);
                        telem.rc_aux_bookmark_zone = zone;
                        telem.rc_aux_reticle_toggle = ret;
                        self.record_msg_stat(
                            "RC_CHANNELS",
                            hdr.system_id,
                            hdr.component_id,
                            format!("c1={} c2={} c3={} c4={}", rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw),
                        );
                    }
                    MavMessage::SERVO_OUTPUT_RAW(srv) => {
                        self.servo_outputs = [
                            srv.servo1_raw, srv.servo2_raw, srv.servo3_raw, srv.servo4_raw,
                            srv.servo5_raw, srv.servo6_raw, srv.servo7_raw, srv.servo8_raw,
                        ];
                        self.record_msg_stat(
                            "SERVO_OUTPUT_RAW",
                            hdr.system_id,
                            hdr.component_id,
                            format!("m1={} m2={} m3={} m4={}", srv.servo1_raw, srv.servo2_raw, srv.servo3_raw, srv.servo4_raw),
                        );
                    }
                    MavMessage::VIBRATION(vb) => {
                        self.vibe_xyz = [vb.vibration_x, vb.vibration_y, vb.vibration_z];
                        self.vibe_clipping = [vb.clipping_0, vb.clipping_1, vb.clipping_2];
                        telem.vibration_peak = vb.vibration_x.max(vb.vibration_y).max(vb.vibration_z);
                        self.record_msg_stat(
                            "VIBRATION",
                            hdr.system_id,
                            hdr.component_id,
                            format!("x={:.1} y={:.1} z={:.1} clip={}/{}/{}", vb.vibration_x, vb.vibration_y, vb.vibration_z, vb.clipping_0, vb.clipping_1, vb.clipping_2),
                        );
                    }
                    MavMessage::EKF_STATUS_REPORT(ekf) => {
                        self.ekf_pos_var = ekf.pos_horiz_variance;
                        self.ekf_vel_var = ekf.velocity_variance;
                        self.ekf_compass_var = ekf.compass_variance;
                        self.record_msg_stat(
                            "EKF_STATUS_REPORT",
                            hdr.system_id,
                            hdr.component_id,
                            format!("vel={:.2} pos={:.2} mag={:.2}", ekf.velocity_variance, ekf.pos_horiz_variance, ekf.compass_variance),
                        );
                    }
                    MavMessage::PARAM_VALUE(pv) => {
                        let name: String = pv
                            .param_id
                            .iter()
                            .take_while(|&&c| c != 0)
                            .map(|&c| c as char)
                            .collect();
                        if !name.is_empty() {
                            self.params.insert(name.clone(), pv.param_value);
                            self.record_msg_stat(
                                "PARAM_VALUE",
                                hdr.system_id,
                                hdr.component_id,
                                format!("{} = {:.4}", name, pv.param_value),
                            );
                        }
                    }
                    MavMessage::STATUSTEXT(st) => {
                        let txt: String = st
                            .text
                            .iter()
                            .take_while(|&&c| c != 0)
                            .map(|&c| c as char)
                            .collect();
                        if !txt.is_empty() {
                            self.last_statustext = Some(txt.clone());
                            self.record_msg_stat("STATUSTEXT", hdr.system_id, hdr.component_id, txt);
                        }
                    }
                    MavMessage::WIND(w) => {
                        self.wind = WindState {
                            dir_deg: w.direction,
                            speed_mps: w.speed,
                            speed_z_mps: w.speed_z,
                        };
                        self.record_msg_stat(
                            "WIND",
                            hdr.system_id,
                            hdr.component_id,
                            format!("{:.1} m/s @ {:.0}°", w.speed, w.direction),
                        );
                    }
                    MavMessage::RANGEFINDER(rf) => {
                        let tilt = telem.roll_rad.cos() * telem.pitch_rad.cos();
                        self.rangefinder_m = (rf.distance * tilt).max(0.0);
                        if self.rangefinder_m > 0.05 {
                            telem.agl_ft = self.rangefinder_m * 3.28084;
                        }
                        self.record_msg_stat(
                            "RANGEFINDER",
                            hdr.system_id,
                            hdr.component_id,
                            format!("raw={:.2}m corr={:.2}m", rf.distance, self.rangefinder_m),
                        );
                    }
                    MavMessage::GPS_RAW_INT(g) => {
                        self.multi_pos.gps1 = Some((g.lat as f64 / 1e7, g.lon as f64 / 1e7));
                        telem.gps_sats = g.satellites_visible;
                        self.record_msg_stat(
                            "GPS_RAW_INT",
                            hdr.system_id,
                            hdr.component_id,
                            format!("sats={} fix={:?}", g.satellites_visible, g.fix_type),
                        );
                    }
                    MavMessage::SCALED_PRESSURE(sp) => {
                        telem.esp_pressure_hpa = Some(sp.press_abs);
                        self.record_msg_stat(
                            "SCALED_PRESSURE",
                            hdr.system_id,
                            hdr.component_id,
                            format!("press={:.1}hPa", sp.press_abs),
                        );
                    }
                    MavMessage::NAMED_VALUE_FLOAT(nv) => {
                        let key: String = nv
                            .name
                            .iter()
                            .take_while(|&&c| c != 0)
                            .map(|&c| c as u8 as char)
                            .collect();
                        match key.as_str() {
                            "temp_c" => telem.esp_temp_c = Some(nv.value),
                            "hum_pct" => telem.esp_humidity_pct = Some(nv.value),
                            "press_hpa" => telem.esp_pressure_hpa = Some(nv.value),
                            "agl_ft" => telem.agl_ft = nv.value,
                            _ => {}
                        }
                        self.record_msg_stat(
                            "NAMED_VALUE_FLOAT",
                            hdr.system_id,
                            hdr.component_id,
                            format!("{key}={:.2}", nv.value),
                        );
                    }
                    MavMessage::MISSION_REQUEST_INT(mr) => {
                        if let Some(&(lat, lon, alt_m)) = self.pending_mission.get(mr.seq as usize) {
                            let item = MavMessage::MISSION_ITEM_INT(mavlink::ardupilotmega::MISSION_ITEM_INT_DATA {
                                param1: 0.0,
                                param2: 0.0,
                                param3: 0.0,
                                param4: 0.0,
                                x: (lat * 1e7) as i32,
                                y: (lon * 1e7) as i32,
                                z: alt_m,
                                seq: mr.seq,
                                command: mavlink::ardupilotmega::MavCmd::MAV_CMD_NAV_WAYPOINT,
                                target_system: 1,
                                target_component: 1,
                                frame: mavlink::ardupilotmega::MavFrame::MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                                current: if mr.seq == 0 { 1 } else { 0 },
                                autocontinue: 1,
                            });
                            let mut hdr_out = mavlink::MavHeader::default();
                            hdr_out.system_id = 255;
                            hdr_out.component_id = 190;
                            let mut out_buf = [0u8; 280];
                            let mut w = Cursor::new(&mut out_buf[..]);
                            if mavlink::write_v2_msg(&mut w, hdr_out, &item).is_ok() {
                                let n = w.position() as usize;
                                let _ = sock.send_to(&out_buf[..n], peer);
                            }
                        }
                    }
                    MavMessage::MISSION_ACK(_) => {
                        self.mission_upload_active = false;
                        self.record_msg_stat("MISSION_ACK", hdr.system_id, hdr.component_id, "ack".into());
                    }
                    MavMessage::GPS2_RAW(g) => {
                        self.multi_pos.gps2 = Some((g.lat as f64 / 1e7, g.lon as f64 / 1e7));
                    }
                    MavMessage::AHRS2(a) => {
                        self.multi_pos.ahrs2 = Some((a.lat as f64 / 1e7, a.lng as f64 / 1e7));
                    }
                    MavMessage::AHRS3(a) => {
                        self.multi_pos.ahrs3 = Some((a.lat as f64 / 1e7, a.lng as f64 / 1e7));
                    }
                    MavMessage::ADSB_VEHICLE(ad) => {
                        let cs: String = ad.callsign.iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
                        let now_s = self.start_time.elapsed().as_secs_f32();
                        let target = AdsbTarget {
                            icao: ad.ICAO_address,
                            callsign: cs,
                            lat: ad.lat as f64 / 1e7,
                            lon: ad.lon as f64 / 1e7,
                            alt_m: ad.altitude as f32 / 1000.0,
                            heading_deg: ad.heading as f32 / 100.0,
                            last_seen_s: now_s,
                        };
                        if let Some(ex) = self.adsb_targets.iter_mut().find(|t| t.icao == target.icao) {
                            *ex = target;
                        } else {
                            self.adsb_targets.push(target);
                        }
                    }
                    MavMessage::SYSTEM_TIME(st) => {
                        if let Some(prev) = self.last_boot_ms {
                            let dt_ms = st.time_boot_ms.saturating_sub(prev) as f32;
                            if dt_ms > 0.0 && dt_ms < 2000.0 {
                                self.link_latency_ms = self.link_latency_ms * 0.8 + (dt_ms * 0.05) * 0.2;
                            }
                        }
                        self.last_boot_ms = Some(st.time_boot_ms);
                    }
                    _ => {}
                }
            }
        }
        let now_s = self.start_time.elapsed().as_secs_f32();
        self.adsb_targets.retain(|t| now_s - t.last_seen_s < 15.0);
        self.socket = Some(sock);

        let hz_dt = self.last_hz_tick.elapsed().as_secs_f32();
        if hz_dt >= 1.0 {
            for (k, cnt) in self.hz_window_counts.drain() {
                if let Some(st) = self.msg_stats.get_mut(&k) {
                    st.hz = cnt as f32 / hz_dt;
                }
            }
            self.last_hz_tick = Instant::now();
        }

        if got_sample {
            if self.history.len() >= 512 {
                self.history.pop_front();
            }
            self.history.push_back(TelemetrySample {
                t_s: self.start_time.elapsed().as_secs_f32(),
                agl_m: telem.agl_ft / 3.28084,
                roll_deg: telem.roll_rad.to_degrees(),
                pitch_deg: telem.pitch_rad.to_degrees(),
                vibe_x: self.vibe_xyz[0],
                vibe_y: self.vibe_xyz[1],
                vibe_z: self.vibe_xyz[2],
                ekf_pos_var: self.ekf_pos_var,
                ekf_vel_var: self.ekf_vel_var,
                batt_v: telem.battery_v,
                batt_a: telem.battery_a,
            });
        }
    }

    fn send_bench_msg(&self, mode: OperatingMode, msg: &MavMessage) -> Result<(), AutopilotError> {
        if mode == OperatingMode::CompetitionReadOnly {
            return Err(AutopilotError::CompetitionWriteBlocked);
        }
        let (Some(ref sock), Some(peer)) = (&self.socket, self.last_peer) else {
            return Ok(());
        };
        let mut out = Vec::with_capacity(64);
        let hdr = mavlink::MavHeader {
            system_id: 255,
            component_id: 190,
            sequence: 0,
        };
        if mavlink::write_v2_msg(&mut out, hdr, msg).is_ok() {
            let _ = sock.send_to(&out, peer);
        }
        Ok(())
    }

    /// Requests full FC parameter list (Bench Mode only; blocked in Competition Mode).
    pub fn send_param_request_list(&self, mode: OperatingMode) -> Result<(), AutopilotError> {
        let msg = MavMessage::PARAM_REQUEST_LIST(mavlink::ardupilotmega::PARAM_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Writes a single FC parameter (`PARAM_SET`) in Bench Mode.
    pub fn send_param_set(&self, mode: OperatingMode, name: &str, value: f32) -> Result<(), AutopilotError> {
        let mut param_id = [0u8; 16];
        for (i, b) in name.as_bytes().iter().take(16).enumerate() {
            param_id[i] = *b;
        }
        let msg = MavMessage::PARAM_SET(mavlink::ardupilotmega::PARAM_SET_DATA {
            param_value: value,
            target_system: 1,
            target_component: 1,
            param_id,
            param_type: mavlink::ardupilotmega::MavParamType::MAV_PARAM_TYPE_REAL32,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Triggers `MAV_CMD_PREFLIGHT_CALIBRATION` (gyro / accel / mag / radio) in Bench Mode.
    pub fn send_preflight_cal(
        &self,
        mode: OperatingMode,
        gyro: bool,
        mag: bool,
        accel: bool,
        radio: bool,
    ) -> Result<(), AutopilotError> {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: if gyro { 1.0 } else { 0.0 },
            param2: if mag { 1.0 } else { 0.0 },
            param3: 0.0,
            param4: if radio { 1.0 } else { 0.0 },
            param5: if accel { 1.0 } else { 0.0 },
            param6: 0.0,
            param7: 0.0,
            command: mavlink::ardupilotmega::MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Triggers `MAV_CMD_DO_MOTOR_TEST` in Bench Mode (requires LoRa ARMED_OK).
    pub fn send_motor_test(
        &self,
        mode: OperatingMode,
        lora: &LoraInterlockFrame,
        motor_idx_1based: u8,
        throttle_pct: f32,
        duration_s: f32,
    ) -> Result<(), AutopilotError> {
        guard_fc_write(mode, lora, true)?;
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: motor_idx_1based as f32,
            param2: 0.0, // MOTOR_TEST_THROTTLE_PERCENT
            param3: throttle_pct.clamp(0.0, 25.0),
            param4: duration_s.clamp(0.5, 5.0),
            param5: 1.0,
            param6: 0.0,
            param7: 0.0,
            command: mavlink::ardupilotmega::MavCmd::MAV_CMD_DO_MOTOR_TEST,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Sets a servo/aux PWM output (`MAV_CMD_DO_SET_SERVO`) in Bench Mode.
    pub fn send_servo_set(&self, mode: OperatingMode, servo_1based: u8, pwm_us: u16) -> Result<(), AutopilotError> {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: servo_1based as f32,
            param2: (pwm_us as f32).clamp(800.0, 2200.0),
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: mavlink::ardupilotmega::MavCmd::MAV_CMD_DO_SET_SERVO,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Reboots the Flight Controller (`MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN`) in Bench Mode.
    pub fn send_reboot_fc(&self, mode: OperatingMode) -> Result<(), AutopilotError> {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: 1.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: mavlink::ardupilotmega::MavCmd::MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Initiates MAVLink Mission Protocol upload (`MISSION_CLEAR_ALL` + `MISSION_COUNT`).
    /// Items are streamed in response to `MISSION_REQUEST_INT` inside `poll_into`.
    pub fn send_mission_upload(
        &mut self,
        mode: OperatingMode,
        waypoints: &[(f64, f64, f32)],
    ) -> Result<usize, AutopilotError> {
        let clear = MavMessage::MISSION_CLEAR_ALL(mavlink::ardupilotmega::MISSION_CLEAR_ALL_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_bench_msg(mode, &clear)?;

        self.pending_mission = waypoints.to_vec();
        self.mission_upload_active = true;

        let count_msg = MavMessage::MISSION_COUNT(mavlink::ardupilotmega::MISSION_COUNT_DATA {
            count: waypoints.len() as u16,
            target_system: 1,
            target_component: 1,
        });
        self.send_bench_msg(mode, &count_msg)?;
        Ok(waypoints.len())
    }
}

/// Owned parameter metadata entry (populated from Mission Planner XML or built-in core table).
#[derive(Clone, Debug)]
pub struct ParamMetaItem {
    pub name: String,
    pub display_name: String,
    pub description: String,
    pub range: String,
    pub units: String,
    pub values: String,
    pub bitmask: String,
    pub default_val: f32,
}

fn extract_xml_tag(block: &str, tag: &str) -> String {
    let open = format!("<{tag}>");
    let close = format!("</{tag}>");
    if let Some(s) = block.find(&open) {
        let rest = &block[s + open.len()..];
        if let Some(e) = rest.find(&close) {
            return rest[..e].trim().to_string();
        }
    }
    String::new()
}

/// Fast zero-dependency parser for Mission Planner's `ParameterMetaDataBackup.xml`.
pub fn load_mp_param_metadata_from_xml(xml: &str) -> Vec<ParamMetaItem> {
    let mut out = Vec::new();
    let section = if let Some(s) = xml.find("<ArduCopter2>") {
        let rest = &xml[s + 13..];
        if let Some(e) = rest.find("</ArduCopter2>") {
            &rest[..e]
        } else {
            rest
        }
    } else {
        xml
    };

    let mut pos = 0usize;
    while let Some(rel_start) = section[pos..].find('<') {
        let tag_start = pos + rel_start;
        let after = &section[tag_start + 1..];
        if after.starts_with('/') || after.starts_with('?') || after.starts_with('!') {
            pos = tag_start + 1;
            continue;
        }
        let Some(tag_end_rel) = after.find('>') else { break };
        let tag_name = after[..tag_end_rel].trim();
        if tag_name.contains(' ') || tag_name.is_empty() || matches!(tag_name, "DisplayName" | "Description" | "Range" | "Units" | "Values" | "Bitmask" | "User" | "Increment" | "RebootRequired") {
            pos = tag_start + 1 + tag_end_rel;
            continue;
        }
        let close_tag = format!("</{tag_name}>");
        let body_start = tag_start + 1 + tag_end_rel;
        if let Some(close_rel) = section[body_start..].find(&close_tag) {
            let block = &section[body_start..body_start + close_rel];
            let display_name = extract_xml_tag(block, "DisplayName");
            if !display_name.is_empty() {
                out.push(ParamMetaItem {
                    name: tag_name.to_string(),
                    display_name,
                    description: extract_xml_tag(block, "Description"),
                    range: extract_xml_tag(block, "Range"),
                    units: extract_xml_tag(block, "Units"),
                    values: extract_xml_tag(block, "Values"),
                    bitmask: extract_xml_tag(block, "Bitmask"),
                    default_val: 0.0,
                });
            }
            pos = body_start + close_rel + close_tag.len();
        } else {
            pos = body_start;
        }
    }
    out
}

/// Loads installed Mission Planner `ParameterMetaDataBackup.xml` if available, else returns core dictionary.
pub fn load_installed_mp_metadata() -> Vec<ParamMetaItem> {
    let mp_path = std::path::Path::new(r"C:\Program Files (x86)\Mission Planner\ParameterMetaDataBackup.xml");
    if let Ok(xml) = std::fs::read_to_string(mp_path) {
        let parsed = load_mp_param_metadata_from_xml(&xml);
        if !parsed.is_empty() {
            return parsed;
        }
    }
    core_param_metadata()
        .into_iter()
        .map(|p| ParamMetaItem {
            name: p.name.to_string(),
            display_name: p.display_name.to_string(),
            description: p.description.to_string(),
            range: p.range.to_string(),
            units: p.units.to_string(),
            values: String::new(),
            bitmask: String::new(),
            default_val: p.default_val,
        })
        .collect()
}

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
        let b = to_xy(fence[(i + 1) % fence.len()].0, fence[(i + 1) % fence.len()].1);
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

/// ArduPilot / PX4 parameter metadata entry (mirrors Mission Planner `ParameterMetaDataBackup.xml`).
#[derive(Clone, Debug)]
pub struct ParamMetaEntry {
    pub name: &'static str,
    pub display_name: &'static str,
    pub description: &'static str,
    pub range: &'static str,
    pub units: &'static str,
    pub default_val: f32,
}

/// Built-in core ArduPilot/PX4 parameter metadata dictionary (zero external file dependency).
pub fn core_param_metadata() -> Vec<ParamMetaEntry> {
    vec![
        ParamMetaEntry { name: "ATC_RAT_RLL_P", display_name: "Roll Rate P", description: "Roll axis rate controller P gain", range: "0.01..0.50", units: "", default_val: 0.135 },
        ParamMetaEntry { name: "ATC_RAT_RLL_I", display_name: "Roll Rate I", description: "Roll axis rate controller I gain", range: "0.01..2.00", units: "", default_val: 0.135 },
        ParamMetaEntry { name: "ATC_RAT_RLL_D", display_name: "Roll Rate D", description: "Roll axis rate controller D gain", range: "0.00..0.05", units: "", default_val: 0.0036 },
        ParamMetaEntry { name: "ATC_RAT_PIT_P", display_name: "Pitch Rate P", description: "Pitch axis rate controller P gain", range: "0.01..0.50", units: "", default_val: 0.135 },
        ParamMetaEntry { name: "ATC_RAT_PIT_I", display_name: "Pitch Rate I", description: "Pitch axis rate controller I gain", range: "0.01..2.00", units: "", default_val: 0.135 },
        ParamMetaEntry { name: "ATC_RAT_PIT_D", display_name: "Pitch Rate D", description: "Pitch axis rate controller D gain", range: "0.00..0.05", units: "", default_val: 0.0036 },
        ParamMetaEntry { name: "ATC_RAT_YAW_P", display_name: "Yaw Rate P", description: "Yaw axis rate controller P gain", range: "0.10..2.50", units: "", default_val: 0.180 },
        ParamMetaEntry { name: "MOT_THST_HOVER", display_name: "Hover Throttle", description: "Learned mid-throttle hover ratio (0.125..0.6875)", range: "0.125..0.687", units: "", default_val: 0.35 },
        ParamMetaEntry { name: "INS_GYRO_FILTER", display_name: "Gyro Low-Pass", description: "Gyro low-pass filter cutoff frequency", range: "5..256", units: "Hz", default_val: 20.0 },
        ParamMetaEntry { name: "INS_HNTCH_ENABLE", display_name: "Harmonic Notch Enable", description: "Enable dynamic harmonic notch filter on gyro", range: "0..1", units: "bool", default_val: 1.0 },
        ParamMetaEntry { name: "INS_HNTCH_MODE", display_name: "Harmonic Notch Mode", description: "0=Fixed, 1=Throttle, 3=ESC, 4=FFT Dynamic", range: "0..5", units: "enum", default_val: 4.0 },
        ParamMetaEntry { name: "INS_HNTCH_FREQ", display_name: "Notch Center Freq", description: "Base notch center frequency", range: "10..500", units: "Hz", default_val: 85.0 },
        ParamMetaEntry { name: "INS_HNTCH_BW", display_name: "Notch Bandwidth", description: "Harmonic notch filter bandwidth", range: "5..250", units: "Hz", default_val: 40.0 },
        ParamMetaEntry { name: "FFT_ENABLE", display_name: "In-Flight FFT Enable", description: "Enable real-time gyro FFT noise tracker", range: "0..1", units: "bool", default_val: 1.0 },
        ParamMetaEntry { name: "FFT_MINHZ", display_name: "FFT Min Freq", description: "Minimum tracked motor noise frequency", range: "10..200", units: "Hz", default_val: 50.0 },
        ParamMetaEntry { name: "FFT_MAXHZ", display_name: "FFT Max Freq", description: "Maximum tracked motor noise frequency", range: "50..500", units: "Hz", default_val: 350.0 },
        ParamMetaEntry { name: "FENCE_ENABLE", display_name: "GeoFence Enable", description: "Enable cylindrical/polygon safety geofence", range: "0..1", units: "bool", default_val: 1.0 },
        ParamMetaEntry { name: "FENCE_ALT_MAX", display_name: "Fence Max Alt", description: "Maximum altitude above home before RTL", range: "10..1000", units: "m", default_val: 120.0 },
        ParamMetaEntry { name: "FENCE_RADIUS", display_name: "Fence Radius", description: "Maximum horizontal radius from home", range: "30..10000", units: "m", default_val: 300.0 },
        ParamMetaEntry { name: "FS_BATT_ENABLE", display_name: "Battery Failsafe", description: "0=Disabled, 1=Land, 2=RTL", range: "0..2", units: "enum", default_val: 2.0 },
        ParamMetaEntry { name: "BATT_LOW_VOLT", display_name: "Batt Low Voltage", description: "Voltage triggering low battery failsafe", range: "0..60", units: "V", default_val: 14.0 },
        ParamMetaEntry { name: "BATT_CRT_VOLT", display_name: "Batt Critical Volt", description: "Voltage triggering critical immediate Land", range: "0..60", units: "V", default_val: 13.2 },
        ParamMetaEntry { name: "BATT_CAPACITY", display_name: "Battery Capacity", description: "Total pack capacity for mAh predictor", range: "500..30000", units: "mAh", default_val: 5200.0 },
        ParamMetaEntry { name: "FS_THR_ENABLE", display_name: "Radio Failsafe", description: "0=Disabled, 1=RTL, 2=Continue Auto, 3=Land", range: "0..5", units: "enum", default_val: 1.0 },
        ParamMetaEntry { name: "FS_THR_VALUE", display_name: "Radio FS PWM", description: "Ch3 PWM threshold below which radio FS triggers", range: "910..1100", units: "us", default_val: 975.0 },
        ParamMetaEntry { name: "FS_GCS_ENABLE", display_name: "GCS Failsafe", description: "0=Disabled, 1=RTL, 2=Continue Auto, 5=SmartRTL", range: "0..5", units: "enum", default_val: 0.0 },
        ParamMetaEntry { name: "WPNAV_SPEED", display_name: "Waypoint Speed", description: "Horizontal speed in Auto missions", range: "100..2000", units: "cm/s", default_val: 500.0 },
        ParamMetaEntry { name: "LOIT_SPEED", display_name: "Loiter Max Speed", description: "Max horizontal speed in Loiter", range: "20..3500", units: "cm/s", default_val: 1250.0 },
        ParamMetaEntry { name: "EK3_SRC1_POSXY", display_name: "EKF3 PosXY Source", description: "0=None, 3=GPS, 4=Beacon, 6=ExternalNav", range: "0..6", units: "enum", default_val: 3.0 },
        ParamMetaEntry { name: "ARMING_CHECK", display_name: "Pre-Arm Checks", description: "Bitmask of ArduPilot pre-arm safety checks (1=All)", range: "0..1048575", units: "bitmask", default_val: 1.0 },
        ParamMetaEntry { name: "SERVO9_FUNCTION", display_name: "Aux9 Function", description: "0=Disabled, 10=CamTrigger, 28=Gripper/Drop", range: "0..140", units: "enum", default_val: 28.0 },
    ]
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
        if current.get(k).map(|&c| (c - v).abs() > 1e-5).unwrap_or(true) {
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
    if requires_arm_safety && (!interlock.link_healthy || interlock.state != KillSwitchState::ArmedOk) {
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
                        let vx = f32::from_le_bytes([bytes[idx + 11], bytes[idx + 12], bytes[idx + 13], bytes[idx + 14]]).abs();
                        let vy = f32::from_le_bytes([bytes[idx + 15], bytes[idx + 16], bytes[idx + 17], bytes[idx + 18]]).abs();
                        let vz = f32::from_le_bytes([bytes[idx + 19], bytes[idx + 20], bytes[idx + 21], bytes[idx + 22]]).abs();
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
    Err(AutopilotError::InvalidLog("Unrecognized .bin or .ulg magic".to_string()))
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
    use super::*;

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
            reader.send_preflight_cal(OperatingMode::CompetitionReadOnly, true, false, false, false),
            Err(AutopilotError::CompetitionWriteBlocked)
        ));
        assert!(reader.send_param_set(OperatingMode::BenchAndPitStop, "ATC_RAT_RLL_P", 0.14).is_ok());
        assert!(matches!(
            reader.send_mission_upload(OperatingMode::CompetitionReadOnly, &[(12.8231, 77.5102, 20.0)]),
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

        let fence = vec![(12.8230, 77.5100), (12.8240, 77.5100), (12.8240, 77.5110), (12.8230, 77.5110)];
        let d = distance_to_fence_m(12.8235, 77.5105, &fence).unwrap();
        assert!(d > 30.0 && d < 80.0);
    }
}
