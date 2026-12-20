//! MAVLink v2 UDP reader, multi-source telemetry, ADS-B, and wind state.

use crate::calibration::{
    decode_rc_aux_actions, detect_autopilot_from_mav_type, guard_fc_write, AutopilotError,
    OperatingMode,
};
use gcs_protocol::{LoraInterlockFrame, NormalizedTelemetry};
use mavlink::ardupilotmega::MavMessage;
use std::collections::{HashMap, VecDeque};
use std::io::Cursor;
use std::net::{SocketAddr, UdpSocket};
use std::time::Instant;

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
