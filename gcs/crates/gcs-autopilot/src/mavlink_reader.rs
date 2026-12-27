//! MAVLink v1/v2 multi-transport reader (UDP, Serial COM/USB, TCP Client, & Zero-Click AUTO),
//! SiK `RADIO_STATUS` RF health, adaptive stream rates, wind state, and multi-source telemetry.

use crate::calibration::{
    decode_rc_aux_actions, detect_autopilot_from_mav_type, guard_fc_write, parse_flight_log_header,
    AutopilotError, OperatingMode,
};
use gcs_protocol::{KillSwitchState, LoraInterlockFrame, NormalizedTelemetry};
use mavlink::ardupilotmega::{
    MagCalStatus, MavAutopilot, MavCmd, MavDataStream, MavMessage, MavModeFlag, MavState, MavType,
};
use std::collections::{HashMap, VecDeque};
use std::io::{Cursor, ErrorKind, Read, Write};
use std::net::{SocketAddr, TcpStream, ToSocketAddrs, UdpSocket};
use std::time::{Duration, Instant};

/// Standard MAVLink / Pixhawk / SiK UART baud rates supported out of the box.
pub const STANDARD_BAUDS: &[u32] =
    &[57_600, 115_200, 921_600, 460_800, 230_400, 38_400, 19_200, 9_600, 500_000, 1_000_000, 1_500_000];

/// Embedded self-contained ArduPilot Lua driver for external I2C BME280/BMP280.
pub const BME280_LUA_SCRIPT: &str = include_str!("../assets/bme280_atmo.lua");

const MAVFTP_OP_TERMINATE_SESSION: u8 = 1;
const MAVFTP_OP_RESET_SESSIONS: u8 = 2;
const MAVFTP_OP_CREATE_FILE: u8 = 6;
const MAVFTP_OP_WRITE_FILE: u8 = 7;
const MAVFTP_OP_CREATE_DIRECTORY: u8 = 9;
const MAVFTP_OP_ACK: u8 = 128;
const MAVFTP_OP_NAK: u8 = 129;

/// Progress & safety state for 1-click MAVFTP Lua script deployment onto Pixhawk SD.
#[derive(Clone, Debug, Default)]
pub struct MavFtpUploadStatus {
    pub active: bool,
    pub completed: bool,
    pub failed: bool,
    pub stage: String,
    pub bytes_written: usize,
    pub total_bytes: usize,
    pub backup_path: Option<String>,
    pub error: Option<String>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum MavFtpStage {
    Idle,
    ResetSessions,
    MkdirApm,
    MkdirScripts,
    CreateFile,
    WriteChunks,
    TerminateSession,
}

fn build_mavftp_payload(
    seq: u16,
    session: u8,
    opcode: u8,
    req_opcode: u8,
    offset: u32,
    data: &[u8],
) -> [u8; 251] {
    let mut p = [0u8; 251];
    let sz = data.len().min(239);
    p[0..2].copy_from_slice(&seq.to_le_bytes());
    p[2] = session;
    p[3] = opcode;
    p[4] = sz as u8;
    p[5] = req_opcode;
    p[8..12].copy_from_slice(&offset.to_le_bytes());
    if sz > 0 {
        p[12..12 + sz].copy_from_slice(&data[..sz]);
    }
    p
}

/// Validate a standard or custom UART baud rate (`1200 ..= 3_000_000`).
pub fn is_valid_baud(baud: u32) -> bool {
    (1200..=3_000_000).contains(&baud)
}

/// Returns true for real WGS84 coordinates, rejecting Null Island `(0.0, 0.0)` when GPS has no 3D fix.
pub fn is_valid_gps_coord(lat: f64, lon: f64) -> bool {
    lat.is_finite()
        && lon.is_finite()
        && lat.abs() <= 90.0
        && lon.abs() <= 180.0
        && (lat.abs() > 0.05 || lon.abs() > 0.05)
}

/// Decode ArduCopter `HEARTBEAT.custom_mode` into a human-readable flight mode label.
pub fn ardupilot_mode_name(custom_mode: u32) -> &'static str {
    match custom_mode {
        0 => "STABILIZE",
        1 => "ACRO",
        2 => "ALT_HOLD",
        3 => "AUTO",
        4 => "GUIDED",
        5 => "LOITER",
        6 => "RTL",
        7 => "CIRCLE",
        9 => "LAND",
        11 => "DRIFT",
        13 => "SPORT",
        14 => "FLIP",
        15 => "AUTOTUNE",
        16 => "POSHOLD",
        17 => "BRAKE",
        20 => "GUIDED_NOGPS",
        21 => "SMART_RTL",
        _ => "CUSTOM",
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum LinkMode {
    Auto,
    Serial { port: String, baud: Option<u32> },
    Tcp { addr: String },
    UdpOnly,
}

impl LinkMode {
    pub fn label(&self) -> String {
        match self {
            Self::Auto => "AUTO".to_string(),
            Self::Serial { port, baud: Some(b) } => format!("SERIAL {} @ {}", port, b),
            Self::Serial { port, baud: None } => format!("SERIAL {} @ AUTO", port),
            Self::Tcp { addr } => format!("TCP {}", addr),
            Self::UdpOnly => "UDP".to_string(),
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum StreamRateProfile {
    AutoRate,
    SilentRxOnly,
    LowBw,
    SikSafe,
    FullRate,
}

impl StreamRateProfile {
    pub fn label(self) -> &'static str {
        match self {
            Self::AutoRate => "Auto Rate",
            Self::SilentRxOnly => "Silent RX (0 Hz)",
            Self::LowBw => "Low-BW (1-2 Hz)",
            Self::SikSafe => "SiK Safe (5 Hz)",
            Self::FullRate => "Full USB/WiFi (20 Hz)",
        }
    }

    pub fn from_str_arg(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "silent" | "rx" | "rxonly" | "off" => Self::SilentRxOnly,
            "low" | "lowbw" => Self::LowBw,
            "sik" | "siksafe" => Self::SikSafe,
            "full" | "high" => Self::FullRate,
            _ => Self::AutoRate,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DetectedSerialPort {
    pub port_name: String,
    pub label: String,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub priority: u8,
    pub candidate_bauds: Vec<u32>,
}

/// Ordered candidate baud rates for a detected USB-UART / CDC adapter by VID/PID.
pub fn candidate_bauds_for_usb(vid: Option<u16>, label: &str) -> (u8, Vec<u32>) {
    let low = label.to_ascii_lowercase();
    match vid {
        // Pixhawk / Cube / ArduPilot / STM32 USB-C CDC
        Some(0x2DAE) | Some(0x1209) | Some(0x0483) | Some(0x26AC) | Some(0x3162) => {
            (0, vec![115_200, 921_600, 57_600, 460_800, 230_400])
        }
        // Silicon Labs CP210x / FTDI / CH340 (SiK radios & USB-TTL adapters)
        Some(0x10C4) | Some(0x0403) | Some(0x1A86) | Some(0x067B) => {
            (1, vec![57_600, 115_200, 921_600, 460_800, 230_400, 38_400, 19_200, 9_600])
        }
        // Espressif ESP32-S3/C3 USB-CDC (often LoRa dongle; lower MAVLink priority than Pixhawk/SiK)
        Some(0x303A) => (2, vec![115_200, 921_600, 57_600]),
        _ if low.contains("pixhawk")
            || low.contains("cube")
            || low.contains("ardupilot")
            || low.contains("px4") =>
        {
            (0, vec![115_200, 921_600, 57_600, 460_800])
        }
        _ if low.contains("usb")
            || low.contains("uart")
            || low.contains("cp210")
            || low.contains("ftdi")
            || low.contains("ch340")
            || low.contains("sik") =>
        {
            (2, vec![57_600, 115_200, 921_600, 460_800, 230_400, 38_400])
        }
        _ => (3, vec![57_600, 115_200, 921_600]),
    }
}

#[cfg(not(target_os = "android"))]
type SerialPortHandle = Box<dyn serialport::SerialPort>;
#[cfg(target_os = "android")]
type SerialPortHandle = std::net::TcpStream;

/// Enumerate attached OS serial ports ordered by likelihood of being a Pixhawk/SiK dongle.
#[cfg(not(target_os = "android"))]
pub fn list_serial_ports() -> Vec<DetectedSerialPort> {
    let Ok(ports) = serialport::available_ports() else {
        return Vec::new();
    };
    let mut out = Vec::new();
    for p in ports {
        let name_lower = p.port_name.to_ascii_lowercase();
        if !name_lower.contains("com")
            && !name_lower.contains("ttyusb")
            && !name_lower.contains("ttyacm")
            && !name_lower.contains("ttyama")
            && !name_lower.contains("serial")
        {
            continue;
        }
        let (vid, pid, desc) = match &p.port_type {
            serialport::SerialPortType::UsbPort(u) => {
                let prod = u.product.clone().unwrap_or_default();
                let mfg = u.manufacturer.clone().unwrap_or_default();
                let text = format!("{} {}", mfg.trim(), prod.trim()).trim().to_string();
                let label =
                    if text.is_empty() { format!("USB Serial ({:04X}:{:04X})", u.vid, u.pid) } else { text };
                (Some(u.vid), Some(u.pid), label)
            }
            serialport::SerialPortType::BluetoothPort => (None, None, "Bluetooth SPP".to_string()),
            serialport::SerialPortType::PciPort => (None, None, "PCI Serial".to_string()),
            serialport::SerialPortType::Unknown => (None, None, "Serial Port".to_string()),
        };
        let (priority, candidate_bauds) = candidate_bauds_for_usb(vid, &desc);
        out.push(DetectedSerialPort {
            port_name: p.port_name.clone(),
            label: format!("{} - {}", p.port_name, desc),
            vid,
            pid,
            priority,
            candidate_bauds,
        });
    }
    out.sort_by(|a, b| a.priority.cmp(&b.priority).then_with(|| a.port_name.cmp(&b.port_name)));
    out
}

#[cfg(target_os = "android")]
pub fn list_serial_ports() -> Vec<DetectedSerialPort> {
    Vec::new()
}

/// SiK / 3DR / RFD900 telemetry radio link quality from MAVLink `RADIO_STATUS`.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RadioLinkHealth {
    pub rssi: u8,
    pub remrssi: u8,
    pub txbuf_pct: u8,
    pub noise: u8,
    pub remnoise: u8,
    pub rxerrors: u16,
    pub fixed: u16,
    pub rx_count: u64,
}

/// Metadata for one onboard DataFlash log stored on the Flight Controller (`LOG_ENTRY`).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FcLogEntry {
    pub id: u16,
    pub num_logs: u16,
    pub time_utc: u32,
    pub size_bytes: u32,
}

/// Live progress and auto-analysis summary for downloading an onboard FC log (`LOG_DATA`).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FcLogDownloadStatus {
    pub active: bool,
    pub log_id: u16,
    pub received_bytes: u32,
    pub total_bytes: u32,
    pub saved_path: Option<String>,
    pub report_summary: Option<String>,
    pub error: Option<String>,
}

/// Live Pixhawk onboard magnetometer calibration state (`MAG_CAL_PROGRESS` + `MAG_CAL_REPORT`).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MagCalFeedback {
    pub active: bool,
    pub compass_id: u8,
    pub completion_pct: u8,
    pub status_text: String,
    pub report_summary: Option<String>,
    pub ofs: [f32; 3],
    pub fitness: f32,
    pub success: bool,
}

/// Real-time closed-loop PID telemetry sample from ArduPilot `PID_TUNING` (ID `194`).
#[derive(Copy, Clone, Debug, Default, PartialEq)]
pub struct PidTuningSample {
    pub t_s: f32,
    pub axis: u8,
    pub desired: f32,
    pub achieved: f32,
    pub ff: f32,
    pub p: f32,
    pub i: f32,
    pub d: f32,
}

/// Streaming ring accumulator decoding fragmented MAVLink v1 (`0xFE`) and v2 (`0xFD`) frames.
#[derive(Default)]
pub struct MavlinkStreamFramer {
    buf: Vec<u8>,
}

impl MavlinkStreamFramer {
    pub fn clear(&mut self) {
        self.buf.clear();
    }

    pub fn push_bytes(&mut self, data: &[u8]) {
        if self.buf.len() + data.len() > 8192 {
            self.buf.clear();
        }
        self.buf.extend_from_slice(data);
    }

    /// Extract next valid `(version_num, header, message)` from the stream buffer, resyncing on noise.
    pub fn next_msg(&mut self) -> Option<(u8, mavlink::MavHeader, MavMessage)> {
        loop {
            let start = self.buf.iter().position(|&b| b == 0xFD || b == 0xFE)?;
            if start > 0 {
                self.buf.drain(..start);
            }
            if self.buf.is_empty() {
                return None;
            }
            let magic = self.buf[0];
            if magic == 0xFE {
                if self.buf.len() < 2 {
                    return None;
                }
                let plen = self.buf[1] as usize;
                let total = 8 + plen;
                if self.buf.len() < total {
                    return None;
                }
                let parsed = {
                    let mut cur = mavlink::peek_reader::PeekReader::new(Cursor::new(&self.buf[..total]));
                    mavlink::read_v1_msg::<MavMessage, _>(&mut cur)
                };
                match parsed {
                    Ok((hdr, msg)) => {
                        self.buf.drain(..total);
                        return Some((1, hdr, msg));
                    }
                    Err(_) => {
                        self.buf.drain(..1);
                    }
                }
            } else {
                // 0xFD MAVLink v2
                if self.buf.len() < 3 {
                    return None;
                }
                let plen = self.buf[1] as usize;
                let sig = if (self.buf[2] & 0x01) != 0 { 13 } else { 0 };
                let total = 12 + plen + sig;
                if self.buf.len() < total {
                    return None;
                }
                let parsed = {
                    let mut cur = mavlink::peek_reader::PeekReader::new(Cursor::new(&self.buf[..total]));
                    mavlink::read_v2_msg::<MavMessage, _>(&mut cur)
                };
                match parsed {
                    Ok((hdr, msg)) => {
                        self.buf.drain(..total);
                        return Some((2, hdr, msg));
                    }
                    Err(_) => {
                        self.buf.drain(..1);
                    }
                }
            }
        }
    }
}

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

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
enum ActiveReplyPath {
    None,
    Udp,
    Serial,
    Tcp,
}

/// Dual-transport non-blocking MAVLink v1/v2 telemetry manager (UDP + Serial COM/USB + TCP Client + AUTO).
pub struct MavlinkUdpReader {
    socket: Option<UdpSocket>,
    aux_udp_socket: Option<UdpSocket>,
    udp_framer: MavlinkStreamFramer,
    aux_udp_framer: MavlinkStreamFramer,
    serial_port: Option<SerialPortHandle>,
    serial_framer: MavlinkStreamFramer,
    tcp_stream: Option<TcpStream>,
    tcp_framer: MavlinkStreamFramer,
    last_tcp_attempt: Instant,
    last_udp_rebind_attempt: Instant,

    pub link_mode: LinkMode,
    pub rate_profile: StreamRateProfile,
    pub udp_bind_port: u16,
    pub remote_udp_target: Option<SocketAddr>,
    pub packets_rx: u64,
    pub udp_packets_rx: u64,
    pub stream_packets_rx: u64,
    pub fc_mav_version: u8,
    pub active_serial_port: Option<String>,
    pub active_serial_baud: Option<u32>,
    pub probing_serial_port: Option<String>,
    pub active_link_label: String,
    pub link_error: Option<String>,
    pub detected_ports: Vec<DetectedSerialPort>,
    pub radio_health: RadioLinkHealth,

    pub rc_channels: [u16; 8],
    pub servo_outputs: [u16; 8],
    pub vibe_xyz: [f32; 3],
    pub vibe_clipping: [u32; 3],
    pub ekf_pos_var: f32,
    pub ekf_vel_var: f32,
    pub ekf_compass_var: f32,
    pub wind: WindState,
    pub baro1_press_temp: Option<(f32, f32)>,
    pub baro2_press_temp: Option<(f32, f32)>,
    pub bme_chip_id: Option<u8>,
    pub hygrometer_rx_count: u64,
    pub rpi_temp_c: Option<f32>,
    pub rpi_throttled: Option<u32>,
    pub last_rpi_rx_at: Option<Instant>,
    pub fc_alert_history: VecDeque<(u8, String)>,
    pub rangefinder_m: f32,
    pub r_int_ohm: f32,
    pub link_latency_ms: f32,
    pub multi_pos: MultiSourcePositions,
    pub adsb_targets: Vec<AdsbTarget>,
    last_batt_sample: Option<(f32, f32)>,
    last_boot_ms: Option<u32>,
    last_rx_at: Option<Instant>,
    last_fc_hb_at: Option<Instant>,
    last_udp_rx_at: Option<Instant>,
    last_stream_rx_at: Option<Instant>,
    last_named_agl_at: Option<Instant>,
    last_ext_press_at: Option<Instant>,
    last_ext_temp_at: Option<Instant>,
    last_ext_hum_at: Option<Instant>,
    last_rangefinder_at: Option<Instant>,
    last_rel_alt_at: Option<Instant>,
    last_gps_vel_at: Option<Instant>,
    vfr_alt_datum_m: Option<f32>,
    fc_kill_rc_reason: Option<String>,
    fc_kill_hb_emergency: bool,
    fc_kill_text_reason: Option<String>,
    pub landed_state: u8,
    pub last_gps_sats: u8,
    pub safe_kill_stage: SafeKillStage,
    safe_kill_started_at: Option<Instant>,
    safe_kill_land_started_at: Option<Instant>,
    safe_kill_last_tx_at: Instant,
    safe_kill_hover_mode: f32,
    pub mavlink_lora: Option<(LoraInterlockFrame, Instant)>,
    pending_mission: Vec<(f64, f64, f32)>,
    mission_upload_active: bool,
    pub last_peer: Option<SocketAddr>,
    reply_path: ActiveReplyPath,
    pub params: HashMap<String, f32>,
    pub param_total_count: u16,
    pub param_sync_rev: u64,
    pub param_sync_in_progress: bool,
    pub last_command_ack: Option<String>,
    pub fc_logs: Vec<FcLogEntry>,
    pub log_dl_status: FcLogDownloadStatus,
    pub ftp_status: MavFtpUploadStatus,
    ftp_stage: MavFtpStage,
    ftp_seq: u16,
    ftp_session: u8,
    ftp_offset: usize,
    ftp_chunk_len: usize,
    ftp_retries: u8,
    ftp_mode: OperatingMode,
    ftp_last_tx_at: Instant,
    ftp_payload_bytes: Vec<u8>,
    log_dl_buf: Vec<u8>,
    log_dl_received_chunks: Vec<bool>,
    log_dl_out_dir: String,
    last_log_req_at: Instant,
    pub mag_cal: MagCalFeedback,
    pub pid_history: VecDeque<PidTuningSample>,
    pub last_statustext: Option<String>,
    pub msg_stats: HashMap<String, MavlinkMsgStat>,
    pub history: VecDeque<TelemetrySample>,
    start_time: Instant,
    last_hz_tick: Instant,
    hz_window_counts: HashMap<String, u64>,

    // AUTO hot-plug & auto-baud state
    probe_queue: Vec<(String, u32)>,
    probe_idx: usize,
    probe_started_at: Instant,
    probe_locked: bool,
    last_port_scan: Instant,
    last_hb_tx_at: Instant,
    last_stream_req_at: Instant,
    stream_req_attempts: u8,
    tx_seq: u8,
    excluded_lora_ports: Vec<String>,
}

fn bind_nonblocking_udp(port: u16) -> Option<UdpSocket> {
    let sock = UdpSocket::bind(("0.0.0.0", port)).ok()?;
    sock.set_nonblocking(true).ok()?;
    Some(sock)
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum SafeKillStage {
    Idle,
    HoverWait,
    LandSent,
    DisarmSent,
}

/// Inspect ArduPilot `RC5_OPTION..RC8_OPTION` for Emergency Stop (`31`) or Flight Termination (`154`).
fn detect_rc_kill_switch(params: &HashMap<String, f32>, rc: &[u16; 8]) -> Option<String> {
    for ch in 5u8..=8 {
        let key = format!("RC{ch}_OPTION");
        if let Some(&opt) = params.get(&key) {
            let opt_i = opt.round() as i32;
            if matches!(opt_i, 31 | 154) {
                let pwm = rc[(ch - 1) as usize];
                if (1700..2200).contains(&pwm) {
                    let lbl = if opt_i == 31 { "E-Stop" } else { "Flight-Term" };
                    return Some(format!("RC{ch} {lbl} ({pwm} us)"));
                }
            }
        }
    }
    None
}

fn wakeup_stream_rates(hz: u16) -> [(u8, u16); 7] {
    let low_hz = (hz / 3).max(1);
    [
        (MavDataStream::MAV_DATA_STREAM_EXTRA1 as u8, hz),
        (MavDataStream::MAV_DATA_STREAM_EXTRA2 as u8, hz),
        (MavDataStream::MAV_DATA_STREAM_EXTRA3 as u8, low_hz.max(2)),
        (MavDataStream::MAV_DATA_STREAM_POSITION as u8, (hz / 2).max(2)),
        (MavDataStream::MAV_DATA_STREAM_EXTENDED_STATUS as u8, low_hz),
        (MavDataStream::MAV_DATA_STREAM_RC_CHANNELS as u8, (hz / 2).max(2)),
        (MavDataStream::MAV_DATA_STREAM_RAW_SENSORS as u8, low_hz),
    ]
}

impl MavlinkUdpReader {
    pub fn bind(port: u16) -> Self {
        let now = Instant::now();
        let socket = bind_nonblocking_udp(port);
        // Bind secondary PX4/MAVLink port 14540 only when launching normal GCS (:14550)
        let aux_udp_socket = if port == 14550 { bind_nonblocking_udp(14540) } else { None };
        let initial_mode = if port == 0 { LinkMode::UdpOnly } else { LinkMode::Auto };
        let detected_ports = if port == 0 { Vec::new() } else { list_serial_ports() };
        let bind_err = if port > 0 && socket.is_none() {
            Some(format!("UDP :{} busy (close Mission Planner / QGC to auto-connect)", port))
        } else {
            None
        };
        Self {
            socket,
            aux_udp_socket,
            udp_framer: MavlinkStreamFramer::default(),
            aux_udp_framer: MavlinkStreamFramer::default(),
            serial_port: None,
            serial_framer: MavlinkStreamFramer::default(),
            tcp_stream: None,
            tcp_framer: MavlinkStreamFramer::default(),
            last_tcp_attempt: now - Duration::from_secs(5),
            last_udp_rebind_attempt: now,
            link_mode: initial_mode.clone(),
            rate_profile: StreamRateProfile::AutoRate,
            udp_bind_port: port,
            remote_udp_target: None,
            packets_rx: 0,
            udp_packets_rx: 0,
            stream_packets_rx: 0,
            fc_mav_version: 2,
            active_serial_port: None,
            active_serial_baud: None,
            probing_serial_port: None,
            active_link_label: if port == 0 {
                "UDP :0".to_string()
            } else {
                format!("AUTO (UDP :{} + USB Scan)", port)
            },
            link_error: bind_err,
            detected_ports,
            radio_health: RadioLinkHealth::default(),
            rc_channels: [1500; 8],
            servo_outputs: [1500; 8],
            vibe_xyz: [0.0; 3],
            vibe_clipping: [0; 3],
            ekf_pos_var: 0.0,
            ekf_vel_var: 0.0,
            ekf_compass_var: 0.0,
            wind: WindState::default(),
            baro1_press_temp: None,
            baro2_press_temp: None,
            bme_chip_id: None,
            hygrometer_rx_count: 0,
            rpi_temp_c: None,
            rpi_throttled: None,
            last_rpi_rx_at: None,
            fc_alert_history: VecDeque::with_capacity(32),
            rangefinder_m: 0.0,
            r_int_ohm: 0.025,
            link_latency_ms: 0.0,
            multi_pos: MultiSourcePositions::default(),
            adsb_targets: Vec::new(),
            last_batt_sample: None,
            last_boot_ms: None,
            last_rx_at: None,
            last_fc_hb_at: None,
            last_udp_rx_at: None,
            last_stream_rx_at: None,
            last_named_agl_at: None,
            last_ext_press_at: None,
            last_ext_temp_at: None,
            last_ext_hum_at: None,
            last_rangefinder_at: None,
            last_rel_alt_at: None,
            last_gps_vel_at: None,
            vfr_alt_datum_m: None,
            fc_kill_rc_reason: None,
            fc_kill_hb_emergency: false,
            fc_kill_text_reason: None,
            landed_state: 0,
            last_gps_sats: 0,
            safe_kill_stage: SafeKillStage::Idle,
            safe_kill_started_at: None,
            safe_kill_land_started_at: None,
            safe_kill_last_tx_at: now - Duration::from_secs(5),
            safe_kill_hover_mode: 2.0,
            mavlink_lora: None,
            pending_mission: Vec::new(),
            mission_upload_active: false,
            last_peer: None,
            reply_path: ActiveReplyPath::None,
            params: HashMap::new(),
            param_total_count: 0,
            param_sync_rev: 0,
            param_sync_in_progress: false,
            last_command_ack: None,
            fc_logs: Vec::new(),
            log_dl_status: FcLogDownloadStatus::default(),
            ftp_status: MavFtpUploadStatus::default(),
            ftp_stage: MavFtpStage::Idle,
            ftp_seq: 0,
            ftp_session: 0,
            ftp_offset: 0,
            ftp_chunk_len: 0,
            ftp_retries: 0,
            ftp_mode: OperatingMode::CompetitionReadOnly,
            ftp_last_tx_at: now - Duration::from_secs(5),
            ftp_payload_bytes: Vec::new(),
            log_dl_buf: Vec::new(),
            log_dl_received_chunks: Vec::new(),
            log_dl_out_dir: "./isdc_recordings".to_string(),
            last_log_req_at: now - Duration::from_secs(5),
            mag_cal: MagCalFeedback::default(),
            pid_history: VecDeque::with_capacity(240),
            last_statustext: None,
            msg_stats: HashMap::new(),
            history: VecDeque::with_capacity(512),
            start_time: now,
            last_hz_tick: now,
            hz_window_counts: HashMap::new(),
            probe_queue: Vec::new(),
            probe_idx: 0,
            probe_started_at: now - Duration::from_secs(5),
            probe_locked: false,
            last_port_scan: now - Duration::from_secs(5),
            last_hb_tx_at: now - Duration::from_secs(5),
            last_stream_req_at: now - Duration::from_secs(10),
            stream_req_attempts: 0,
            tx_seq: 0,
            excluded_lora_ports: Vec::new(),
        }
    }

    pub fn set_excluded_lora_ports(&mut self, ports: Vec<String>) {
        self.excluded_lora_ports = ports;
    }

    pub fn fresh_mavlink_lora(&self) -> Option<LoraInterlockFrame> {
        self.mavlink_lora
            .as_ref()
            .filter(|(_, ts)| ts.elapsed() < Duration::from_secs(6))
            .map(|(f, _)| f.clone())
    }

    fn sync_fc_kill_telemetry(&self, telem: &mut NormalizedTelemetry) {
        let reason =
            self.fc_kill_rc_reason.clone().or_else(|| self.fc_kill_text_reason.clone()).or_else(|| {
                if self.fc_kill_hb_emergency {
                    Some("FC Emergency / Power-Cut".to_string())
                } else {
                    None
                }
            });
        telem.fc_kill_active = reason.is_some();
        telem.fc_kill_reason = reason;
    }

    pub fn send_udp_hello(&self, host_or_broadcast: &str, target_port: u16) {
        let Some(ref s) = self.socket else { return };
        let target = format!("{}:{}", host_or_broadcast.trim(), target_port);
        if let Ok(mut addrs) = target.to_socket_addrs() {
            if let Some(addr) = addrs.next() {
                let _ = s.send_to(b"ISDC_HELLO", addr);
            }
        }
    }

    pub fn refresh_ports(&mut self) {
        self.detected_ports = list_serial_ports();
    }

    pub fn set_rate_profile(&mut self, profile: StreamRateProfile) {
        if self.rate_profile != profile {
            self.rate_profile = profile;
            self.stream_req_attempts = 0;
            self.last_stream_req_at = Instant::now() - Duration::from_secs(10);
        }
    }

    pub fn set_udp_config(&mut self, bind_port: u16, remote_addr: Option<String>) {
        if bind_port > 0 && bind_port != self.udp_bind_port {
            if let Some(sock) = bind_nonblocking_udp(bind_port) {
                self.socket = Some(sock);
                self.udp_bind_port = bind_port;
            } else {
                self.link_error = Some(format!("Failed to bind UDP port {}", bind_port));
            }
        }
        self.remote_udp_target = remote_addr.and_then(|raw| {
            let trimmed = raw.trim();
            if trimmed.is_empty() {
                return None;
            }
            let with_port = if trimmed.contains(':') {
                trimmed.to_string()
            } else {
                format!("{}:{}", trimmed, self.udp_bind_port.max(14550))
            };
            with_port.to_socket_addrs().ok()?.next()
        });
    }

    pub fn set_link_mode(&mut self, mode: LinkMode) {
        if self.link_mode == mode {
            return;
        }
        self.close_streams();
        self.link_mode = mode.clone();
        self.link_error = None;
        self.probe_locked = false;
        self.probe_queue.clear();
        self.probe_idx = 0;
        self.stream_req_attempts = 0;

        match mode {
            LinkMode::Auto => {
                self.refresh_ports();
                self.active_link_label = format!("AUTO (UDP :{} + USB Scan)", self.udp_bind_port);
            }
            LinkMode::UdpOnly => {
                self.active_link_label = format!("UDP :{}", self.udp_bind_port);
            }
            LinkMode::Serial { ref port, baud: Some(baud) } => {
                self.open_serial_port(port, baud, true);
            }
            LinkMode::Serial { ref port, baud: None } => {
                self.detected_ports = list_serial_ports();
                let bauds = self
                    .detected_ports
                    .iter()
                    .find(|p| p.port_name.eq_ignore_ascii_case(port))
                    .map(|p| p.candidate_bauds.clone())
                    .unwrap_or_else(|| STANDARD_BAUDS.to_vec());
                self.probe_queue = bauds.into_iter().map(|b| (port.clone(), b)).collect();
                self.probe_idx = 0;
                self.active_link_label = format!("AUTO-BAUD {}", port);
                self.advance_probe(true);
            }
            LinkMode::Tcp { ref addr } => {
                self.active_link_label = format!("TCP {} (connecting)", addr);
                self.try_connect_tcp(addr);
            }
        }
    }

    fn close_streams(&mut self) {
        self.serial_port = None;
        self.serial_framer.clear();
        self.tcp_stream = None;
        self.tcp_framer.clear();
        self.active_serial_port = None;
        self.active_serial_baud = None;
        self.probing_serial_port = None;
        if self.reply_path != ActiveReplyPath::Udp {
            self.reply_path = ActiveReplyPath::None;
        }
    }

    fn open_serial_port(&mut self, port: &str, baud: u32, lock_immediately: bool) -> bool {
        #[cfg(target_os = "android")]
        {
            let _ = (port, baud, lock_immediately);
            self.link_error =
                Some("Android USB OTG telemetry bridges automatically via MAVLink UDP :14550".to_string());
            false
        }
        #[cfg(not(target_os = "android"))]
        {
            if !is_valid_baud(baud) {
                self.link_error = Some(format!("Invalid baud rate {}", baud));
                return false;
            }
            self.serial_port = None;
            self.serial_framer.clear();
            self.active_serial_port = None;
            self.active_serial_baud = None;

            match serialport::new(port, baud).timeout(Duration::from_millis(2)).open() {
                Ok(sp) => {
                    self.serial_port = Some(sp);
                    self.active_serial_port = Some(port.to_string());
                    self.active_serial_baud = Some(baud);
                    self.probing_serial_port = if lock_immediately { None } else { Some(port.to_string()) };
                    self.probe_locked = lock_immediately;
                    self.probe_started_at = Instant::now();
                    self.stream_req_attempts = 0;
                    self.link_error = None;
                    self.active_link_label = if lock_immediately {
                        format!("SERIAL {} @ {}", port, baud)
                    } else {
                        format!("PROBING {} @ {}", port, baud)
                    };
                    true
                }
                Err(e) => {
                    let msg = e.to_string();
                    let hint = if msg.to_ascii_lowercase().contains("access")
                        || msg.to_ascii_lowercase().contains("denied")
                        || msg.to_ascii_lowercase().contains("busy")
                    {
                        format!(
                            "{} busy (Access Denied) — close Mission Planner / QGC / serial monitor",
                            port
                        )
                    } else {
                        format!("Failed opening {} @ {}: {}", port, baud, msg)
                    };
                    self.link_error = Some(hint);
                    false
                }
            }
        }
    }

    fn try_connect_tcp(&mut self, raw_addr: &str) {
        self.last_tcp_attempt = Instant::now();
        let addr_s = if raw_addr.contains(':') {
            raw_addr.trim().to_string()
        } else {
            format!("{}:5760", raw_addr.trim())
        };
        let Ok(mut addrs) = addr_s.to_socket_addrs() else {
            self.link_error = Some(format!("Invalid TCP address '{}'", addr_s));
            return;
        };
        let Some(sock_addr) = addrs.next() else {
            self.link_error = Some(format!("Could not resolve '{}'", addr_s));
            return;
        };
        match TcpStream::connect_timeout(&sock_addr, Duration::from_millis(250)) {
            Ok(stream) => {
                let _ = stream.set_nonblocking(true);
                let _ = stream.set_nodelay(true);
                self.tcp_stream = Some(stream);
                self.tcp_framer.clear();
                self.stream_req_attempts = 0;
                self.link_error = None;
                self.active_link_label = format!("TCP {}", addr_s);
            }
            Err(e) => {
                self.link_error = Some(format!("TCP {} failed: {}", addr_s, e));
            }
        }
    }

    fn rebuild_probe_queue(&mut self) {
        self.refresh_ports();
        let mut eligible: Vec<&DetectedSerialPort> = Vec::new();
        let mut max_bauds = 0usize;
        for p in &self.detected_ports {
            let low_name = p.port_name.to_ascii_lowercase();
            // Skip non-USB ports (Windows BTHENUM Bluetooth SPP enumerates as Unknown and stalls CreateFileW for seconds)
            if p.vid.is_none() && !low_name.contains("ttyama") {
                continue;
            }
            if p.label.contains("Bluetooth SPP") {
                continue;
            }
            if self.excluded_lora_ports.iter().any(|ex| ex.eq_ignore_ascii_case(&p.port_name)) {
                continue;
            }
            max_bauds = max_bauds.max(p.candidate_bauds.len());
            eligible.push(p);
        }
        // Tier-interleave bauds across all USB ports so silent CDC siblings (e.g. COM18 MI_02)
        // never block MAVLink (COM19 MI_00) for multiple failed bauds on pass 1.
        let mut q = Vec::new();
        for tier in 0..max_bauds {
            for p in &eligible {
                if let Some(&b) = p.candidate_bauds.get(tier) {
                    q.push((p.port_name.clone(), b));
                }
            }
        }
        self.probe_queue = q;
        self.probe_idx = 0;
    }

    fn advance_probe(&mut self, restart_if_done: bool) {
        while self.probe_idx < self.probe_queue.len() {
            let (port, baud) = self.probe_queue[self.probe_idx].clone();
            self.probe_idx += 1;
            if self.open_serial_port(&port, baud, false) {
                return;
            }
        }
        if restart_if_done {
            self.serial_port = None;
            self.active_serial_port = None;
            self.active_serial_baud = None;
            self.probing_serial_port = None;
            self.probe_started_at = Instant::now();
            self.active_link_label = format!("AUTO (UDP :{} • No COM MAVLink yet)", self.udp_bind_port);
        }
    }

    fn effective_stream_hz(&self) -> Option<u16> {
        match self.rate_profile {
            StreamRateProfile::SilentRxOnly => None,
            StreamRateProfile::LowBw => Some(2),
            StreamRateProfile::SikSafe => Some(5),
            StreamRateProfile::FullRate => Some(15),
            StreamRateProfile::AutoRate => match self.active_serial_baud {
                Some(b) if b <= 115_200 => Some(5),
                _ => Some(15),
            },
        }
    }

    fn write_bytes_to_active_link(&mut self, bytes: &[u8], prefer_all_serial_or_udp: bool) {
        if let Some(ref mut sp) = self.serial_port {
            let _ = sp.write_all(bytes);
        }
        if let Some(ref mut tcp) = self.tcp_stream {
            if tcp.write_all(bytes).is_err() {
                self.tcp_stream = None;
            }
        }
        if let Some(ref sock) = self.socket {
            if prefer_all_serial_or_udp || self.reply_path == ActiveReplyPath::Udp {
                if let Some(peer) = self.last_peer {
                    let _ = sock.send_to(bytes, peer);
                }
                if let Some(rem) = self.remote_udp_target {
                    let _ = sock.send_to(bytes, rem);
                }
            }
        }
    }

    fn pack_gcs_msg(&mut self, msg: &MavMessage, force_v1: bool) -> Option<Vec<u8>> {
        let hdr = mavlink::MavHeader { system_id: 255, component_id: 190, sequence: self.tx_seq };
        self.tx_seq = self.tx_seq.wrapping_add(1);
        let mut out = Vec::with_capacity(64);
        let ok = if force_v1 || self.fc_mav_version == 1 {
            mavlink::write_v1_msg(&mut out, hdr, msg).is_ok()
        } else {
            mavlink::write_v2_msg(&mut out, hdr, msg).is_ok()
        };
        ok.then_some(out)
    }

    fn maybe_send_passive_wakeup(&mut self) {
        let Some(hz) = self.effective_stream_hz() else {
            return;
        };
        let has_serial_or_tcp = self.serial_port.is_some() || self.tcp_stream.is_some();
        if !has_serial_or_tcp && self.remote_udp_target.is_none() && self.last_peer.is_none() {
            return;
        }
        if self.last_hb_tx_at.elapsed() >= Duration::from_secs(1) {
            self.last_hb_tx_at = Instant::now();
            let hb = MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
                custom_mode: 0,
                mavtype: MavType::MAV_TYPE_GCS,
                autopilot: MavAutopilot::MAV_AUTOPILOT_INVALID,
                base_mode: MavModeFlag::empty(),
                system_status: MavState::MAV_STATE_ACTIVE,
                mavlink_version: 3,
            });
            // Always send v1 HEARTBEAT when probing so both MAVLink1 & MAVLink2 Pixhawks respond
            if let Some(pkt) = self.pack_gcs_msg(&hb, !self.probe_locked || self.fc_mav_version == 1) {
                self.write_bytes_to_active_link(&pkt, true);
            }
        }

        // Send read-only telemetry rate request when FC heartbeat arrived or streams look idle
        let need_streams = self.last_fc_hb_at.is_some()
            && self.stream_req_attempts < 3
            && self.last_stream_req_at.elapsed() >= Duration::from_secs(3);
        if need_streams {
            self.last_stream_req_at = Instant::now();
            self.stream_req_attempts += 1;
            for (sid, rate) in wakeup_stream_rates(hz) {
                let req = MavMessage::REQUEST_DATA_STREAM(mavlink::ardupilotmega::REQUEST_DATA_STREAM_DATA {
                    req_message_rate: rate,
                    target_system: 1,
                    target_component: 1,
                    req_stream_id: sid,
                    start_stop: 1,
                });
                if let Some(pkt) = self.pack_gcs_msg(&req, false) {
                    self.write_bytes_to_active_link(&pkt, true);
                }
            }
            // Explicitly request WIND (#168 @ 2Hz), SCALED_PRESSURE2 (#137 @ 2Hz),
            // EXTENDED_SYS_STATE (#245 @ 2Hz), HYGROMETER_SENSOR (#12920 @ 1Hz)
            for (msg_id, interval_us) in
                [(168.0, 500_000.0), (137.0, 500_000.0), (245.0, 500_000.0), (12920.0, 1_000_000.0)]
            {
                let interval_req = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
                    param1: msg_id,
                    param2: interval_us,
                    param3: 0.0,
                    param4: 0.0,
                    param5: 0.0,
                    param6: 0.0,
                    param7: 0.0,
                    command: MavCmd::MAV_CMD_SET_MESSAGE_INTERVAL,
                    target_system: 1,
                    target_component: 1,
                    confirmation: 0,
                });
                if let Some(pkt) = self.pack_gcs_msg(&interval_req, false) {
                    self.write_bytes_to_active_link(&pkt, true);
                }
            }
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

    fn handle_decoded_msg(
        &mut self,
        mav_ver: u8,
        hdr: mavlink::MavHeader,
        msg: MavMessage,
        source: ActiveReplyPath,
        telem: &mut NormalizedTelemetry,
    ) -> bool {
        let is_companion_msg = hdr.component_id == 191
            || matches!(
                &msg,
                MavMessage::HEARTBEAT(hb)
                    if matches!(
                        hb.mavtype,
                        MavType::MAV_TYPE_ONBOARD_CONTROLLER
                            | MavType::MAV_TYPE_CAMERA
                            | MavType::MAV_TYPE_GCS
                    )
            );
        if is_companion_msg {
            self.last_rpi_rx_at = Some(Instant::now());
            if source == ActiveReplyPath::Udp && self.reply_path == ActiveReplyPath::None {
                self.reply_path = ActiveReplyPath::Udp;
            }
        } else {
            self.packets_rx += 1;
            match source {
                ActiveReplyPath::Udp => {
                    self.udp_packets_rx += 1;
                    self.last_udp_rx_at = Some(Instant::now());
                }
                ActiveReplyPath::Serial | ActiveReplyPath::Tcp => {
                    self.stream_packets_rx += 1;
                    self.last_stream_rx_at = Some(Instant::now());
                }
                ActiveReplyPath::None => {}
            }
            self.reply_path = source;
            self.fc_mav_version = mav_ver;
            self.last_rx_at = Some(Instant::now());
        }

        if let MavMessage::RADIO_STATUS(rs) = &msg {
            self.radio_health = RadioLinkHealth {
                rssi: rs.rssi,
                remrssi: rs.remrssi,
                txbuf_pct: rs.txbuf,
                noise: rs.noise,
                remnoise: rs.remnoise,
                rxerrors: rs.rxerrors,
                fixed: rs.fixed,
                rx_count: self.radio_health.rx_count + 1,
            };
            self.record_msg_stat(
                "RADIO_STATUS",
                hdr.system_id,
                hdr.component_id,
                format!("rssi={} rem={} txbuf={}% err={}", rs.rssi, rs.remrssi, rs.txbuf, rs.rxerrors),
            );
            // Ground SiK radio replied! Lock onto this COM+baud even before Air FC replies.
            if source == ActiveReplyPath::Serial && !self.probe_locked {
                self.probe_locked = true;
                self.probing_serial_port = None;
                if let (Some(p), Some(b)) = (&self.active_serial_port, self.active_serial_baud) {
                    self.active_link_label = format!("SERIAL {} @ {} (SiK)", p, b);
                }
            }
            if self.last_fc_hb_at.is_none() {
                self.link_error = Some(format!(
                    "SiK Ground USB OK (rssi={} txbuf={}%), waiting for Air Radio / Pixhawk HEARTBEAT...",
                    rs.rssi, rs.txbuf
                ));
            }
            return false;
        }

        if !is_companion_msg {
            telem.telemetry_live = true;
            if source == ActiveReplyPath::Serial && !self.probe_locked {
                self.probe_locked = true;
                self.probing_serial_port = None;
                if let (Some(p), Some(b)) = (&self.active_serial_port, self.active_serial_baud) {
                    self.active_link_label = format!("SERIAL {} @ {} (v{})", p, b, mav_ver);
                }
            }
            self.link_error = None;
        }

        match msg {
            MavMessage::HEARTBEAT(hb) => {
                let is_companion = hdr.component_id == 191
                    || matches!(hb.mavtype, MavType::MAV_TYPE_ONBOARD_CONTROLLER | MavType::MAV_TYPE_CAMERA);
                if is_companion {
                    self.last_rpi_rx_at = Some(Instant::now());
                    self.record_msg_stat(
                        "HEARTBEAT_COMP",
                        hdr.system_id,
                        hdr.component_id,
                        format!("companion {:?} v{}", hb.mavtype, mav_ver),
                    );
                } else if hb.mavtype != MavType::MAV_TYPE_GCS {
                    self.last_fc_hb_at = Some(Instant::now());
                    telem.autopilot = detect_autopilot_from_mav_type(hb.autopilot as u8);
                    telem.armed = (hb.base_mode.bits() & 128) != 0;
                    telem.flight_mode = ardupilot_mode_name(hb.custom_mode).to_string();
                    self.fc_kill_hb_emergency = matches!(
                        hb.system_status,
                        MavState::MAV_STATE_EMERGENCY | MavState::MAV_STATE_POWEROFF
                    );
                    if telem.armed {
                        self.fc_kill_text_reason = None;
                    }
                    self.sync_fc_kill_telemetry(telem);
                    self.record_msg_stat(
                        "HEARTBEAT",
                        hdr.system_id,
                        hdr.component_id,
                        format!("armed={} mode={} v{}", telem.armed, hb.custom_mode, mav_ver),
                    );
                }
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
                let has_gps_vel =
                    self.last_gps_vel_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false);
                if !has_gps_vel && hud.groundspeed.is_finite() {
                    telem.vx_mps = hud.groundspeed * telem.yaw_rad.sin();
                    telem.vy_mps = hud.groundspeed * telem.yaw_rad.cos();
                }
                let has_better_agl =
                    self.last_named_agl_at.map(|t| t.elapsed().as_secs_f32() < 2.0).unwrap_or(false)
                        || self.last_rangefinder_at.map(|t| t.elapsed().as_secs_f32() < 2.0).unwrap_or(false)
                        || self.last_rel_alt_at.map(|t| t.elapsed().as_secs_f32() < 2.5).unwrap_or(false);
                let on_ground_no_rf = self.landed_state == 1
                    && !self.last_rangefinder_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false);
                if on_ground_no_rf {
                    telem.agl_ft = 0.0;
                } else if !has_better_agl && hud.alt.is_finite() {
                    if !telem.armed && self.vfr_alt_datum_m.is_none() {
                        self.vfr_alt_datum_m = Some(hud.alt);
                    }
                    let datum = self.vfr_alt_datum_m.unwrap_or(0.0);
                    let rel_m = (hud.alt - datum).max(0.0);
                    telem.agl_ft = rel_m * 3.28084;
                }
                self.record_msg_stat(
                    "VFR_HUD",
                    hdr.system_id,
                    hdr.component_id,
                    format!("gs={:.1}m/s alt={:.1}m thr={}%", hud.groundspeed, hud.alt, hud.throttle),
                );
            }
            MavMessage::GLOBAL_POSITION_INT(gp) => {
                let lat = gp.lat as f64 / 1e7;
                let lon = gp.lon as f64 / 1e7;
                let gps_valid = is_valid_gps_coord(lat, lon);
                if gps_valid {
                    telem.gps_lat = lat;
                    telem.gps_lon = lon;
                }
                // MAVLink GLOBAL_POSITION_INT vx=North(cm/s), vy=East(cm/s) -> store ENU (vx=East, vy=North)
                telem.vx_mps = gp.vy as f32 / 100.0;
                telem.vy_mps = gp.vx as f32 / 100.0;
                self.last_gps_vel_at = Some(Instant::now());
                let rel_m = gp.relative_alt as f32 / 1000.0;
                let has_lidar_agl =
                    self.last_named_agl_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false)
                        || self.last_rangefinder_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false);
                if self.landed_state == 1 && !has_lidar_agl {
                    // Reject indoor unreferenced EKF relative_alt offsets while FC confirms ON_GROUND
                    telem.agl_ft = 0.0;
                } else if gps_valid || rel_m.abs() <= 3.0 {
                    // Trust large relative_alt only with valid GPS/origin; otherwise let datum-zeroed VFR_HUD drive bench AGL
                    self.last_rel_alt_at = Some(Instant::now());
                    if !has_lidar_agl {
                        telem.agl_ft = rel_m.max(0.0) * 3.28084;
                    }
                }
                self.record_msg_stat(
                    "GLOBAL_POSITION_INT",
                    hdr.system_id,
                    hdr.component_id,
                    format!("lat={:.5} lon={:.5} rel_alt={:.1}m", lat, lon, gp.relative_alt as f32 / 1000.0),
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
                    format!(
                        "V={:.2}V I={:.1}A R={:.0}mΩ",
                        telem.battery_v,
                        telem.battery_a,
                        self.r_int_ohm * 1000.0
                    ),
                );
            }
            MavMessage::RC_CHANNELS(rc) => {
                self.rc_channels = [
                    rc.chan1_raw,
                    rc.chan2_raw,
                    rc.chan3_raw,
                    rc.chan4_raw,
                    rc.chan5_raw,
                    rc.chan6_raw,
                    rc.chan7_raw,
                    rc.chan8_raw,
                ];
                let (zone, ret) = decode_rc_aux_actions(rc.chan7_raw, rc.chan8_raw);
                telem.rc_aux_bookmark_zone = zone;
                telem.rc_aux_reticle_toggle = ret;
                self.fc_kill_rc_reason = detect_rc_kill_switch(&self.params, &self.rc_channels);
                self.sync_fc_kill_telemetry(telem);
                self.record_msg_stat(
                    "RC_CHANNELS",
                    hdr.system_id,
                    hdr.component_id,
                    format!(
                        "c1={} c2={} c3={} c4={}",
                        rc.chan1_raw, rc.chan2_raw, rc.chan3_raw, rc.chan4_raw
                    ),
                );
            }
            MavMessage::SERVO_OUTPUT_RAW(srv) => {
                self.servo_outputs = [
                    srv.servo1_raw,
                    srv.servo2_raw,
                    srv.servo3_raw,
                    srv.servo4_raw,
                    srv.servo5_raw,
                    srv.servo6_raw,
                    srv.servo7_raw,
                    srv.servo8_raw,
                ];
                self.record_msg_stat(
                    "SERVO_OUTPUT_RAW",
                    hdr.system_id,
                    hdr.component_id,
                    format!(
                        "m1={} m2={} m3={} m4={}",
                        srv.servo1_raw, srv.servo2_raw, srv.servo3_raw, srv.servo4_raw
                    ),
                );
            }
            MavMessage::EXTENDED_SYS_STATE(es) => {
                self.landed_state = es.landed_state as u8;
                if self.landed_state == 1
                    && !self.last_rangefinder_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false)
                    && !self.last_named_agl_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false)
                {
                    telem.agl_ft = 0.0;
                }
                self.record_msg_stat(
                    "EXTENDED_SYS_STATE",
                    hdr.system_id,
                    hdr.component_id,
                    format!("landed={} vtol={}", self.landed_state, es.vtol_state as u8),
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
                    format!(
                        "x={:.1} y={:.1} z={:.1} clip={}/{}/{}",
                        vb.vibration_x,
                        vb.vibration_y,
                        vb.vibration_z,
                        vb.clipping_0,
                        vb.clipping_1,
                        vb.clipping_2
                    ),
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
                    format!(
                        "vel={:.2} pos={:.2} mag={:.2}",
                        ekf.velocity_variance, ekf.pos_horiz_variance, ekf.compass_variance
                    ),
                );
            }
            MavMessage::PARAM_VALUE(pv) => {
                let name: String = pv.param_id.iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
                if pv.param_count > 0 {
                    self.param_total_count = pv.param_count;
                }
                self.param_sync_rev = self.param_sync_rev.wrapping_add(1);
                if !name.is_empty() {
                    self.params.insert(name.clone(), pv.param_value);
                    self.param_sync_in_progress = pv.param_count > 0
                        && (self.params.len() as u16) < pv.param_count
                        && pv.param_index.saturating_add(1) < pv.param_count;
                    self.record_msg_stat(
                        "PARAM_VALUE",
                        hdr.system_id,
                        hdr.component_id,
                        format!(
                            "{} = {:.4} ({}/{})",
                            name,
                            pv.param_value,
                            pv.param_index + 1,
                            pv.param_count
                        ),
                    );
                }
            }
            MavMessage::STATUSTEXT(st) => {
                let txt: String = st.text.iter().take_while(|&&c| c != 0).map(|&c| c as char).collect();
                if !txt.is_empty() {
                    let low = txt.to_ascii_lowercase();
                    if low.contains("cleared") || low.contains("normal") {
                        self.fc_kill_text_reason = None;
                    } else if low.contains("emergency stop")
                        || low.contains("motor interlock")
                        || low.contains("flight termination")
                        || low.contains("kill switch")
                        || low.contains("e-stop")
                    {
                        self.fc_kill_text_reason = Some(txt.clone());
                    }
                    self.sync_fc_kill_telemetry(telem);
                    self.last_statustext = Some(txt.clone());
                    let sev = st.severity as u8;
                    if sev <= 4
                        || low.contains("prearm")
                        || low.contains("fail")
                        || low.contains("error")
                        || low.contains("warn")
                        || low.contains("undervolt")
                    {
                        let dup = self.fc_alert_history.back().map(|(_, prev)| prev == &txt).unwrap_or(false);
                        if !dup {
                            if self.fc_alert_history.len() >= 32 {
                                self.fc_alert_history.pop_front();
                            }
                            self.fc_alert_history.push_back((sev, txt.clone()));
                        }
                    }
                    self.record_msg_stat("STATUSTEXT", hdr.system_id, hdr.component_id, txt);
                }
            }
            MavMessage::WIND(w) => {
                let dir_deg = if w.direction.is_finite() { w.direction.rem_euclid(360.0) } else { 0.0 };
                let speed_mps = if w.speed.is_finite() { w.speed.max(0.0) } else { 0.0 };
                let speed_z_mps = if w.speed_z.is_finite() { w.speed_z } else { 0.0 };
                self.wind = WindState { dir_deg, speed_mps, speed_z_mps };
                // ArduPilot WIND.direction is meteorological FROM (0=N, 90=E); convert +180 deg -> ENU flow vector
                let flow_rad = (dir_deg + 180.0).to_radians();
                telem.wind_vx_mps = speed_mps * flow_rad.sin();
                telem.wind_vy_mps = speed_mps * flow_rad.cos();
                self.record_msg_stat(
                    "WIND",
                    hdr.system_id,
                    hdr.component_id,
                    format!("{:.1} m/s FROM {:.0}°", speed_mps, dir_deg),
                );
            }
            MavMessage::RANGEFINDER(rf) => {
                let tilt = (telem.roll_rad.cos() * telem.pitch_rad.cos()).max(0.2);
                let corr = rf.distance * tilt;
                if rf.distance.is_finite() && rf.distance > 0.05 && corr < 40.0 {
                    self.rangefinder_m = corr;
                    self.last_rangefinder_at = Some(Instant::now());
                    let has_named =
                        self.last_named_agl_at.map(|t| t.elapsed().as_secs_f32() < 1.5).unwrap_or(false);
                    if !has_named {
                        telem.agl_ft = self.rangefinder_m * 3.28084;
                    }
                }
                self.record_msg_stat(
                    "RANGEFINDER",
                    hdr.system_id,
                    hdr.component_id,
                    format!("raw={:.2}m corr={:.2}m", rf.distance, self.rangefinder_m),
                );
            }
            MavMessage::GPS_RAW_INT(g) => {
                let lat = g.lat as f64 / 1e7;
                let lon = g.lon as f64 / 1e7;
                if is_valid_gps_coord(lat, lon) {
                    self.multi_pos.gps1 = Some((lat, lon));
                }
                telem.gps_sats = g.satellites_visible;
                self.last_gps_sats = g.satellites_visible;
                self.record_msg_stat(
                    "GPS_RAW_INT",
                    hdr.system_id,
                    hdr.component_id,
                    format!("sats={} fix={:?}", g.satellites_visible, g.fix_type),
                );
            }
            MavMessage::SCALED_PRESSURE(sp) => {
                let press_ok = sp.press_abs.is_finite() && (200.0..=1200.0).contains(&sp.press_abs);
                let temp_c = sp.temperature as f32 * 0.01;
                if press_ok {
                    self.baro1_press_temp = Some((sp.press_abs, temp_c));
                    // Use internal FC baro as fallback only when that specific external field is absent
                    let ext_press_fresh =
                        self.last_ext_press_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_press_fresh {
                        telem.esp_pressure_hpa = Some(sp.press_abs);
                    }
                    let ext_temp_fresh =
                        self.last_ext_temp_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_temp_fresh && (-60.0..=100.0).contains(&temp_c) {
                        telem.esp_temp_c = Some(temp_c);
                    }
                }
                self.record_msg_stat(
                    "SCALED_PRESSURE",
                    hdr.system_id,
                    hdr.component_id,
                    format!("press={:.2}hPa temp={:.2}C", sp.press_abs, temp_c),
                );
            }
            MavMessage::SCALED_PRESSURE2(sp) => {
                let press_ok = sp.press_abs.is_finite() && (200.0..=1200.0).contains(&sp.press_abs);
                let temp_c = sp.temperature as f32 * 0.01;
                if press_ok {
                    self.baro2_press_temp = Some((sp.press_abs, temp_c));
                    self.last_ext_press_at = Some(Instant::now());
                    telem.esp_pressure_hpa = Some(sp.press_abs);
                    let ext_temp_fresh =
                        self.last_ext_temp_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_temp_fresh && (-60.0..=100.0).contains(&temp_c) {
                        telem.esp_temp_c = Some(temp_c);
                    }
                    let ext_hum_fresh =
                        self.last_ext_hum_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_hum_fresh {
                        // Native AP_Baro_BMP280 lacks humidity sensor registers: publish 100% sentinel
                        telem.esp_humidity_pct = Some(100.0);
                    }
                }
                self.record_msg_stat(
                    "SCALED_PRESSURE2",
                    hdr.system_id,
                    hdr.component_id,
                    format!("ext press={:.2}hPa temp={:.2}C", sp.press_abs, temp_c),
                );
            }
            MavMessage::SCALED_PRESSURE3(sp) => {
                let press_ok = sp.press_abs.is_finite() && (200.0..=1200.0).contains(&sp.press_abs);
                let temp_c = sp.temperature as f32 * 0.01;
                if press_ok {
                    self.baro2_press_temp = Some((sp.press_abs, temp_c));
                    self.last_ext_press_at = Some(Instant::now());
                    telem.esp_pressure_hpa = Some(sp.press_abs);
                    let ext_temp_fresh =
                        self.last_ext_temp_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_temp_fresh && (-60.0..=100.0).contains(&temp_c) {
                        telem.esp_temp_c = Some(temp_c);
                    }
                    let ext_hum_fresh =
                        self.last_ext_hum_at.map(|t| t.elapsed() < Duration::from_secs(5)).unwrap_or(false);
                    if !ext_hum_fresh {
                        telem.esp_humidity_pct = Some(100.0);
                    }
                }
                self.record_msg_stat(
                    "SCALED_PRESSURE3",
                    hdr.system_id,
                    hdr.component_id,
                    format!("baro3 press={:.2}hPa temp={:.2}C", sp.press_abs, temp_c),
                );
            }
            MavMessage::HYGROMETER_SENSOR(hs) => {
                self.hygrometer_rx_count += 1;
                let temp_c = hs.temperature as f32 * 0.01;
                let hum_pct = hs.humidity as f32 * 0.01;
                let now = Instant::now();
                if hs.temperature != i16::MAX && (-60.0..=100.0).contains(&temp_c) {
                    telem.esp_temp_c = Some(temp_c);
                    self.last_ext_temp_at = Some(now);
                }
                if hs.humidity != u16::MAX && (0.0..=100.0).contains(&hum_pct) {
                    telem.esp_humidity_pct = Some(hum_pct);
                    self.last_ext_hum_at = Some(now);
                }
                self.record_msg_stat(
                    "HYGROMETER_SENSOR",
                    hdr.system_id,
                    hdr.component_id,
                    format!("id={} temp={:.2}C rh={:.1}%", hs.id, temp_c, hum_pct),
                );
            }
            MavMessage::FILE_TRANSFER_PROTOCOL(ftp) => {
                self.handle_mavftp_reply(&ftp.payload);
            }
            MavMessage::NAMED_VALUE_FLOAT(nv) => {
                let key: String = nv.name.iter().take_while(|&&c| c != 0).map(|&c| c as u8 as char).collect();
                let now = Instant::now();
                match key.as_str() {
                    "bme_chip" if nv.value.is_finite() => {
                        self.bme_chip_id = Some(nv.value.round().clamp(0.0, 255.0) as u8);
                    }
                    "temp_c" if nv.value.is_finite() => {
                        telem.esp_temp_c = Some(nv.value);
                        self.last_ext_temp_at = Some(now);
                    }
                    "hum_pct" if nv.value.is_finite() => {
                        telem.esp_humidity_pct = Some(nv.value.clamp(0.0, 100.0));
                        self.last_ext_hum_at = Some(now);
                    }
                    "press_hpa" if nv.value.is_finite() => {
                        telem.esp_pressure_hpa = Some(nv.value);
                        self.last_ext_press_at = Some(now);
                    }
                    "agl_ft" if nv.value.is_finite() => {
                        self.last_named_agl_at = Some(Instant::now());
                        telem.agl_ft = nv.value.max(0.0);
                    }
                    "rpi_temp_c" if nv.value.is_finite() => {
                        self.rpi_temp_c = Some(nv.value);
                        self.last_rpi_rx_at = Some(now);
                    }
                    "rpi_thrott" if nv.value.is_finite() => {
                        self.rpi_throttled = Some(nv.value.round().max(0.0) as u32);
                        self.last_rpi_rx_at = Some(now);
                    }
                    "lora_rssi" | "lora_snr" | "lora_freq" | "lora_kill" if nv.value.is_finite() => {
                        let mut frame =
                            self.mavlink_lora.as_ref().map(|(f, _)| f.clone()).unwrap_or_default();
                        match key.as_str() {
                            "lora_rssi" => frame.rssi_dbm = nv.value.clamp(-127.0, 0.0) as i16,
                            "lora_snr" => frame.snr_db = nv.value,
                            "lora_freq" => frame.freq_mhz = nv.value,
                            "lora_kill" => {
                                frame.state = if nv.value >= 0.9 {
                                    KillSwitchState::Triggered
                                } else if nv.value >= 0.4 {
                                    KillSwitchState::ArmedOk
                                } else {
                                    KillSwitchState::Unknown
                                };
                            }
                            _ => {}
                        }
                        let compliant = (865.0..=868.0).contains(&frame.freq_mhz)
                            || (433.05..=434.79).contains(&frame.freq_mhz)
                            || (2400.0..=2484.0).contains(&frame.freq_mhz);
                        frame.link_healthy = compliant && frame.state == KillSwitchState::ArmedOk;
                        self.mavlink_lora = Some((frame, Instant::now()));
                    }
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
                    if let Some(pkt) = self.pack_gcs_msg(&item, false) {
                        self.write_bytes_to_active_link(&pkt, false);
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
            MavMessage::LOG_ENTRY(le) => {
                let item = FcLogEntry {
                    id: le.id,
                    num_logs: le.num_logs,
                    time_utc: le.time_utc,
                    size_bytes: le.size,
                };
                if let Some(ex) = self.fc_logs.iter_mut().find(|x| x.id == le.id) {
                    *ex = item;
                } else {
                    self.fc_logs.push(item);
                    self.fc_logs.sort_by(|a, b| b.id.cmp(&a.id));
                }
                self.record_msg_stat(
                    "LOG_ENTRY",
                    hdr.system_id,
                    hdr.component_id,
                    format!("id={} size={}B logs={}", le.id, le.size, le.num_logs),
                );
            }
            MavMessage::LOG_DATA(ld) => {
                if self.log_dl_status.active && ld.id == self.log_dl_status.log_id {
                    let ofs = ld.ofs as usize;
                    let cnt = (ld.count as usize).min(90);
                    if ofs < self.log_dl_buf.len() && cnt > 0 {
                        let end = (ofs + cnt).min(self.log_dl_buf.len());
                        self.log_dl_buf[ofs..end].copy_from_slice(&ld.data[..end - ofs]);
                        let c_idx = ofs / 90;
                        if c_idx < self.log_dl_received_chunks.len() && !self.log_dl_received_chunks[c_idx] {
                            self.log_dl_received_chunks[c_idx] = true;
                            self.log_dl_status.received_bytes = self
                                .log_dl_status
                                .received_bytes
                                .saturating_add((end - ofs) as u32)
                                .min(self.log_dl_status.total_bytes);
                        }
                        if self.log_dl_received_chunks.iter().all(|&rx| rx) {
                            self.finish_log_download();
                        }
                    }
                }
            }
            MavMessage::MAG_CAL_PROGRESS(mp) => {
                self.mag_cal.active = true;
                self.mag_cal.compass_id = mp.compass_id;
                self.mag_cal.completion_pct = mp.completion_pct.min(100);
                self.mag_cal.status_text = format!("{:?} ({}%)", mp.cal_status, mp.completion_pct);
                self.record_msg_stat(
                    "MAG_CAL_PROGRESS",
                    hdr.system_id,
                    hdr.component_id,
                    format!("comp={} pct={}% {:?}", mp.compass_id, mp.completion_pct, mp.cal_status),
                );
            }
            MavMessage::MAG_CAL_REPORT(mr) => {
                self.mag_cal.active = false;
                self.mag_cal.compass_id = mr.compass_id;
                self.mag_cal.ofs = [mr.ofs_x, mr.ofs_y, mr.ofs_z];
                self.mag_cal.fitness = mr.fitness;
                self.mag_cal.success = mr.cal_status == MagCalStatus::MAG_CAL_SUCCESS;
                self.mag_cal.completion_pct =
                    if self.mag_cal.success { 100 } else { self.mag_cal.completion_pct };
                let sum = format!(
                    "Compass {} {:?} fit={:.2} ofs=[{:.1}, {:.1}, {:.1}] saved={}",
                    mr.compass_id, mr.cal_status, mr.fitness, mr.ofs_x, mr.ofs_y, mr.ofs_z, mr.autosaved
                );
                self.mag_cal.status_text = sum.clone();
                self.mag_cal.report_summary = Some(sum.clone());
                self.record_msg_stat("MAG_CAL_REPORT", hdr.system_id, hdr.component_id, sum);
            }
            MavMessage::COMMAND_ACK(ack) => {
                let s = format!("{:?} -> {:?}", ack.command, ack.result);
                self.last_command_ack = Some(s.clone());
                self.record_msg_stat("COMMAND_ACK", hdr.system_id, hdr.component_id, s);
            }
            MavMessage::PID_TUNING(pt) => {
                let sample = PidTuningSample {
                    t_s: self.start_time.elapsed().as_secs_f32(),
                    axis: pt.axis as u8,
                    desired: pt.desired,
                    achieved: pt.achieved,
                    ff: pt.FF,
                    p: pt.P,
                    i: pt.I,
                    d: pt.D,
                };
                if self.pid_history.len() >= 240 {
                    self.pid_history.pop_front();
                }
                self.pid_history.push_back(sample);
                self.record_msg_stat(
                    "PID_TUNING",
                    hdr.system_id,
                    hdr.component_id,
                    format!(
                        "ax={} des={:.1} ach={:.1} P={:.2} I={:.2} D={:.2}",
                        sample.axis, sample.desired, sample.achieved, sample.p, sample.i, sample.d
                    ),
                );
            }
            _ => {}
        }
        !is_companion_msg
    }

    fn poll_udp_socket(&mut self, primary: bool, telem: &mut NormalizedTelemetry) -> bool {
        let sock_opt = if primary { self.socket.take() } else { self.aux_udp_socket.take() };
        let Some(sock) = sock_opt else { return false };
        let mut buf = [0u8; 4096];
        while let Ok((len, peer)) = sock.recv_from(&mut buf) {
            if len == 0 {
                continue;
            }
            self.last_peer = Some(peer);
            if primary {
                self.udp_framer.push_bytes(&buf[..len]);
            } else {
                self.aux_udp_framer.push_bytes(&buf[..len]);
            }
        }
        if primary {
            self.socket = Some(sock);
        } else {
            self.aux_udp_socket = Some(sock);
        }
        if self.socket.is_none()
            && self.udp_bind_port > 0
            && self.last_udp_rebind_attempt.elapsed() >= Duration::from_millis(1500)
        {
            self.last_udp_rebind_attempt = Instant::now();
            if let Some(sock) = bind_nonblocking_udp(self.udp_bind_port) {
                self.socket = Some(sock);
                if self.aux_udp_socket.is_none() && self.udp_bind_port == 14550 {
                    self.aux_udp_socket = bind_nonblocking_udp(14540);
                }
                self.link_error = None;
            } else if self.link_error.is_none() {
                self.link_error = Some(format!(
                    "UDP :{} busy (close Mission Planner / QGC to auto-connect)",
                    self.udp_bind_port
                ));
            }
        }

        let mut got_sample = false;
        loop {
            let next = if primary { self.udp_framer.next_msg() } else { self.aux_udp_framer.next_msg() };
            let Some((ver, hdr, msg)) = next else { break };
            got_sample |= self.handle_decoded_msg(ver, hdr, msg, ActiveReplyPath::Udp, telem);
        }
        got_sample
    }

    fn poll_serial(&mut self, telem: &mut NormalizedTelemetry) -> bool {
        let Some(mut sp) = self.serial_port.take() else {
            return false;
        };
        let mut chunk = [0u8; 2048];
        let mut disconnect = false;
        loop {
            match sp.read(&mut chunk) {
                Ok(n) if n > 0 => self.serial_framer.push_bytes(&chunk[..n]),
                Ok(_) => break,
                Err(ref e) if e.kind() == ErrorKind::TimedOut || e.kind() == ErrorKind::WouldBlock => break,
                Err(e) => {
                    self.link_error = Some(format!("Serial disconnected: {}", e));
                    disconnect = true;
                    break;
                }
            }
        }
        if !disconnect {
            self.serial_port = Some(sp);
        } else {
            self.active_serial_port = None;
            self.active_serial_baud = None;
            self.probing_serial_port = None;
            self.probe_locked = false;
        }
        if self.socket.is_none()
            && self.udp_bind_port > 0
            && self.last_udp_rebind_attempt.elapsed() >= Duration::from_millis(1500)
        {
            self.last_udp_rebind_attempt = Instant::now();
            if let Some(sock) = bind_nonblocking_udp(self.udp_bind_port) {
                self.socket = Some(sock);
                if self.aux_udp_socket.is_none() && self.udp_bind_port == 14550 {
                    self.aux_udp_socket = bind_nonblocking_udp(14540);
                }
                self.link_error = None;
            } else if self.link_error.is_none() {
                self.link_error = Some(format!(
                    "UDP :{} busy (close Mission Planner / QGC to auto-connect)",
                    self.udp_bind_port
                ));
            }
        }

        let mut got_sample = false;
        while let Some((ver, hdr, msg)) = self.serial_framer.next_msg() {
            got_sample |= self.handle_decoded_msg(ver, hdr, msg, ActiveReplyPath::Serial, telem);
        }
        got_sample
    }

    fn poll_tcp(&mut self, telem: &mut NormalizedTelemetry) -> bool {
        if let LinkMode::Tcp { ref addr } = self.link_mode.clone() {
            if self.tcp_stream.is_none() && self.last_tcp_attempt.elapsed() >= Duration::from_secs(2) {
                self.try_connect_tcp(addr);
            }
        }
        let Some(mut stream) = self.tcp_stream.take() else {
            return false;
        };
        let mut chunk = [0u8; 2048];
        let mut drop_conn = false;
        loop {
            match stream.read(&mut chunk) {
                Ok(0) => {
                    self.link_error = Some("TCP remote closed connection".to_string());
                    drop_conn = true;
                    break;
                }
                Ok(n) => self.tcp_framer.push_bytes(&chunk[..n]),
                Err(ref e) if e.kind() == ErrorKind::WouldBlock || e.kind() == ErrorKind::TimedOut => break,
                Err(e) => {
                    self.link_error = Some(format!("TCP read error: {}", e));
                    drop_conn = true;
                    break;
                }
            }
        }
        if !drop_conn {
            self.tcp_stream = Some(stream);
        }
        if self.socket.is_none()
            && self.udp_bind_port > 0
            && self.last_udp_rebind_attempt.elapsed() >= Duration::from_millis(1500)
        {
            self.last_udp_rebind_attempt = Instant::now();
            if let Some(sock) = bind_nonblocking_udp(self.udp_bind_port) {
                self.socket = Some(sock);
                if self.aux_udp_socket.is_none() && self.udp_bind_port == 14550 {
                    self.aux_udp_socket = bind_nonblocking_udp(14540);
                }
                self.link_error = None;
            } else if self.link_error.is_none() {
                self.link_error = Some(format!(
                    "UDP :{} busy (close Mission Planner / QGC to auto-connect)",
                    self.udp_bind_port
                ));
            }
        }

        let mut got_sample = false;
        while let Some((ver, hdr, msg)) = self.tcp_framer.next_msg() {
            got_sample |= self.handle_decoded_msg(ver, hdr, msg, ActiveReplyPath::Tcp, telem);
        }
        got_sample
    }

    fn step_auto_state_machine(&mut self) {
        let udp_fresh = self.last_udp_rx_at.map(|t| t.elapsed() < Duration::from_secs(2)).unwrap_or(false);
        let stream_fresh =
            self.last_stream_rx_at.map(|t| t.elapsed() < Duration::from_secs(4)).unwrap_or(false);

        match self.link_mode.clone() {
            LinkMode::Auto => {
                if udp_fresh && self.serial_port.is_none() {
                    self.active_link_label = format!("UDP :{}", self.udp_bind_port);
                    return;
                }
                if self.probe_locked {
                    if !stream_fresh && self.serial_port.is_some() {
                        // Dongle went silent / hot-unplugged -> re-enter auto-probe
                        self.close_streams();
                        self.probe_locked = false;
                        self.last_port_scan = Instant::now() - Duration::from_secs(5);
                        self.link_error = Some("Telemetry silent >4s — re-scanning USB/UDP...".to_string());
                    }
                    return;
                }
                if self.serial_port.is_some() {
                    if self.probe_started_at.elapsed() >= Duration::from_millis(450) {
                        self.advance_probe(true);
                    }
                } else if self.last_port_scan.elapsed() >= Duration::from_millis(1600) {
                    self.last_port_scan = Instant::now();
                    self.rebuild_probe_queue();
                    if !self.probe_queue.is_empty() {
                        self.advance_probe(false);
                    }
                }
            }
            LinkMode::Serial { port, baud: None } => {
                if self.probe_locked && !stream_fresh && self.serial_port.is_some() {
                    self.probe_locked = false;
                }
                if !self.probe_locked
                    && (self.serial_port.is_none()
                        || self.probe_started_at.elapsed() >= Duration::from_millis(850))
                {
                    if self.probe_idx >= self.probe_queue.len() {
                        self.probe_idx = 0;
                    }
                    if self.probe_queue.is_empty() {
                        self.probe_queue =
                            STANDARD_BAUDS.iter().copied().map(|b| (port.clone(), b)).collect();
                    }
                    self.advance_probe(true);
                }
            }
            _ => {}
        }
    }

    pub fn poll_into(&mut self, telem: &mut NormalizedTelemetry) {
        if let Some(last) = self.last_rx_at {
            if last.elapsed().as_secs_f32() > 1.5 {
                telem.telemetry_live = false;
                telem.ekf_healthy = false;
                telem.armed = false;
                telem.flight_mode = "NO LINK".to_string();
            }
        }

        if self.socket.is_none()
            && self.udp_bind_port > 0
            && self.last_udp_rebind_attempt.elapsed() >= Duration::from_millis(1500)
        {
            self.last_udp_rebind_attempt = Instant::now();
            if let Some(sock) = bind_nonblocking_udp(self.udp_bind_port) {
                self.socket = Some(sock);
                if self.aux_udp_socket.is_none() && self.udp_bind_port == 14550 {
                    self.aux_udp_socket = bind_nonblocking_udp(14540);
                }
                self.link_error = None;
            } else if self.link_error.is_none() {
                self.link_error = Some(format!(
                    "UDP :{} busy (close Mission Planner / QGC to auto-connect)",
                    self.udp_bind_port
                ));
            }
        }

        let mut got_sample = false;
        got_sample |= self.poll_udp_socket(true, telem);
        got_sample |= self.poll_udp_socket(false, telem);
        got_sample |= self.poll_serial(telem);
        got_sample |= self.poll_tcp(telem);

        self.step_auto_state_machine();
        self.step_safe_kill(telem.armed, telem.agl_ft / 3.28084);
        self.maybe_send_passive_wakeup();
        if self.log_dl_status.active && self.last_log_req_at.elapsed() >= Duration::from_millis(250) {
            self.pump_log_download_requests();
        }
        if self.ftp_status.active && self.ftp_last_tx_at.elapsed() >= Duration::from_millis(1200) {
            self.pump_mavftp_retry();
        }

        let now_s = self.start_time.elapsed().as_secs_f32();
        self.adsb_targets.retain(|t| now_s - t.last_seen_s < 15.0);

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

    fn send_raw_mav_msg(&mut self, msg: &MavMessage) {
        let Some(out) = self.pack_gcs_msg(msg, false) else {
            return;
        };
        match self.reply_path {
            ActiveReplyPath::Serial => {
                if let Some(ref mut sp) = self.serial_port {
                    let _ = sp.write_all(&out);
                }
            }
            ActiveReplyPath::Tcp => {
                if let Some(ref mut tcp) = self.tcp_stream {
                    let _ = tcp.write_all(&out);
                }
            }
            ActiveReplyPath::Udp | ActiveReplyPath::None => {
                if let Some(ref mut sp) = self.serial_port {
                    let _ = sp.write_all(&out);
                } else if let Some(ref mut tcp) = self.tcp_stream {
                    let _ = tcp.write_all(&out);
                } else if let (Some(ref sock), Some(peer)) = (&self.socket, self.last_peer) {
                    let _ = sock.send_to(&out, peer);
                }
            }
        }
    }

    fn send_bench_msg(&mut self, mode: OperatingMode, msg: &MavMessage) -> Result<(), AutopilotError> {
        if mode == OperatingMode::CompetitionReadOnly {
            return Err(AutopilotError::CompetitionWriteBlocked);
        }
        self.send_raw_mav_msg(msg);
        Ok(())
    }

    /// Read-only parameter sync (`PARAM_REQUEST_LIST`) usable even when Bench writes are locked.
    pub fn send_readonly_param_sync(&mut self) {
        self.param_sync_in_progress = true;
        let msg = MavMessage::PARAM_REQUEST_LIST(mavlink::ardupilotmega::PARAM_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_raw_mav_msg(&msg);
    }

    /// Fast read-only targeted fetch (`PARAM_REQUEST_READ`, `param_index = -1`) for specific param names.
    pub fn send_param_request_read(&mut self, names: &[&str]) {
        for &name in names {
            let mut param_id = [0u8; 16];
            for (i, b) in name.as_bytes().iter().take(16).enumerate() {
                param_id[i] = *b;
            }
            let msg = MavMessage::PARAM_REQUEST_READ(mavlink::ardupilotmega::PARAM_REQUEST_READ_DATA {
                param_index: -1,
                target_system: 1,
                target_component: 1,
                param_id,
            });
            self.send_raw_mav_msg(&msg);
        }
    }

    /// Read-only request for onboard FC DataFlash log directory (`LOG_REQUEST_LIST`).
    pub fn request_log_list(&mut self) {
        self.fc_logs.clear();
        self.log_dl_status.error = None;
        let msg = MavMessage::LOG_REQUEST_LIST(mavlink::ardupilotmega::LOG_REQUEST_LIST_DATA {
            start: 0,
            end: 0xFFFF,
            target_system: 1,
            target_component: 1,
        });
        self.send_raw_mav_msg(&msg);
    }

    pub fn start_log_download(&mut self, log_id: u16, out_dir: &str) {
        let Some(entry) = self.fc_logs.iter().find(|e| e.id == log_id).cloned() else {
            self.log_dl_status.error = Some(format!("Log #{} not found in FC directory", log_id));
            return;
        };
        if entry.size_bytes == 0 || entry.size_bytes > 64 * 1024 * 1024 {
            self.log_dl_status.error =
                Some(format!("Log #{} size {}B unsupported", log_id, entry.size_bytes));
            return;
        }
        let n_chunks = ((entry.size_bytes as usize) + 89) / 90;
        self.log_dl_buf = vec![0u8; entry.size_bytes as usize];
        self.log_dl_received_chunks = vec![false; n_chunks];
        self.log_dl_out_dir = out_dir.to_string();
        self.log_dl_status = FcLogDownloadStatus {
            active: true,
            log_id,
            received_bytes: 0,
            total_bytes: entry.size_bytes,
            saved_path: None,
            report_summary: None,
            error: None,
        };
        self.pump_log_download_requests();
    }

    pub fn cancel_log_download(&mut self) {
        if self.log_dl_status.active {
            self.log_dl_status.active = false;
            let end = MavMessage::LOG_REQUEST_END(mavlink::ardupilotmega::LOG_REQUEST_END_DATA {
                target_system: 1,
                target_component: 1,
            });
            self.send_raw_mav_msg(&end);
        }
    }

    fn pump_log_download_requests(&mut self) {
        self.last_log_req_at = Instant::now();
        let window = match self.active_serial_baud {
            Some(b) if b <= 115_200 => 2usize,
            _ => 8usize,
        };
        let Some(first_missing) = self.log_dl_received_chunks.iter().position(|&rx| !rx) else {
            self.finish_log_download();
            return;
        };
        let mut end_missing = first_missing;
        while end_missing < self.log_dl_received_chunks.len()
            && !self.log_dl_received_chunks[end_missing]
            && (end_missing - first_missing) < window
        {
            end_missing += 1;
        }
        let ofs = (first_missing * 90) as u32;
        let count = ((end_missing * 90).min(self.log_dl_buf.len()) - ofs as usize) as u32;
        let req = MavMessage::LOG_REQUEST_DATA(mavlink::ardupilotmega::LOG_REQUEST_DATA_DATA {
            ofs,
            count,
            id: self.log_dl_status.log_id,
            target_system: 1,
            target_component: 1,
        });
        self.send_raw_mav_msg(&req);
    }

    fn finish_log_download(&mut self) {
        self.log_dl_status.active = false;
        let end = MavMessage::LOG_REQUEST_END(mavlink::ardupilotmega::LOG_REQUEST_END_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_raw_mav_msg(&end);
        let dir = std::path::PathBuf::from(&self.log_dl_out_dir);
        let _ = std::fs::create_dir_all(&dir);
        let path = dir.join(format!("fc_log_{}.bin", self.log_dl_status.log_id));
        match std::fs::write(&path, &self.log_dl_buf) {
            Ok(()) => {
                self.log_dl_status.saved_path = Some(path.to_string_lossy().to_string());
                if let Ok(rep) = parse_flight_log_header(&self.log_dl_buf) {
                    self.log_dl_status.report_summary = Some(format!(
                        "{}: {} packets, FMT={}, MaxVibe={:.1}m/s², EKF warn={}",
                        rep.format,
                        rep.sample_count,
                        rep.fmt_types_found,
                        rep.max_vibe_mps2,
                        rep.ekf_warnings
                    ));
                } else {
                    self.log_dl_status.report_summary =
                        Some(format!("Saved {} KB to {}", self.log_dl_buf.len() / 1024, path.display()));
                }
            }
            Err(e) => {
                self.log_dl_status.error = Some(format!("Failed saving log: {}", e));
            }
        }
    }

    /// Erases all onboard DataFlash logs on the FC (`LOG_ERASE`, Bench Mode only).
    pub fn erase_all_fc_logs(&mut self, mode: OperatingMode) -> Result<(), AutopilotError> {
        let msg = MavMessage::LOG_ERASE(mavlink::ardupilotmega::LOG_ERASE_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_bench_msg(mode, &msg)?;
        self.fc_logs.clear();
        Ok(())
    }

    /// Starts 6-axis accelerometer (`simple_level=false`) or simple level (`simple_level=true`) calibration.
    pub fn send_accel_cal_start(
        &mut self,
        mode: OperatingMode,
        simple_level: bool,
    ) -> Result<(), AutopilotError> {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: 0.0,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: if simple_level { 2.0 } else { 1.0 },
            param6: 0.0,
            param7: 0.0,
            command: MavCmd::MAV_CMD_PREFLIGHT_CALIBRATION,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Confirms current vehicle pose during 6-axis accelerometer calibration (`1=Level .. 6=Back`).
    pub fn send_accel_cal_pos(&mut self, mode: OperatingMode, pos_1to6: u8) -> Result<(), AutopilotError> {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: (pos_1to6.clamp(1, 6)) as f32,
            param2: 0.0,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: MavCmd::MAV_CMD_ACCELCAL_VEHICLE_POS,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Triggers onboard magnetometer calibration (`action`: 0=Start, 1=Accept, 2=Cancel).
    pub fn send_mag_cal_cmd(&mut self, mode: OperatingMode, action: u8) -> Result<(), AutopilotError> {
        let (cmd, p1, p2, p3, p4) = match action {
            1 => (MavCmd::MAV_CMD_DO_ACCEPT_MAG_CAL, 0.0, 0.0, 0.0, 0.0),
            2 => (MavCmd::MAV_CMD_DO_CANCEL_MAG_CAL, 0.0, 0.0, 0.0, 0.0),
            _ => {
                self.mag_cal = MagCalFeedback {
                    active: true,
                    status_text: "Starting onboard Mag Cal...".to_string(),
                    ..Default::default()
                };
                (MavCmd::MAV_CMD_DO_START_MAG_CAL, 0.0, 1.0, 1.0, 0.0)
            }
        };
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: p1,
            param2: p2,
            param3: p3,
            param4: p4,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: cmd,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Requests full FC parameter list (Bench Mode only; blocked in Competition Mode).
    pub fn send_param_request_list(&mut self, mode: OperatingMode) -> Result<(), AutopilotError> {
        let msg = MavMessage::PARAM_REQUEST_LIST(mavlink::ardupilotmega::PARAM_REQUEST_LIST_DATA {
            target_system: 1,
            target_component: 1,
        });
        self.send_bench_msg(mode, &msg)
    }

    /// Writes a single FC parameter (`PARAM_SET`) in Bench Mode.
    pub fn send_param_set(
        &mut self,
        mode: OperatingMode,
        name: &str,
        value: f32,
    ) -> Result<(), AutopilotError> {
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
        &mut self,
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
        &mut self,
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
    pub fn send_servo_set(
        &mut self,
        mode: OperatingMode,
        servo_1based: u8,
        pwm_us: u16,
    ) -> Result<(), AutopilotError> {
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
    pub fn send_reboot_fc(&mut self, mode: OperatingMode) -> Result<(), AutopilotError> {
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

    /// Trigger safe-kill sequence: hover 2.0s (`LOITER` w/ GPS, else `ALT_HOLD`) -> `LAND` (`9`) -> disarm.
    pub fn trigger_safe_land_kill(&mut self) {
        if self.safe_kill_stage != SafeKillStage::Idle {
            return;
        }
        self.safe_kill_hover_mode = if self.last_gps_sats >= 6 { 5.0 } else { 2.0 };
        self.safe_kill_stage = SafeKillStage::HoverWait;
        self.safe_kill_started_at = Some(Instant::now());
        self.safe_kill_land_started_at = None;
        self.safe_kill_last_tx_at = Instant::now();
        self.send_do_set_mode(self.safe_kill_hover_mode);
    }

    pub fn cancel_safe_kill(&mut self) {
        self.safe_kill_stage = SafeKillStage::Idle;
        self.safe_kill_started_at = None;
        self.safe_kill_land_started_at = None;
    }

    fn send_do_set_mode(&mut self, custom_mode: f32) {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: 1.0, // MAV_MODE_FLAG_CUSTOM_MODE_ENABLED
            param2: custom_mode,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: MavCmd::MAV_CMD_DO_SET_MODE,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_raw_mav_msg(&msg);
    }

    fn send_do_set_mode_land(&mut self) {
        self.send_do_set_mode(9.0);
    }

    fn send_disarm_cmd(&mut self, force_magic: f32) {
        let msg = MavMessage::COMMAND_LONG(mavlink::ardupilotmega::COMMAND_LONG_DATA {
            param1: 0.0,
            param2: force_magic,
            param3: 0.0,
            param4: 0.0,
            param5: 0.0,
            param6: 0.0,
            param7: 0.0,
            command: MavCmd::MAV_CMD_COMPONENT_ARM_DISARM,
            target_system: 1,
            target_component: 1,
            confirmation: 0,
        });
        self.send_raw_mav_msg(&msg);
    }

    /// Advance 2s-Hover -> Safe-Land -> Disarm state machine on each poll tick (never requires BenchMode).
    pub fn step_safe_kill(&mut self, armed: bool, agl_m: f32) {
        let Some(started) = self.safe_kill_started_at else {
            return;
        };
        let elapsed = started.elapsed();
        match self.safe_kill_stage {
            SafeKillStage::Idle => {}
            SafeKillStage::HoverWait => {
                if elapsed >= Duration::from_secs(2) {
                    self.safe_kill_stage = SafeKillStage::LandSent;
                    self.safe_kill_land_started_at = Some(Instant::now());
                    self.safe_kill_last_tx_at = Instant::now();
                    self.send_do_set_mode_land();
                } else if self.safe_kill_last_tx_at.elapsed() >= Duration::from_millis(400) {
                    self.safe_kill_last_tx_at = Instant::now();
                    self.send_do_set_mode(self.safe_kill_hover_mode);
                }
            }
            SafeKillStage::LandSent => {
                let land_elapsed = self.safe_kill_land_started_at.map(|t| t.elapsed()).unwrap_or(elapsed);
                // Keep LAND sent for at least 350ms so FC logs mode change before checking touchdown
                if land_elapsed >= Duration::from_millis(350)
                    && (self.landed_state == 1
                        || (!armed && land_elapsed >= Duration::from_millis(600))
                        || (agl_m <= 0.25 && land_elapsed >= Duration::from_millis(1800)))
                {
                    self.safe_kill_stage = SafeKillStage::DisarmSent;
                    self.safe_kill_last_tx_at = Instant::now();
                    self.send_disarm_cmd(0.0);
                } else if self.safe_kill_last_tx_at.elapsed() >= Duration::from_millis(400) {
                    self.safe_kill_last_tx_at = Instant::now();
                    self.send_do_set_mode_land();
                }
            }
            SafeKillStage::DisarmSent => {
                let land_elapsed = self.safe_kill_land_started_at.map(|t| t.elapsed()).unwrap_or(elapsed);
                if !armed && land_elapsed >= Duration::from_millis(900) {
                    return;
                }
                if self.safe_kill_last_tx_at.elapsed() >= Duration::from_millis(400) {
                    self.safe_kill_last_tx_at = Instant::now();
                    self.send_disarm_cmd(0.0);
                }
            }
        }
    }

    /// Explicit operator Hard Force Cut (`MAV_CMD_COMPONENT_ARM_DISARM` with magic `21196.0`).
    pub fn send_hard_kill_fc(&mut self) {
        self.cancel_safe_kill();
        self.send_disarm_cmd(21196.0);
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

    /// Saves loaded FC parameters to a local timestamped `.param` backup file before bench changes.
    pub fn backup_params_to_file(&self, out_dir: &str) -> Result<String, String> {
        let dir = std::path::PathBuf::from(out_dir);
        std::fs::create_dir_all(&dir).map_err(|e| e.to_string())?;
        let epoch_s = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let path = dir.join(format!("fc_backup_{epoch_s}.param"));
        let mut keys: Vec<(&String, &f32)> = self.params.iter().collect();
        keys.sort_by(|a, b| a.0.cmp(b.0));
        let mut body = String::from("# ISDC 2027 Pixhawk Parameter Backup\n");
        for (k, v) in keys {
            body.push_str(&format!("{k},{v}\n"));
        }
        std::fs::write(&path, body).map_err(|e| e.to_string())?;
        Ok(path.to_string_lossy().to_string())
    }

    fn send_mavftp_frame(&mut self, payload: [u8; 251]) {
        let msg = MavMessage::FILE_TRANSFER_PROTOCOL(mavlink::ardupilotmega::FILE_TRANSFER_PROTOCOL_DATA {
            target_network: 0,
            target_system: 1,
            target_component: 1,
            payload,
        });
        let _ = self.send_bench_msg(self.ftp_mode, &msg);
        self.ftp_last_tx_at = Instant::now();
    }

    fn dispatch_current_mavftp_step(&mut self) {
        self.ftp_seq = self.ftp_seq.wrapping_add(1);
        match self.ftp_stage {
            MavFtpStage::Idle => {}
            MavFtpStage::ResetSessions => {
                self.ftp_status.stage = "Resetting stale MAVFTP sessions...".to_string();
                let p = build_mavftp_payload(self.ftp_seq, 0, MAVFTP_OP_RESET_SESSIONS, 0, 0, &[]);
                self.send_mavftp_frame(p);
            }
            MavFtpStage::MkdirApm => {
                self.ftp_status.stage = "Checking SD /APM directory...".to_string();
                let p = build_mavftp_payload(self.ftp_seq, 0, MAVFTP_OP_CREATE_DIRECTORY, 0, 0, b"APM");
                self.send_mavftp_frame(p);
            }
            MavFtpStage::MkdirScripts => {
                self.ftp_status.stage = "Checking SD /APM/scripts directory...".to_string();
                let p =
                    build_mavftp_payload(self.ftp_seq, 0, MAVFTP_OP_CREATE_DIRECTORY, 0, 0, b"APM/scripts");
                self.send_mavftp_frame(p);
            }
            MavFtpStage::CreateFile => {
                self.ftp_status.stage = "Creating APM/scripts/bme280_atmo.lua...".to_string();
                let p = build_mavftp_payload(
                    self.ftp_seq,
                    0,
                    MAVFTP_OP_CREATE_FILE,
                    0,
                    0,
                    b"APM/scripts/bme280_atmo.lua",
                );
                self.send_mavftp_frame(p);
            }
            MavFtpStage::WriteChunks => {
                let total = self.ftp_payload_bytes.len();
                let end = (self.ftp_offset + 239).min(total);
                let chunk = self.ftp_payload_bytes[self.ftp_offset..end].to_vec();
                self.ftp_chunk_len = chunk.len();
                self.ftp_status.stage = format!("Uploading Lua ({}/{total} B)...", end);
                let p = build_mavftp_payload(
                    self.ftp_seq,
                    self.ftp_session,
                    MAVFTP_OP_WRITE_FILE,
                    0,
                    self.ftp_offset as u32,
                    &chunk,
                );
                self.send_mavftp_frame(p);
            }
            MavFtpStage::TerminateSession => {
                self.ftp_status.stage = "Closing & verifying MAVFTP session...".to_string();
                let p = build_mavftp_payload(
                    self.ftp_seq,
                    self.ftp_session,
                    MAVFTP_OP_TERMINATE_SESSION,
                    0,
                    0,
                    &[],
                );
                self.send_mavftp_frame(p);
            }
        }
    }

    fn pump_mavftp_retry(&mut self) {
        if self.ftp_retries >= 4 {
            let stage = self.ftp_status.stage.clone();
            self.ftp_stage = MavFtpStage::Idle;
            self.ftp_status.active = false;
            self.ftp_status.failed = true;
            self.ftp_status.error = Some(format!(
                "MAVFTP timeout during '{stage}' (no FC SD card or link lost; params untouched)"
            ));
            return;
        }
        self.ftp_retries += 1;
        self.dispatch_current_mavftp_step();
    }

    fn handle_mavftp_reply(&mut self, payload: &[u8; 251]) {
        if !self.ftp_status.active {
            return;
        }
        let session = payload[2];
        let opcode = payload[3];
        let size = payload[4] as usize;
        let req_op = payload[5];
        let err_code = if size >= 1 { payload[12] } else { 0 };
        let posix_errno = if size >= 2 { payload[13] } else { 0 };

        let expected_req = match self.ftp_stage {
            MavFtpStage::ResetSessions => MAVFTP_OP_RESET_SESSIONS,
            MavFtpStage::MkdirApm | MavFtpStage::MkdirScripts => MAVFTP_OP_CREATE_DIRECTORY,
            MavFtpStage::CreateFile => MAVFTP_OP_CREATE_FILE,
            MavFtpStage::WriteChunks => MAVFTP_OP_WRITE_FILE,
            MavFtpStage::TerminateSession => MAVFTP_OP_TERMINATE_SESSION,
            MavFtpStage::Idle => return,
        };
        if req_op != 0 && req_op != expected_req {
            return;
        }

        // Handle NAK cleanly: Mkdir allows FileExists (8) or FailErrno (2, e.g. errno=17 or 0 on ChibiOS FATFS); CreateFile verifies real SD presence
        if opcode == MAVFTP_OP_NAK {
            let dir_exists_ok = matches!(self.ftp_stage, MavFtpStage::MkdirApm | MavFtpStage::MkdirScripts)
                && (err_code == 8 || err_code == 2);
            if self.ftp_stage == MavFtpStage::ResetSessions || dir_exists_ok {
                self.advance_mavftp_stage(session);
                return;
            }
            self.ftp_stage = MavFtpStage::Idle;
            self.ftp_status.active = false;
            self.ftp_status.failed = true;
            self.ftp_status.error = Some(format!(
                "FC MAVFTP NAK op={req_op} err={err_code} errno={posix_errno} (Check microSD card in Pixhawk; params untouched)"
            ));
            return;
        }
        if opcode == MAVFTP_OP_ACK {
            self.advance_mavftp_stage(session);
        }
    }

    fn advance_mavftp_stage(&mut self, ack_session: u8) {
        self.ftp_retries = 0;
        match self.ftp_stage {
            MavFtpStage::ResetSessions => {
                self.ftp_stage = MavFtpStage::MkdirApm;
                self.dispatch_current_mavftp_step();
            }
            MavFtpStage::MkdirApm => {
                self.ftp_stage = MavFtpStage::MkdirScripts;
                self.dispatch_current_mavftp_step();
            }
            MavFtpStage::MkdirScripts => {
                self.ftp_stage = MavFtpStage::CreateFile;
                self.dispatch_current_mavftp_step();
            }
            MavFtpStage::CreateFile => {
                self.ftp_session = ack_session;
                self.ftp_offset = 0;
                self.ftp_stage = MavFtpStage::WriteChunks;
                self.dispatch_current_mavftp_step();
            }
            MavFtpStage::WriteChunks => {
                self.ftp_offset = (self.ftp_offset + self.ftp_chunk_len).min(self.ftp_payload_bytes.len());
                self.ftp_status.bytes_written = self.ftp_offset;
                if self.ftp_offset >= self.ftp_payload_bytes.len() {
                    self.ftp_stage = MavFtpStage::TerminateSession;
                }
                self.dispatch_current_mavftp_step();
            }
            MavFtpStage::TerminateSession => {
                if self.ftp_offset != self.ftp_payload_bytes.len() {
                    self.ftp_stage = MavFtpStage::Idle;
                    self.ftp_status.active = false;
                    self.ftp_status.failed = true;
                    self.ftp_status.error =
                        Some("Byte count mismatch after MAVFTP close; FC params left untouched".to_string());
                    return;
                }
                // Atomic commit: disable native Baro2 I2C polling (BARO_PROBE_EXT=0) so unified Lua emits #137+#12920 cleanly
                let mode = self.ftp_mode;
                let _ = self.send_param_set(mode, "SCR_ENABLE", 1.0);
                let _ = self.send_param_set(mode, "BARO_PROBE_EXT", 0.0);
                self.ftp_stage = MavFtpStage::Idle;
                self.ftp_status.active = false;
                self.ftp_status.completed = true;
                self.ftp_status.stage = format!(
                    "Uploaded {} B -> APM/scripts/bme280_atmo.lua & set SCR_ENABLE=1, BARO_PROBE_EXT=0. Reboot FC!",
                    self.ftp_payload_bytes.len()
                );
            }
            MavFtpStage::Idle => {}
        }
    }

    /// Starts safe, atomic MAVFTP upload of `bme280_atmo.lua` to Pixhawk SD card (Bench Mode + Disarmed).
    pub fn start_bme280_lua_deploy(
        &mut self,
        mode: OperatingMode,
        armed: bool,
        out_dir: &str,
    ) -> Result<(), String> {
        guard_fc_write(mode, &LoraInterlockFrame::default(), false).map_err(|e| e.to_string())?;
        if armed {
            return Err("Refusing SD/param modification while ARMED".to_string());
        }
        let backup_path = self.backup_params_to_file(out_dir)?;
        let bytes = BME280_LUA_SCRIPT.as_bytes().to_vec();
        self.ftp_mode = mode;
        self.ftp_payload_bytes = bytes;
        self.ftp_session = 0;
        self.ftp_offset = 0;
        self.ftp_chunk_len = 0;
        self.ftp_retries = 0;
        self.ftp_status = MavFtpUploadStatus {
            active: true,
            completed: false,
            failed: false,
            stage: "Saved FC backup; starting MAVFTP session...".to_string(),
            bytes_written: 0,
            total_bytes: self.ftp_payload_bytes.len(),
            backup_path: Some(backup_path),
            error: None,
        };
        self.ftp_stage = MavFtpStage::ResetSessions;
        self.dispatch_current_mavftp_step();
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn framer_decodes_fragmented_v1_and_v2_and_resyncs_noise() {
        let hb = MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
            custom_mode: 4,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: MavModeFlag::MAV_MODE_FLAG_SAFETY_ARMED,
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 7 };

        let mut v1_pkt = Vec::new();
        mavlink::write_v1_msg(&mut v1_pkt, hdr, &hb).unwrap();

        let rs = MavMessage::RADIO_STATUS(mavlink::ardupilotmega::RADIO_STATUS_DATA {
            rxerrors: 2,
            fixed: 1,
            rssi: 175,
            remrssi: 168,
            txbuf: 92,
            noise: 45,
            remnoise: 48,
        });
        let mut v2_pkt = Vec::new();
        mavlink::write_v2_msg(&mut v2_pkt, hdr, &rs).unwrap();

        let mut wire = vec![0xAA, 0xFE, 0x05, 0x11]; // Corrupted noise including stray 0xFE!
        wire.extend_from_slice(&v1_pkt);
        wire.extend_from_slice(&v2_pkt);

        let mut framer = MavlinkStreamFramer::default();
        let mut decoded = Vec::new();
        for chunk in wire.chunks(3) {
            framer.push_bytes(chunk);
            while let Some((ver, h, m)) = framer.next_msg() {
                decoded.push((ver, h.system_id, m));
            }
        }
        assert_eq!(decoded.len(), 2);
        assert_eq!(decoded[0].0, 1);
        assert!(matches!(decoded[0].2, MavMessage::HEARTBEAT(_)));
        assert_eq!(decoded[1].0, 2);
        assert!(matches!(decoded[1].2, MavMessage::RADIO_STATUS(_)));
    }

    #[test]
    fn usb_vid_prioritizes_sik_vs_pixhawk_cdc_and_validates_custom_bauds() {
        let (prio_px, bauds_px) = candidate_bauds_for_usb(Some(0x2DAE), "CubeOrange");
        let (prio_sik, bauds_sik) = candidate_bauds_for_usb(Some(0x10C4), "Silicon Labs CP210x");
        assert_eq!(prio_px, 0);
        assert_eq!(bauds_px[0], 115_200);
        assert_eq!(prio_sik, 1);
        assert_eq!(bauds_sik[0], 57_600);
        assert!(bauds_sik.contains(&921_600));
        assert!(is_valid_baud(57_600));
        assert!(is_valid_baud(1_500_000));
        assert!(!is_valid_baud(300));
        assert!(!is_valid_baud(9_999_999));
    }

    #[test]
    fn radio_status_and_auto_rate_selection_behave_safely() {
        let mut reader = MavlinkUdpReader::bind(0);
        reader.active_serial_baud = Some(57_600);
        assert_eq!(reader.effective_stream_hz(), Some(5));
        reader.active_serial_baud = Some(921_600);
        assert_eq!(reader.effective_stream_hz(), Some(15));
        reader.set_rate_profile(StreamRateProfile::SilentRxOnly);
        assert_eq!(reader.effective_stream_hz(), None);

        let mut telem = NormalizedTelemetry::default();
        let rs = MavMessage::RADIO_STATUS(mavlink::ardupilotmega::RADIO_STATUS_DATA {
            rxerrors: 4,
            fixed: 1,
            rssi: 180,
            remrssi: 165,
            txbuf: 88,
            noise: 40,
            remnoise: 42,
        });
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 68, sequence: 0 };
        let live = reader.handle_decoded_msg(2, hdr, rs, ActiveReplyPath::Serial, &mut telem);
        assert!(!live);
        assert_eq!(reader.radio_health.rssi, 180);
        assert_eq!(reader.radio_health.remrssi, 165);
        assert_eq!(reader.radio_health.txbuf_pct, 88);
        assert!(!is_valid_gps_coord(0.0, 0.0));
        assert!(is_valid_gps_coord(12.8231, 77.5102));
    }

    #[test]
    fn altitude_sources_do_not_fight_between_vfr_hud_and_global_position() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        // Simulated real Pixhawk indoors: GLOBAL_POSITION_INT.relative_alt = 0.25m (~0.82 ft),
        // while VFR_HUD.alt = 5.10m (~16.73 ft baro offset). VFR_HUD must NOT overwrite relative_alt!
        let gp = MavMessage::GLOBAL_POSITION_INT(mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 100,
            lat: 0,
            lon: 0,
            alt: 900_000,
            relative_alt: 250,
            vx: 0,
            vy: 0,
            vz: 0,
            hdg: 0,
        });
        reader.handle_decoded_msg(2, hdr, gp, ActiveReplyPath::Serial, &mut telem);
        assert!((telem.agl_ft - 0.8202).abs() < 0.05);

        let vfr = MavMessage::VFR_HUD(mavlink::ardupilotmega::VFR_HUD_DATA {
            airspeed: 0.0,
            groundspeed: 0.0,
            alt: 5.10,
            climb: 0.0,
            heading: 338,
            throttle: 0,
        });
        reader.handle_decoded_msg(2, hdr, vfr, ActiveReplyPath::Serial, &mut telem);
        assert!((telem.agl_ft - 0.8202).abs() < 0.05);

        // Regression test from real indoor Pixhawk bench capture:
        // No GPS fix (0,0), landed_state=1 (ON_GROUND), VFR_HUD=-0.17m, but GLOBAL_POSITION_INT.rel=15.01m.
        let mut r2 = MavlinkUdpReader::bind(0);
        let mut t2 = NormalizedTelemetry::default();
        r2.handle_decoded_msg(
            2,
            hdr,
            MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
                custom_mode: 9,
                mavtype: MavType::MAV_TYPE_QUADROTOR,
                autopilot: mavlink::ardupilotmega::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
                base_mode: mavlink::ardupilotmega::MavModeFlag::empty(),
                system_status: MavState::MAV_STATE_STANDBY,
                mavlink_version: 3,
            }),
            ActiveReplyPath::Serial,
            &mut t2,
        );
        assert_eq!(t2.flight_mode, "LAND");
        r2.handle_decoded_msg(
            2,
            hdr,
            MavMessage::EXTENDED_SYS_STATE(mavlink::ardupilotmega::EXTENDED_SYS_STATE_DATA {
                vtol_state: mavlink::ardupilotmega::MavVtolState::MAV_VTOL_STATE_UNDEFINED,
                landed_state: mavlink::ardupilotmega::MavLandedState::MAV_LANDED_STATE_ON_GROUND,
            }),
            ActiveReplyPath::Serial,
            &mut t2,
        );
        r2.handle_decoded_msg(
            2,
            hdr,
            MavMessage::GLOBAL_POSITION_INT(mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA {
                time_boot_ms: 200,
                lat: 0,
                lon: 0,
                alt: -170,
                relative_alt: 15_010,
                vx: 0,
                vy: 0,
                vz: 0,
                hdg: 1170,
            }),
            ActiveReplyPath::Serial,
            &mut t2,
        );
        assert!(t2.agl_ft < 0.1, "expected 0.0 ft indoors, got {}", t2.agl_ft);
    }

    #[test]
    fn fc_log_list_and_chunked_download_saves_valid_bin() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        // Simulated 120-byte ArduPilot .bin DataFlash log (two 90B/30B chunks delivered out of order)
        let mut sample_bin = vec![0xA3u8, 0x95, 0x80, 128];
        sample_bin.resize(120, 0x11);

        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::LOG_ENTRY(mavlink::ardupilotmega::LOG_ENTRY_DATA {
                time_utc: 1700000000,
                size: sample_bin.len() as u32,
                id: 7,
                num_logs: 1,
                last_log_num: 7,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert_eq!(reader.fc_logs.len(), 1);
        assert_eq!(reader.fc_logs[0].id, 7);

        let tmp_dir = std::env::temp_dir().join("isdc_fc_log_test");
        reader.start_log_download(7, &tmp_dir.to_string_lossy());
        assert!(reader.log_dl_status.active);

        let mut c1 = [0u8; 90];
        c1[..30].copy_from_slice(&sample_bin[90..120]);
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::LOG_DATA(mavlink::ardupilotmega::LOG_DATA_DATA {
                ofs: 90,
                id: 7,
                count: 30,
                data: c1,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert!(reader.log_dl_status.active);

        let mut c0 = [0u8; 90];
        c0.copy_from_slice(&sample_bin[0..90]);
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::LOG_DATA(mavlink::ardupilotmega::LOG_DATA_DATA {
                ofs: 0,
                id: 7,
                count: 90,
                data: c0,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert!(!reader.log_dl_status.active);
        let saved = reader.log_dl_status.saved_path.clone().unwrap();
        assert_eq!(std::fs::read(&saved).unwrap(), sample_bin);
        assert!(reader.log_dl_status.report_summary.as_deref().unwrap().contains("ArduPilot"));
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn mag_cal_and_command_ack_update_feedback() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        assert!(reader.send_mag_cal_cmd(OperatingMode::CompetitionReadOnly, 0).is_err());
        assert!(reader.send_mag_cal_cmd(OperatingMode::BenchAndPitStop, 0).is_ok());

        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::MAG_CAL_PROGRESS(mavlink::ardupilotmega::MAG_CAL_PROGRESS_DATA {
                direction_x: 0.0,
                direction_y: 0.0,
                direction_z: 1.0,
                compass_id: 0,
                cal_mask: 1,
                cal_status: MagCalStatus::MAG_CAL_RUNNING_STEP_ONE,
                attempt: 1,
                completion_pct: 64,
                completion_mask: [0xFF; 10],
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert_eq!(reader.mag_cal.completion_pct, 64);

        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::MAG_CAL_REPORT(mavlink::ardupilotmega::MAG_CAL_REPORT_DATA {
                fitness: 3.4,
                ofs_x: 12.5,
                ofs_y: -8.0,
                ofs_z: 4.2,
                diag_x: 1.0,
                diag_y: 1.0,
                diag_z: 1.0,
                offdiag_x: 0.0,
                offdiag_y: 0.0,
                offdiag_z: 0.0,
                compass_id: 0,
                cal_mask: 1,
                cal_status: MagCalStatus::MAG_CAL_SUCCESS,
                autosaved: 1,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert!(!reader.mag_cal.active);
        assert!(reader.mag_cal.success);
        assert_eq!(reader.mag_cal.ofs, [12.5, -8.0, 4.2]);
    }

    #[test]
    fn pid_tuning_ring_buffer_and_targeted_param_read_work() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        // Should never panic or drop in read-only mode
        reader.send_param_request_read(&["ATC_RAT_RLL_P", "ATC_RAT_PIT_P", "GCS_PID_MASK"]);

        for k in 0..250u16 {
            let pt = MavMessage::PID_TUNING(mavlink::ardupilotmega::PID_TUNING_DATA {
                desired: 25.0,
                achieved: 22.5 + (k as f32) * 0.01,
                FF: 0.0,
                P: 0.14,
                I: 0.05,
                D: -0.02,
                axis: mavlink::ardupilotmega::PidTuningAxis::PID_TUNING_ROLL,
            });
            reader.handle_decoded_msg(2, hdr, pt, ActiveReplyPath::Serial, &mut telem);
        }
        assert_eq!(reader.pid_history.len(), 240);
        let last = reader.pid_history.back().unwrap();
        assert_eq!(last.axis, 1);
        assert!((last.desired - 25.0).abs() < 1e-4);
        assert!((last.p - 0.14).abs() < 1e-4);
    }

    #[test]
    fn wind_from_direction_maps_to_enu_flow_and_requests_extra3() {
        let streams = wakeup_stream_rates(6);
        assert!(streams.iter().any(|&(id, _)| id == MavDataStream::MAV_DATA_STREAM_EXTRA3 as u8));

        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        // 90 deg = wind blowing FROM East -> flow blows TOWARD West (-3.0 East, ~0.0 North)
        let wind_msg =
            MavMessage::WIND(mavlink::ardupilotmega::WIND_DATA { direction: 90.0, speed: 3.0, speed_z: 0.0 });
        reader.handle_decoded_msg(2, hdr, wind_msg, ActiveReplyPath::Serial, &mut telem);
        assert!((reader.wind.dir_deg - 90.0).abs() < 1e-3);
        assert!((reader.wind.speed_mps - 3.0).abs() < 1e-3);
        assert!((telem.wind_vx_mps + 3.0).abs() < 1e-3);
        assert!(telem.wind_vy_mps.abs() < 1e-3);

        // GLOBAL_POSITION_INT: vx=North (+200 cm/s), vy=East (+100 cm/s) -> ENU vx=1.0, vy=2.0
        let gp = MavMessage::GLOBAL_POSITION_INT(mavlink::ardupilotmega::GLOBAL_POSITION_INT_DATA {
            time_boot_ms: 200,
            lat: 128_231_000,
            lon: 775_102_000,
            alt: 900_000,
            relative_alt: 1500,
            vx: 200,
            vy: 100,
            vz: 0,
            hdg: 0,
        });
        reader.handle_decoded_msg(2, hdr, gp, ActiveReplyPath::Serial, &mut telem);
        assert!((telem.vx_mps - 1.0).abs() < 1e-3);
        assert!((telem.vy_mps - 2.0).abs() < 1e-3);
    }

    #[test]
    fn rc_estop_and_emergency_statustext_trigger_fc_kill_alert() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        reader.params.insert("RC7_OPTION".to_string(), 31.0); // Motor Emergency Stop
        let mut rc = mavlink::ardupilotmega::RC_CHANNELS_DATA::DEFAULT;
        rc.chan7_raw = 1950;
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::RC_CHANNELS(rc.clone()),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert!(telem.fc_kill_active);
        assert!(telem.fc_kill_reason.as_deref().unwrap_or("").contains("RC7 E-Stop"));

        rc.chan7_raw = 1000;
        reader.handle_decoded_msg(2, hdr, MavMessage::RC_CHANNELS(rc), ActiveReplyPath::Serial, &mut telem);
        assert!(!telem.fc_kill_active);
        assert_eq!(candidate_bauds_for_usb(Some(0x303A), "ESP32-S3").0, 2);

        // MAVLink-bridged LoRa telemetry via NAMED_VALUE_FLOAT
        for (name, val) in [("lora_freq\0", 865.2f32), ("lora_rssi\0", -61.0), ("lora_kill\0", 1.0)] {
            let mut key = [0u8; 10];
            for (i, b) in name.bytes().enumerate().take(10) {
                key[i] = b;
            }
            let nv = MavMessage::NAMED_VALUE_FLOAT(mavlink::ardupilotmega::NAMED_VALUE_FLOAT_DATA {
                time_boot_ms: 100,
                value: val,
                name: key,
            });
            reader.handle_decoded_msg(2, hdr, nv, ActiveReplyPath::Serial, &mut telem);
        }
        let ml = reader.fresh_mavlink_lora().unwrap();
        assert_eq!(ml.state, KillSwitchState::Triggered);
        assert_eq!(ml.rssi_dbm, -61);
    }

    #[test]
    fn safe_kill_fsm_sends_land_before_disarm_and_handles_extended_sys_state() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::EXTENDED_SYS_STATE(mavlink::ardupilotmega::EXTENDED_SYS_STATE_DATA {
                vtol_state: mavlink::ardupilotmega::MavVtolState::MAV_VTOL_STATE_UNDEFINED,
                landed_state: mavlink::ardupilotmega::MavLandedState::MAV_LANDED_STATE_ON_GROUND,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert_eq!(reader.landed_state, 1);
        reader.trigger_safe_land_kill();
        assert_eq!(reader.safe_kill_stage, SafeKillStage::HoverWait);
        // Before 2.0s elapsed: stays in HoverWait
        reader.safe_kill_started_at = Some(Instant::now() - Duration::from_millis(1200));
        reader.step_safe_kill(true, 4.0);
        assert_eq!(reader.safe_kill_stage, SafeKillStage::HoverWait);
        // At >= 2.0s elapsed: transitions HoverWait -> LandSent
        reader.safe_kill_started_at = Some(Instant::now() - Duration::from_millis(2100));
        reader.step_safe_kill(true, 0.0);
        assert_eq!(reader.safe_kill_stage, SafeKillStage::LandSent);
        // At >= 400ms in LandSent on ground: transitions LandSent -> DisarmSent
        reader.safe_kill_land_started_at = Some(Instant::now() - Duration::from_millis(450));
        reader.step_safe_kill(true, 0.0);
        assert_eq!(reader.safe_kill_stage, SafeKillStage::DisarmSent);
    }

    #[test]
    fn baro_and_bme280_telemetry_prefers_external_over_internal_fallback() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };

        // 1. Internal MS5611 SCALED_PRESSURE (#29) populates fallback Pressure + Temp
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE(mavlink::ardupilotmega::SCALED_PRESSURE_DATA {
                time_boot_ms: 100,
                press_abs: 910.25,
                press_diff: 0.0,
                temperature: 3450,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert_eq!(reader.baro1_press_temp, Some((910.25, 34.5)));
        assert!((telem.esp_pressure_hpa.unwrap() - 910.25).abs() < 1e-3);
        assert!((telem.esp_temp_c.unwrap() - 34.5).abs() < 1e-3);

        // 2. External Pixhawk I2C BME280 on SCALED_PRESSURE2 (#137) + HYGROMETER_SENSOR (#12920)
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE2(mavlink::ardupilotmega::SCALED_PRESSURE2_DATA {
                time_boot_ms: 150,
                press_abs: 912.80,
                press_diff: 0.0,
                temperature: 2515,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::HYGROMETER_SENSOR(mavlink::ardupilotmega::HYGROMETER_SENSOR_DATA {
                temperature: 2490,
                humidity: 4825,
                id: 0,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert_eq!(reader.baro2_press_temp, Some((912.80, 25.15)));
        assert!((telem.esp_pressure_hpa.unwrap() - 912.80).abs() < 1e-3);
        assert!((telem.esp_temp_c.unwrap() - 24.90).abs() < 1e-3);
        assert!((telem.esp_humidity_pct.unwrap() - 48.25).abs() < 1e-3);

        // 3. Subsequent internal SCALED_PRESSURE (#29) MUST NOT clobber fresh external BME280 readings
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE(mavlink::ardupilotmega::SCALED_PRESSURE_DATA {
                time_boot_ms: 200,
                press_abs: 909.00,
                press_diff: 0.0,
                temperature: 3900,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        assert!((telem.esp_pressure_hpa.unwrap() - 909.0).abs() > 1.0); // stays 912.80!
        assert!((telem.esp_pressure_hpa.unwrap() - 912.80).abs() < 1e-3);
        assert!((telem.esp_temp_c.unwrap() - 24.90).abs() < 1e-3);
        assert_eq!(reader.baro1_press_temp, Some((909.00, 39.0)));

        // 4. Native Baro2 (#137) + Lua Humidity coexistence: Baro2 supplies P & T while Lua adds hum_pct + bme_chip!
        let mut r2 = MavlinkUdpReader::bind(0);
        let mut t2 = NormalizedTelemetry::default();
        let make_nv = |key_bytes: &[u8], val: f32| {
            let mut key = [0u8; 10];
            for (i, &b) in key_bytes.iter().enumerate().take(10) {
                key[i] = b;
            }
            MavMessage::NAMED_VALUE_FLOAT(mavlink::ardupilotmega::NAMED_VALUE_FLOAT_DATA {
                time_boot_ms: 50,
                value: val,
                name: key,
            })
        };
        r2.handle_decoded_msg(2, hdr, make_nv(b"bme_chip", 96.0), ActiveReplyPath::Serial, &mut t2);
        r2.handle_decoded_msg(2, hdr, make_nv(b"hum_pct", 55.2), ActiveReplyPath::Serial, &mut t2);
        r2.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE2(mavlink::ardupilotmega::SCALED_PRESSURE2_DATA {
                time_boot_ms: 60,
                press_abs: 1013.7,
                press_diff: 0.0,
                temperature: 2600,
            }),
            ActiveReplyPath::Serial,
            &mut t2,
        );
        assert_eq!(r2.bme_chip_id, Some(0x60));
        assert!((t2.esp_pressure_hpa.unwrap() - 1013.7).abs() < 1e-3);
        assert!((t2.esp_temp_c.unwrap() - 26.0).abs() < 1e-3);
        assert!((t2.esp_humidity_pct.unwrap() - 55.2).abs() < 1e-3);

        // Native Baro2 WITHOUT Lua defaults humidity to 100% sentinel
        let mut r3 = MavlinkUdpReader::bind(0);
        let mut t3 = NormalizedTelemetry::default();
        r3.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE2(mavlink::ardupilotmega::SCALED_PRESSURE2_DATA {
                time_boot_ms: 50,
                press_abs: 1013.7,
                press_diff: 0.0,
                temperature: 2600,
            }),
            ActiveReplyPath::Serial,
            &mut t3,
        );
        assert_eq!(t3.esp_humidity_pct, Some(100.0));

        // 5. HYGROMETER_SENSOR without Baro2 MUST NOT block SCALED_PRESSURE (#29) fallback!
        let mut r4 = MavlinkUdpReader::bind(0);
        let mut t4 = NormalizedTelemetry::default();
        r4.handle_decoded_msg(
            2,
            hdr,
            MavMessage::HYGROMETER_SENSOR(mavlink::ardupilotmega::HYGROMETER_SENSOR_DATA {
                temperature: 2740,
                humidity: 5120,
                id: 0,
            }),
            ActiveReplyPath::Serial,
            &mut t4,
        );
        r4.handle_decoded_msg(
            2,
            hdr,
            MavMessage::SCALED_PRESSURE(mavlink::ardupilotmega::SCALED_PRESSURE_DATA {
                time_boot_ms: 100,
                press_abs: 911.5,
                press_diff: 0.0,
                temperature: 3400,
            }),
            ActiveReplyPath::Serial,
            &mut t4,
        );
        assert!((t4.esp_pressure_hpa.unwrap() - 911.5).abs() < 1e-3);
        assert!((t4.esp_temp_c.unwrap() - 27.40).abs() < 1e-3);
        assert!((t4.esp_humidity_pct.unwrap() - 51.20).abs() < 1e-3);
    }

    #[test]
    fn mavftp_deploy_backs_up_params_and_completes_chunked_ack_flow() {
        assert!(BME280_LUA_SCRIPT.contains("bme_chip"));
        assert!(BME280_LUA_SCRIPT.contains("hum_pct"));
        assert!(BME280_LUA_SCRIPT.contains("0x60"));

        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        reader.params.insert("SCR_ENABLE".to_string(), 0.0);
        reader.params.insert("BARO_PROBE_EXT".to_string(), 2.0);
        let tmp_dir = std::env::temp_dir().join("isdc_mavftp_test");
        let _ = std::fs::remove_dir_all(&tmp_dir);

        // Competition ReadOnly must block deployment cleanly
        assert!(reader
            .start_bme280_lua_deploy(OperatingMode::CompetitionReadOnly, false, tmp_dir.to_str().unwrap())
            .is_err());

        // Bench Mode Disarmed starts deployment and writes param backup file
        reader
            .start_bme280_lua_deploy(OperatingMode::BenchAndPitStop, false, tmp_dir.to_str().unwrap())
            .unwrap();
        assert!(reader.ftp_status.active);
        let bpath = reader.ftp_status.backup_path.as_ref().unwrap();
        assert!(std::path::Path::new(bpath).exists());

        let hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };
        let send_ack = |r: &mut MavlinkUdpReader, t: &mut NormalizedTelemetry, req_op: u8, sess: u8| {
            let p = build_mavftp_payload(1, sess, MAVFTP_OP_ACK, req_op, 0, &[]);
            r.handle_decoded_msg(
                2,
                hdr,
                MavMessage::FILE_TRANSFER_PROTOCOL(mavlink::ardupilotmega::FILE_TRANSFER_PROTOCOL_DATA {
                    target_network: 0,
                    target_system: 1,
                    target_component: 1,
                    payload: p,
                }),
                ActiveReplyPath::Serial,
                t,
            );
        };
        // Reset -> Mkdir(APM NAK FileExists=8 ok!) -> Mkdir(APM/scripts NAK EEXIST) -> CreateFile(session=7)
        send_ack(&mut reader, &mut telem, MAVFTP_OP_RESET_SESSIONS, 0);
        let fexists = build_mavftp_payload(2, 0, MAVFTP_OP_NAK, MAVFTP_OP_CREATE_DIRECTORY, 0, &[8]);
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::FILE_TRANSFER_PROTOCOL(mavlink::ardupilotmega::FILE_TRANSFER_PROTOCOL_DATA {
                target_network: 0,
                target_system: 1,
                target_component: 1,
                payload: fexists,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        let eexist = build_mavftp_payload(3, 0, MAVFTP_OP_NAK, MAVFTP_OP_CREATE_DIRECTORY, 0, &[2, 17]);
        reader.handle_decoded_msg(
            2,
            hdr,
            MavMessage::FILE_TRANSFER_PROTOCOL(mavlink::ardupilotmega::FILE_TRANSFER_PROTOCOL_DATA {
                target_network: 0,
                target_system: 1,
                target_component: 1,
                payload: eexist,
            }),
            ActiveReplyPath::Serial,
            &mut telem,
        );
        send_ack(&mut reader, &mut telem, MAVFTP_OP_CREATE_FILE, 7);

        let expected_chunks = (BME280_LUA_SCRIPT.len() + 238) / 239;
        for _ in 0..expected_chunks {
            send_ack(&mut reader, &mut telem, MAVFTP_OP_WRITE_FILE, 7);
        }
        send_ack(&mut reader, &mut telem, MAVFTP_OP_TERMINATE_SESSION, 7);

        assert!(!reader.ftp_status.active);
        assert!(reader.ftp_status.completed);
        assert_eq!(reader.ftp_status.bytes_written, BME280_LUA_SCRIPT.len());
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn companion_comp191_heartbeat_does_not_overwrite_fc_armed_state() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let fc_hdr = mavlink::MavHeader { system_id: 1, component_id: 1, sequence: 1 };
        let fc_hb = MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
            custom_mode: 4,
            mavtype: MavType::MAV_TYPE_QUADROTOR,
            autopilot: mavlink::ardupilotmega::MavAutopilot::MAV_AUTOPILOT_ARDUPILOTMEGA,
            base_mode: mavlink::ardupilotmega::MavModeFlag::from_bits_truncate(128),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        reader.handle_decoded_msg(2, fc_hdr, fc_hb, ActiveReplyPath::Serial, &mut telem);
        assert!(telem.armed);
        assert_eq!(telem.autopilot, gcs_protocol::AutopilotKind::ArduPilot);

        let comp_hdr = mavlink::MavHeader { system_id: 1, component_id: 191, sequence: 2 };
        let comp_hb = MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: mavlink::ardupilotmega::MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: mavlink::ardupilotmega::MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        reader.handle_decoded_msg(2, comp_hdr, comp_hb, ActiveReplyPath::Udp, &mut telem);
        assert!(telem.armed);
        assert_eq!(telem.autopilot, gcs_protocol::AutopilotKind::ArduPilot);
        assert!(reader.last_rpi_rx_at.is_some());
    }

    #[test]
    fn companion_only_packets_do_not_fake_fc_telemetry_live() {
        let mut reader = MavlinkUdpReader::bind(0);
        let mut telem = NormalizedTelemetry::default();
        let comp_hdr = mavlink::MavHeader { system_id: 1, component_id: 191, sequence: 1 };
        let comp_hb = MavMessage::HEARTBEAT(mavlink::ardupilotmega::HEARTBEAT_DATA {
            custom_mode: 0,
            mavtype: MavType::MAV_TYPE_ONBOARD_CONTROLLER,
            autopilot: mavlink::ardupilotmega::MavAutopilot::MAV_AUTOPILOT_INVALID,
            base_mode: mavlink::ardupilotmega::MavModeFlag::empty(),
            system_status: MavState::MAV_STATE_ACTIVE,
            mavlink_version: 3,
        });
        let live = reader.handle_decoded_msg(2, comp_hdr, comp_hb, ActiveReplyPath::Udp, &mut telem);
        assert!(!live);
        assert!(!telem.telemetry_live);
        assert_eq!(reader.packets_rx, 0);
        assert_eq!(telem.flight_mode, "NO LINK");
        assert!(reader.last_rpi_rx_at.is_some());
    }
}
