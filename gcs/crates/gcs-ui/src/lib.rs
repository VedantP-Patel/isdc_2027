//! Layer 5 (UI): 1:1 Bento Cockpit WGPU/egui Tactical GCS (`gcs-ui`)

pub mod anim;
pub mod calibration_3d;
pub mod hud_shader;
pub mod map_tiles;
pub mod mission_geo;
pub mod tabs;
pub mod theme;
pub mod voice_alerts;
pub mod widgets;

pub use mission_geo::*;

use anim::SpringF32;
use calibration_3d::Calibration3DState;
use eframe::egui;
use gcs_autopilot::{
    core_param_metadata, is_valid_gps_coord, AdsbTarget, DetectedSerialPort, FcLogDownloadStatus, FcLogEntry,
    LinkMode, MagCalFeedback, MavFtpUploadStatus, MavlinkMsgStat, MissionAssistantState,
    MultiSourcePositions, OperatingMode, ParamMetaEntry, ParamMetaItem, PidTuningSample, RadioLinkHealth,
    StreamRateProfile, TelemetrySample, WindState,
};
use gcs_protocol::{
    CamModeOption, CameraViewMode, DetectionBoxSet, KillSwitchState, LoraDeviceSummary, LoraInterlockFrame,
    NodeCapabilityBeacon, NormalizedTelemetry, PowerProfile, RemoteCamCaps, RfEmitterHit,
};
use gcs_scheduler::AssignmentTable;
use gcs_vision::recorder::{
    format_srt_cue, ist_timestamp_ms_tag, ist_timestamp_tag, AtmoCsvLogger, AtmoCsvSample, AtmoLogMode,
    BookmarkRecord, CaptureCamTarget, FlightRecorder, MediaRecorder, PhotoFormat, VideoFormat,
};
use gcs_vision::{rotate_live_frame_180, LiveFrame, VideoSourceMode, VisionPipelineConfig};
use map_tiles::{MapStyle, MapTileManager};
use std::collections::{HashMap, VecDeque};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};
use triple_buffer::Output;
use voice_alerts::VoiceCalloutEngine;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CameraLayoutMode {
    Pip,
    SplitH,
    SplitV,
    Focus70_30,
    Cam1Only,
    Cam2Only,
}

impl CameraLayoutMode {
    pub fn label(self) -> &'static str {
        match self {
            CameraLayoutMode::Pip => "PiP",
            CameraLayoutMode::SplitH => "Split H",
            CameraLayoutMode::SplitV => "Split V",
            CameraLayoutMode::Focus70_30 => "70/30",
            CameraLayoutMode::Cam1Only => "C1",
            CameraLayoutMode::Cam2Only => "C2",
        }
    }
    pub fn next(self) -> Self {
        match self {
            CameraLayoutMode::Pip => CameraLayoutMode::SplitH,
            CameraLayoutMode::SplitH => CameraLayoutMode::SplitV,
            CameraLayoutMode::SplitV => CameraLayoutMode::Focus70_30,
            CameraLayoutMode::Focus70_30 => CameraLayoutMode::Cam1Only,
            CameraLayoutMode::Cam1Only => CameraLayoutMode::Cam2Only,
            CameraLayoutMode::Cam2Only => CameraLayoutMode::Pip,
        }
    }
    pub fn as_f32(self) -> f32 {
        match self {
            CameraLayoutMode::Pip => 0.0,
            CameraLayoutMode::SplitH => 1.0,
            CameraLayoutMode::SplitV => 2.0,
            CameraLayoutMode::Focus70_30 => 3.0,
            CameraLayoutMode::Cam1Only => 4.0,
            CameraLayoutMode::Cam2Only => 5.0,
        }
    }
}

// Direct 1-pass live video pipeline: no multi-pass upscaling, TSR, SVGF, or frame generation enums.

pub enum BenchCommand {
    RequestParams,
    SetParam(String, f32),
    PreflightCal { gyro: bool, mag: bool, accel: bool, radio: bool },
    MotorTest { motor_1based: u8, throttle_pct: f32, duration_s: f32 },
    SetServo { servo_1based: u8, pwm_us: u16 },
    SetEdgeModeB(bool),
    SetCamConfig { cam_id: u8, width: u32, height: u32, fps: f32, quality: u8 },
    ScanRpiLan,
    UploadMission(Vec<(f64, f64, f32)>),
    RebootFc,
    SetLinkMode(LinkMode),
    SetRateProfile(StreamRateProfile),
    SetUdpRemote(u16, Option<String>),
    RefreshSerialPorts,
    SetOperatingMode(OperatingMode),
    RequestReadonlyParams,
    RequestLogList,
    DownloadFcLog(u16, String),
    CancelLogDownload,
    EraseFcLogs,
    StartAccelCal(bool),
    ConfirmAccelPose(u8),
    MagCalCmd(u8),
    RequestNamedParams(Vec<String>),
    PingLora,
    RescanLora,
    SendLoraCmd(String),
    SafeKillFc,
    HardKillFc,
    SetVideoSourceMode(VideoSourceMode),
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VisionLutMode {
    TrueColor,
    CamoBoost,
    Ironbow,
    NightAmp,
}

impl VisionLutMode {
    pub fn next(self) -> Self {
        match self {
            Self::TrueColor => Self::CamoBoost,
            Self::CamoBoost => Self::Ironbow,
            Self::Ironbow => Self::NightAmp,
            Self::NightAmp => Self::TrueColor,
        }
    }
    pub fn label(self) -> &'static str {
        match self {
            Self::TrueColor => "TRUE",
            Self::CamoBoost => "CAMO+",
            Self::Ironbow => "IRONBOW",
            Self::NightAmp => "NIGHT+",
        }
    }
    pub fn as_f32(self) -> f32 {
        match self {
            Self::TrueColor => 0.0,
            Self::CamoBoost => 1.0,
            Self::Ironbow => 2.0,
            Self::NightAmp => 3.0,
        }
    }
}

#[derive(Clone, Debug)]
pub struct WaypointItem {
    pub seq: u16,
    pub lat: f64,
    pub lon: f64,
    pub alt_m: f32,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MapEditMode {
    Waypoint,
    Fence,
    Rally,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum LogSubTab {
    ParamsAndDiff,
    ServoAndFailsafe,
    NotchAndTune,
    MavlinkInspector,
    HealthAndLogs,
}

#[derive(Clone, Debug)]
pub struct HudSnapshot {
    pub telemetry: NormalizedTelemetry,
    pub detections: DetectionBoxSet,
    pub lora: LoraInterlockFrame,
    pub lora_usb_connected: bool,
    pub lora_devices: Vec<LoraDeviceSummary>,
    pub rf_hits: Vec<RfEmitterHit>,
    pub nodes: Vec<NodeCapabilityBeacon>,
    pub assignments: AssignmentTable,
    pub mode: OperatingMode,
    pub local_power_profile: PowerProfile,
    pub panel_hz: u16,
    pub peer_lost_banner: Option<String>,
    pub cam1_label: String,
    pub cam2_label: String,
    pub cam1_frame: Option<Arc<LiveFrame>>,
    pub cam2_frame: Option<Arc<LiveFrame>>,
    pub rc_channels: [u16; 18],
    pub mavlink_packets: u64,
    pub fc_params: Arc<HashMap<String, f32>>,
    pub fc_statustext: Option<String>,
    pub servo_outputs: [u16; 8],
    pub vibe_xyz: [f32; 3],
    pub vibe_clipping: [u32; 3],
    pub ekf_pos_var: f32,
    pub ekf_vel_var: f32,
    pub ekf_compass_var: f32,
    pub mav_msg_stats: Arc<Vec<MavlinkMsgStat>>,
    pub telem_history: Arc<Vec<TelemetrySample>>,
    pub edge_mode_b: bool,
    pub wind: WindState,
    pub baro1_press_temp: Option<(f32, f32)>,
    pub baro2_press_temp: Option<(f32, f32)>,
    pub bme_chip_id: Option<u8>,
    pub mavftp_status: MavFtpUploadStatus,
    pub r_int_ohm: f32,
    pub link_latency_ms: f32,
    pub rangefinder_m: f32,
    pub multi_pos: MultiSourcePositions,
    pub adsb_targets: Vec<AdsbTarget>,
    pub mp_param_meta: Option<Arc<Vec<ParamMetaItem>>>,
    pub cam1_fps: f32,
    pub cam2_fps: f32,
    pub active_link_label: String,
    pub link_error: Option<String>,
    pub detected_ports: Arc<Vec<DetectedSerialPort>>,
    pub radio_health: RadioLinkHealth,
    pub rate_profile: StreamRateProfile,
    pub udp_packets_rx: u64,
    pub stream_packets_rx: u64,
    pub active_serial_baud: Option<u32>,
    pub param_total_count: u16,
    pub param_sync_rev: u64,
    pub param_sync_in_progress: bool,
    pub last_command_ack: Option<String>,
    pub fc_logs: Vec<FcLogEntry>,
    pub log_dl_status: FcLogDownloadStatus,
    pub mag_cal: MagCalFeedback,
    pub pid_history: Arc<Vec<PidTuningSample>>,
    pub fc_alerts: Arc<Vec<(u8, String)>>,
    pub rpi_temp_c: Option<f32>,
    pub rpi_throttled: Option<u32>,
    pub rpi_peer_ip: Option<String>,
    pub cam1_caps: Option<RemoteCamCaps>,
    pub cam2_caps: Option<RemoteCamCaps>,
    pub vrx_device_name: Option<String>,
    pub lan_candidates: Arc<Vec<String>>,
    pub lan_scan_status: Option<String>,
}

/// Collect all active fault conditions across telemetry, links, cameras, RPi 5, and FC STATUSTEXT.
pub fn collect_active_errors(snap: &HudSnapshot, cam_view_mode: CameraViewMode) -> Vec<(bool, String)> {
    let mut out: Vec<(bool, String)> = Vec::new();
    let mut push = |crit: bool, msg: String| {
        if !msg.is_empty() && !out.iter().any(|(_, m)| m == &msg) {
            out.push((crit, msg));
        }
    };

    if snap.telemetry.fc_kill_active {
        push(
            true,
            format!(
                "FC KILL ACTIVE: {}",
                snap.telemetry.fc_kill_reason.as_deref().unwrap_or("Emergency Stop")
            ),
        );
    }
    if let Some(ref err) = snap.link_error {
        push(true, format!("Link: {err}"));
    }
    if !snap.telemetry.telemetry_live {
        if snap.mavlink_packets == 0 {
            push(false, format!("No FC MAVLink link ({})", snap.active_link_label));
        } else {
            push(true, "MAVLink telemetry link timed out (>1.5s)".to_string());
        }
    } else {
        if snap.ekf_vel_var >= 1.0 || snap.ekf_pos_var >= 1.0 {
            push(true, format!("EKF unhealthy (pos={:.2}, vel={:.2})", snap.ekf_pos_var, snap.ekf_vel_var));
        }
        if snap.vibe_xyz.iter().any(|&v| v >= 15.0) {
            push(
                false,
                format!(
                    "High IMU vibe ({:.1}/{:.1}/{:.1})",
                    snap.vibe_xyz[0], snap.vibe_xyz[1], snap.vibe_xyz[2]
                ),
            );
        }
        if snap.telemetry.gps_sats < 6 {
            push(false, format!("GPS no 3D lock ({} sats)", snap.telemetry.gps_sats));
        }
        if snap.telemetry.battery_remaining_pct <= 20 && snap.telemetry.battery_v > 2.0 {
            push(
                true,
                format!(
                    "Low battery: {}% ({:.1}V)",
                    snap.telemetry.battery_remaining_pct, snap.telemetry.battery_v
                ),
            );
        }
    }
    if snap.cam1_frame.is_none() {
        push(false, "Cam 1 offline (UDP :5600 — check RPi5 / LAN / firewall)".to_string());
    }
    if cam_view_mode == CameraViewMode::DualAlways && snap.cam2_frame.is_none() {
        push(false, "Cam 2 offline (UDP :5601)".to_string());
    }
    if let Some(th) = snap.rpi_throttled {
        if (th & 0x1) != 0 {
            push(true, format!("RPi 5 ACTIVE UNDERVOLTAGE (0x{th:X}) — use 5V 3A-5A supply!"));
        } else if (th & 0xF) != 0 {
            push(true, format!("RPi 5 ACTIVE THROTTLING (0x{th:X})"));
        } else if (th & 0x50000) != 0 {
            push(false, format!("RPi 5 prior undervolt/temp event (0x{th:X})"));
        }
    }
    if let Some(tc) = snap.rpi_temp_c {
        if tc >= 80.0 {
            push(true, format!("RPi 5 high temp: {tc:.1}°C"));
        }
    }
    if snap.lora_usb_connected && !snap.lora.link_healthy {
        push(
            snap.lora.state == KillSwitchState::Triggered,
            format!("LoRa {:.1}MHz: {:?}", snap.lora.freq_mhz, snap.lora.state),
        );
    }
    for (sev, txt) in snap.fc_alerts.iter().rev().take(8) {
        push(*sev <= 3, format!("FC: {txt}"));
    }
    out
}

pub fn default_cam_modes() -> Vec<CamModeOption> {
    vec![
        CamModeOption { width: 320, height: 240, max_fps: 30.0 },
        CamModeOption { width: 640, height: 480, max_fps: 30.0 },
        CamModeOption { width: 800, height: 600, max_fps: 30.0 },
        CamModeOption { width: 1280, height: 720, max_fps: 30.0 },
        CamModeOption { width: 1920, height: 1080, max_fps: 30.0 },
    ]
}

#[derive(Copy, Clone, PartialEq, Eq)]
pub(crate) enum ActiveTab {
    FlightHud,
    MapAndMission,
    BenchAndLogs,
    Settings,
}

impl ActiveTab {
    fn index(self) -> i32 {
        match self {
            Self::FlightHud => 0,
            Self::MapAndMission => 1,
            Self::BenchAndLogs => 2,
            Self::Settings => 3,
        }
    }
}

pub struct GcsApp {
    pub(crate) rx: Output<HudSnapshot>,
    pub(crate) power_override_tx: std::sync::mpsc::Sender<PowerProfile>,
    pub(crate) cam_swap_tx: std::sync::mpsc::Sender<bool>,
    pub(crate) start_time: Instant,
    pub(crate) last_frame: Instant,
    pub(crate) roll_spring: SpringF32,
    pub(crate) pitch_spring: SpringF32,
    pub(crate) reticle_x_spring: SpringF32,
    pub(crate) reticle_y_spring: SpringF32,
    pub(crate) agl_spring: SpringF32,
    pub(crate) speed_spring: SpringF32,
    pub(crate) bat_spring: SpringF32,
    pub(crate) dock_pill_spring: SpringF32,
    pub(crate) tab_anim_spring: SpringF32,
    pub(crate) tab_dir: f32,
    pub(crate) prev_tab: ActiveTab,
    pub(crate) cal_3d: Calibration3DState,
    pub(crate) mission: MissionAssistantState,
    pub(crate) vision_cfg: VisionPipelineConfig,
    pub(crate) output_dir: String,
    pub(crate) mavlink_port: u16,
    pub(crate) active_tab: ActiveTab,
    pub(crate) layout_mode: CameraLayoutMode,
    pub(crate) swapped_cams: bool,
    pub(crate) show_loupe: bool,
    pub(crate) pinned_target_id: Option<u32>,
    pub(crate) recording: bool,
    pub(crate) auto_record_video: bool,
    pub(crate) auto_record_started: bool,
    pub(crate) ch9_photo_since: Option<Instant>,
    pub(crate) ch9_photo_latched: bool,
    pub(crate) recorder: Option<FlightRecorder>,
    pub(crate) media_recorder: MediaRecorder,
    pub(crate) atmo_logger: AtmoCsvLogger,
    pub(crate) atmo_log_mode: AtmoLogMode,
    pub(crate) photo_format: PhotoFormat,
    pub(crate) video_format: VideoFormat,
    pub(crate) capture_cam_target: CaptureCamTarget,
    pub(crate) last_rec_cam1_seq: u64,
    pub(crate) last_rec_cam2_seq: u64,
    pub(crate) recorded_bookmarks: Vec<BookmarkRecord>,
    pub(crate) export_status: Option<String>,
    pub(crate) pip_pos_norm: [f32; 2],
    pub(crate) pip_size_norm: [f32; 2],
    pub(crate) pip_custom_pos: bool,
    pub(crate) map_cam_tex: Option<egui::TextureHandle>,
    pub(crate) map_cam_seq: u64,
    pub(crate) fps_ema: f32,
    pub(crate) agl_history: VecDeque<f32>,
    pub(crate) vibe_history: VecDeque<f32>,
    pub(crate) map_tiles: MapTileManager,
    pub(crate) map_style: MapStyle,
    pub(crate) offline_only: bool,
    pub(crate) offline_cache_open: bool,
    pub(crate) active_pattern_idx: u8,
    pub(crate) map_zoom: u8,
    pub(crate) area_radius_m: f64,
    pub(crate) area_max_zoom: u8,
    pub(crate) map_center_lat: f64,
    pub(crate) map_center_lon: f64,
    pub(crate) map_follow_drone: bool,
    pub(crate) map_nose_up: bool,
    pub(crate) map_scale_spring: SpringF32,
    pub(crate) map_rot_spring: SpringF32,
    pub(crate) is_fullscreen: bool,
    pub(crate) auto_wb_enabled: bool,
    pub(crate) wb_gains: (f32, f32),
    pub(crate) reflex_enabled: bool,
    pub(crate) voice: VoiceCalloutEngine,
    pub(crate) edge_mode_b: bool,
    pub(crate) bench_tx: std::sync::mpsc::Sender<BenchCommand>,
    pub(crate) waypoints: Vec<WaypointItem>,
    pub(crate) fence_points: Vec<(f64, f64)>,
    pub(crate) rally_points: Vec<(f64, f64)>,
    pub(crate) map_edit_mode: MapEditMode,
    pub(crate) survey_spacing_m: f32,
    pub(crate) survey_alt_m: f32,
    pub(crate) survey_angle_deg: f32,
    pub(crate) survey_crosshatch: bool,
    pub(crate) map_export_status: Option<String>,
    pub(crate) param_filter: String,
    pub(crate) param_edit_buf: HashMap<String, String>,
    pub(crate) param_meta: Vec<ParamMetaEntry>,
    pub(crate) selected_profile: usize,
    pub(crate) bench_status: Option<String>,
    pub(crate) servo_test_pwm: [u16; 4],
    pub(crate) notch_base_hz: f32,
    pub(crate) notch_bw_hz: f32,
    pub(crate) hover_thr_est: f32,
    pub(crate) gyro_lpf_hz: f32,
    pub(crate) log_sub_tab: LogSubTab,
    pub(crate) log_suite_active: bool,
    pub(crate) preflight_open: bool,
    pub(crate) show_ar_path: bool,
    pub(crate) vision_lut: VisionLutMode,
    pub(crate) pinpoints: Vec<(f64, f64, String)>,
    pub(crate) show_multi_pos: bool,
    pub(crate) orbit_radius_m: f32,
    pub(crate) actual_multimeter_v: f32,
    pub(crate) log_scan_report: Option<String>,
    pub(crate) mp_meta_loaded: Vec<ParamMetaItem>,
    pub(crate) mp_meta_synced: bool,
    pub(crate) last_param_filter: String,
    pub(crate) last_mp_count: usize,
    pub(crate) cached_param_matches: Vec<usize>,
    pub(crate) hud_active: Arc<AtomicBool>,
    pub(crate) rec_start: Option<Instant>,
    pub(crate) last_srt_sec: u64,
    pub(crate) snap_toast: Option<(String, Instant)>,
    pub(crate) last_cam1_seq: u64,
    pub(crate) link_selected_port: String,
    pub(crate) link_baud_idx: usize,
    pub(crate) link_custom_baud_buf: String,
    pub(crate) link_tcp_addr_buf: String,
    pub(crate) link_rpi_host_buf: String,
    pub(crate) link_udp_port_buf: String,
    pub(crate) invert_hud_roll: bool,
    pub(crate) invert_hud_pitch: bool,
    pub(crate) last_param_sync_rev: u64,
    pub(crate) fltmodes: [u8; 6],
    pub(crate) confirm_erase_logs: bool,
    pub(crate) cam_view_mode: CameraViewMode,
    pub(crate) cam_ctrl_open: bool,
    pub(crate) cam_req_width: u32,
    pub(crate) cam_req_height: u32,
    pub(crate) cam_req_fps: f32,
    pub(crate) cam_req_quality: u8,
    pub(crate) fit_to_screen: bool,
    pub(crate) cam1_rot180: bool,
    pub(crate) cam2_rot180: bool,
    pub(crate) video_source_mode: VideoSourceMode,
}

impl GcsApp {
    pub fn new(
        cc: &eframe::CreationContext<'_>,
        rx: Output<HudSnapshot>,
        power_override_tx: std::sync::mpsc::Sender<PowerProfile>,
        cam_swap_tx: std::sync::mpsc::Sender<bool>,
        bench_tx: std::sync::mpsc::Sender<BenchCommand>,
        hud_active: Arc<AtomicBool>,
    ) -> Self {
        theme::apply_tactical_theme(&cc.egui_ctx);
        if let Some(rs) = cc.wgpu_render_state.as_ref() {
            let res = hud_shader::HudShaderResources::new(&rs.device, rs.target_format);
            rs.renderer.write().callback_resources.insert(res);
        }
        Self {
            rx,
            power_override_tx,
            cam_swap_tx,
            bench_tx,
            start_time: Instant::now(),
            last_frame: Instant::now(),
            roll_spring: SpringF32::new(0.0),
            pitch_spring: SpringF32::new(0.0),
            reticle_x_spring: SpringF32::new(0.0),
            reticle_y_spring: SpringF32::new(0.0),
            agl_spring: SpringF32::new(0.0),
            speed_spring: SpringF32::new(0.0),
            bat_spring: SpringF32::new(100.0),
            dock_pill_spring: SpringF32::new(0.0),
            tab_anim_spring: SpringF32::new(1.0),
            tab_dir: 1.0,
            prev_tab: ActiveTab::FlightHud,
            cal_3d: Calibration3DState::default(),
            mission: MissionAssistantState::default(),
            vision_cfg: VisionPipelineConfig::default(),
            output_dir: "./isdc_recordings".to_string(),
            mavlink_port: 14550,
            active_tab: ActiveTab::FlightHud,
            layout_mode: CameraLayoutMode::Pip,
            swapped_cams: false,
            show_loupe: true,
            pinned_target_id: None,
            recording: false,
            auto_record_video: true,
            auto_record_started: false,
            ch9_photo_since: None,
            ch9_photo_latched: false,
            recorder: None,
            media_recorder: MediaRecorder::spawn(),
            atmo_logger: AtmoCsvLogger::new(),
            atmo_log_mode: AtmoLogMode::RcCh9,
            photo_format: PhotoFormat::Jpg,
            video_format: VideoFormat::Mp4Ffmpeg,
            capture_cam_target: CaptureCamTarget::Both,
            last_rec_cam1_seq: 0,
            last_rec_cam2_seq: 0,
            recorded_bookmarks: Vec::new(),
            export_status: None,
            pip_pos_norm: [0.24, 0.68],
            pip_size_norm: [0.22, 0.26],
            pip_custom_pos: false,
            map_cam_tex: None,
            map_cam_seq: 0,
            fps_ema: 60.0,
            agl_history: VecDeque::with_capacity(120),
            vibe_history: VecDeque::with_capacity(120),
            map_tiles: MapTileManager::new("./isdc_map_cache"),
            map_style: MapStyle::Satellite,
            offline_only: false,
            offline_cache_open: false,
            active_pattern_idx: 0,
            map_zoom: 17,
            area_radius_m: 500.0,
            area_max_zoom: 18,
            map_center_lat: 21.1621,
            map_center_lon: 72.7868,
            map_follow_drone: true,
            map_nose_up: false,
            map_scale_spring: SpringF32::new(1.0),
            map_rot_spring: SpringF32::new(0.0),
            is_fullscreen: false,
            auto_wb_enabled: false,
            wb_gains: (1.0, 1.0),
            reflex_enabled: true,
            voice: VoiceCalloutEngine::spawn(),
            edge_mode_b: false,
            waypoints: Vec::new(),
            fence_points: Vec::new(),
            rally_points: Vec::new(),
            map_edit_mode: MapEditMode::Waypoint,
            survey_spacing_m: 12.0,
            survey_alt_m: 20.0,
            survey_angle_deg: 0.0,
            survey_crosshatch: false,
            map_export_status: None,
            param_filter: String::new(),
            param_edit_buf: HashMap::new(),
            param_meta: core_param_metadata(),
            selected_profile: 0,
            bench_status: None,
            servo_test_pwm: [1500; 4],
            notch_base_hz: 85.0,
            notch_bw_hz: 40.0,
            hover_thr_est: 0.35,
            gyro_lpf_hz: 20.0,
            log_sub_tab: LogSubTab::ParamsAndDiff,
            log_suite_active: false,
            preflight_open: false,
            show_ar_path: false,
            vision_lut: VisionLutMode::TrueColor,
            pinpoints: Vec::new(),
            show_multi_pos: true,
            orbit_radius_m: 25.0,
            actual_multimeter_v: 16.4,
            log_scan_report: None,
            mp_meta_loaded: Vec::new(),
            mp_meta_synced: false,
            last_param_filter: String::from("\x00"),
            last_mp_count: usize::MAX,
            cached_param_matches: Vec::new(),
            hud_active,
            rec_start: None,
            last_srt_sec: u64::MAX,
            snap_toast: None,
            last_cam1_seq: 0,
            link_selected_port: String::new(),
            link_baud_idx: 0,
            link_custom_baud_buf: String::new(),
            link_tcp_addr_buf: "raspberrypi.local:5760".to_string(),
            link_rpi_host_buf: "auto".to_string(),
            link_udp_port_buf: "14550".to_string(),
            invert_hud_roll: false,
            invert_hud_pitch: false,
            last_param_sync_rev: 0,
            fltmodes: [0, 2, 5, 6, 4, 9],
            confirm_erase_logs: false,
            cam_view_mode: CameraViewMode::AutoHideAbsent,
            cam_ctrl_open: false,
            cam_req_width: 640,
            cam_req_height: 480,
            cam_req_fps: 15.0,
            cam_req_quality: 55,
            fit_to_screen: true,
            cam1_rot180: false,
            cam2_rot180: false,
            video_source_mode: VideoSourceMode::AutoVrxPrimary,
        }
    }
}

pub(crate) struct HudFrameInputs {
    pub roll: f32,
    pub pitch: f32,
    pub rx_norm: f32,
    pub ry_norm: f32,
    pub bat_smooth: f32,
    pub agl_smooth: f32,
    pub speed_smooth: f32,
    pub dock_pill_x: f32,
    pub dt: f32,
    pub reduced_motion: bool,
    pub trigger_poi: bool,
    pub trigger_snap: bool,
    pub trigger_rec: bool,
}

impl eframe::App for GcsApp {
    fn update(&mut self, ctx: &egui::Context, _frame: &mut eframe::Frame) {
        let now = Instant::now();
        let dt = (now - self.last_frame).as_secs_f32().max(0.001);
        self.last_frame = now;

        let snap = self.rx.read().clone();
        if !self.mp_meta_synced {
            if let Some(ref mp) = snap.mp_param_meta {
                if !mp.is_empty() {
                    self.mp_meta_loaded = mp.as_ref().clone();
                    self.mp_meta_synced = true;
                }
            }
        }
        if let Some(note) = self.media_recorder.take_status_note() {
            self.snap_toast = Some(note);
        }

        let atmo_sample = AtmoCsvSample {
            flight_mode: snap.telemetry.flight_mode.clone(),
            armed: snap.telemetry.armed,
            gps_lat: snap.telemetry.gps_lat,
            gps_lon: snap.telemetry.gps_lon,
            agl_ft: snap.telemetry.agl_ft,
            temp_c: snap.telemetry.esp_temp_c,
            pressure_hpa: snap.telemetry.esp_pressure_hpa,
            humidity_pct: snap.telemetry.esp_humidity_pct,
            baro1_press_temp: snap.baro1_press_temp,
            baro2_press_temp: snap.baro2_press_temp,
            bme_chip_id: snap.bme_chip_id,
            kill_state: format!("{:?}", snap.lora.state),
            lora_rssi_dbm: snap.lora_usb_connected.then_some(snap.lora.rssi_dbm),
        };
        if let Some(toggled_on) = self.atmo_logger.step(
            self.atmo_log_mode,
            &snap.rc_channels,
            snap.telemetry.telemetry_live,
            &PathBuf::from(&self.output_dir),
            &atmo_sample,
        ) {
            let msg = if toggled_on {
                format!("BME CSV LOGGING ON (S{} @ 2Hz)", self.atmo_logger.session_id)
            } else {
                format!("BME CSV LOGGING PAUSED ({} rows)", self.atmo_logger.rows_written)
            };
            self.snap_toast = Some((msg, Instant::now()));
        }
        self.map_tiles.poll_ready(ctx);
        if self.map_follow_drone && is_valid_gps_coord(snap.telemetry.gps_lat, snap.telemetry.gps_lon) {
            self.map_center_lat = snap.telemetry.gps_lat;
            self.map_center_lon = snap.telemetry.gps_lon;
        }
        let inst_fps = (1.0 / dt).min(snap.panel_hz.max(30) as f32);
        self.fps_ema = self.fps_ema * 0.92 + inst_fps * 0.08;

        if self.agl_history.len() >= 120 {
            self.agl_history.pop_front();
        }
        self.agl_history.push_back(snap.telemetry.agl_ft);
        if self.vibe_history.len() >= 120 {
            self.vibe_history.pop_front();
        }
        self.vibe_history.push_back(snap.telemetry.vibration_peak);

        let reduced_motion = snap.local_power_profile == PowerProfile::Eco;
        if self.active_tab != self.prev_tab {
            self.tab_dir = if self.active_tab.index() >= self.prev_tab.index() { 1.0 } else { -1.0 };
            self.tab_anim_spring = SpringF32::new(0.0);
            self.prev_tab = self.active_tab;
        }
        let tab_t = self.tab_anim_spring.step(1.0, dt, 16.0, reduced_motion);
        let target_tab_idx = self.active_tab.index() as f32;
        let dock_pill_x = self.dock_pill_spring.step(target_tab_idx, dt, 22.0, reduced_motion);
        if (tab_t < 0.998 || (dock_pill_x - target_tab_idx).abs() > 0.002) && !reduced_motion {
            ctx.request_repaint();
        }
        let dock_pill_x_unused = dock_pill_x;
        let agl_smooth = self.agl_spring.step(snap.telemetry.agl_ft, dt, 16.0, reduced_motion);
        let raw_speed_kmh = (snap.telemetry.vx_mps * snap.telemetry.vx_mps
            + snap.telemetry.vy_mps * snap.telemetry.vy_mps)
            .sqrt()
            * 3.6;
        let speed_smooth = self.speed_spring.step(raw_speed_kmh, dt, 14.0, reduced_motion);
        let bat_smooth = self.bat_spring.step(
            snap.telemetry.battery_remaining_pct.min(100) as f32,
            dt,
            12.0,
            reduced_motion,
        );
        if ctx.input(|i| i.key_pressed(egui::Key::F11)) {
            self.is_fullscreen = !self.is_fullscreen;
            ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.is_fullscreen));
        }
        if ctx.input(|i| i.key_pressed(egui::Key::M)) {
            self.map_nose_up = !self.map_nose_up;
        }
        if ctx.input(|i| i.key_pressed(egui::Key::H)) {
            self.show_ar_path = !self.show_ar_path;
        }
        if ctx.input(|i| i.key_pressed(egui::Key::L)) {
            self.vision_lut = self.vision_lut.next();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::V)) {
            self.layout_mode = self.layout_mode.next();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::X)) {
            self.swapped_cams = !self.swapped_cams;
            let _ = self.cam_swap_tx.send(self.swapped_cams);
        }
        let mut trigger_poi = ctx.input(|i| i.key_pressed(egui::Key::P));
        let mut trigger_snap = ctx.input(|i| i.key_pressed(egui::Key::S));
        let mut trigger_rec = ctx.input(|i| i.key_pressed(egui::Key::R));
        if ctx.input(|i| i.key_pressed(egui::Key::F9)) {
            let next = match snap.local_power_profile {
                PowerProfile::CompetitionMax => PowerProfile::Auto,
                PowerProfile::Auto => PowerProfile::Eco,
                PowerProfile::Eco => PowerProfile::CompetitionMax,
            };
            let _ = self.power_override_tx.send(next);
        }
        let _ = (&mut trigger_poi, &mut trigger_snap, &mut trigger_rec);

        if ctx.input(|i| i.key_pressed(egui::Key::Tab)) {
            self.layout_mode = self.layout_mode.next();
        }
        if ctx.input(|i| i.key_pressed(egui::Key::X)) {
            self.swapped_cams = !self.swapped_cams;
            let _ = self.cam_swap_tx.send(self.swapped_cams);
        }
        if ctx.input(|i| i.key_pressed(egui::Key::Z)) {
            self.show_loupe = !self.show_loupe;
        }
        self.hud_active.store(self.active_tab == ActiveTab::FlightHud, Ordering::Relaxed);

        let wrap_target = |current: f32, target: f32| -> f32 {
            let mut d = (target - current) % std::f32::consts::TAU;
            if d > std::f32::consts::PI {
                d -= std::f32::consts::TAU;
            }
            if d < -std::f32::consts::PI {
                d += std::f32::consts::TAU;
            }
            current + d
        };
        let roll_tgt = wrap_target(self.roll_spring.value, snap.telemetry.roll_rad);
        let pitch_tgt = wrap_target(self.pitch_spring.value, snap.telemetry.pitch_rad);
        let raw_roll = self.roll_spring.step(roll_tgt, dt, 22.0, reduced_motion);
        let raw_pitch = self.pitch_spring.step(pitch_tgt, dt, 22.0, reduced_motion);
        let roll = if self.invert_hud_roll { -raw_roll } else { raw_roll };
        let pitch = if self.invert_hud_pitch { -raw_pitch } else { raw_pitch };
        let [dx_m, dy_m] = anim::compute_body_drop_reticle_offset_m(
            snap.telemetry.agl_ft,
            snap.telemetry.yaw_rad,
            snap.telemetry.vx_mps,
            snap.telemetry.vy_mps,
            snap.telemetry.wind_vx_mps,
            snap.telemetry.wind_vy_mps,
            0.25,
        );
        let rx_norm = self.reticle_x_spring.step((dx_m * 0.04).clamp(-0.35, 0.35), dt, 16.0, reduced_motion);
        let ry_norm = self.reticle_y_spring.step((dy_m * 0.04).clamp(-0.35, 0.35), dt, 16.0, reduced_motion);

        if snap.telemetry.agl_ft >= 25.0 {
            self.voice.speak_debounced("agl_crit", "Altitude ceiling reached", Duration::from_secs(10));
        } else if snap.telemetry.agl_ft >= 22.0 {
            self.voice.speak_debounced("agl_warn", "Altitude warning 22 feet", Duration::from_secs(15));
        }
        if snap.lora.state == KillSwitchState::Triggered || snap.telemetry.fc_kill_active {
            self.voice.speak_debounced("lora_kill", "Kill switch activated", Duration::from_secs(8));
        }
        if snap.nodes.len() >= 2 {
            self.voice.speak_debounced("mesh_n2", "Co-pilot node joined mesh", Duration::from_secs(60));
        }

        if matches!(self.active_tab, ActiveTab::BenchAndLogs | ActiveTab::Settings) {
            egui::TopBottomPanel::bottom("dronedex_bottom_dock")
                .exact_height(56.0)
                .resizable(false)
                .frame(
                    egui::Frame::none().fill(theme::BG_DOCK).inner_margin(egui::Margin::symmetric(12.0, 8.0)),
                )
                .show(ctx, |ui| {
                    let dock_rect = ui.max_rect();
                    widgets::draw_bottom_dock(
                        ui,
                        dock_rect,
                        &mut self.active_tab,
                        dock_pill_x_unused,
                        snap.local_power_profile,
                        self.fps_ema,
                        false,
                    );
                });
        }

        let mut hud_in = HudFrameInputs {
            roll,
            pitch,
            rx_norm,
            ry_norm,
            bat_smooth,
            agl_smooth,
            speed_smooth,
            dock_pill_x: dock_pill_x_unused,
            dt,
            reduced_motion,
            trigger_poi,
            trigger_snap,
            trigger_rec,
        };
        match self.active_tab {
            ActiveTab::Settings => self.render_settings_tab(ctx, &snap, tab_t),
            ActiveTab::MapAndMission => {
                self.render_map_tab(ctx, &snap, tab_t, speed_smooth, dock_pill_x_unused)
            }
            ActiveTab::BenchAndLogs => self.render_bench_logs_tab(ctx, &snap, tab_t, dt, reduced_motion),
            ActiveTab::FlightHud => self.render_hud_tab(ctx, &snap, tab_t, &mut hud_in),
        }
        trigger_poi = hud_in.trigger_poi;
        trigger_snap = hud_in.trigger_snap;
        trigger_rec = hud_in.trigger_rec;

        // Safe CH9<=1300 photo trigger (150ms hold, re-arms >=1375) when telemetry & camera are live
        let ch9_pwm = snap.rc_channels[8];
        if snap.telemetry.telemetry_live && ch9_pwm > 0 && ch9_pwm <= 2500 {
            if self.ch9_photo_latched {
                if ch9_pwm >= 1375 {
                    self.ch9_photo_latched = false;
                    self.ch9_photo_since = None;
                }
            } else if ch9_pwm <= 1300 {
                let hold = self.ch9_photo_since.get_or_insert_with(Instant::now);
                if hold.elapsed() >= Duration::from_millis(150) {
                    self.ch9_photo_latched = true;
                    trigger_snap = true;
                    self.snap_toast = Some(("RC CH9 PHOTO SNAP".to_string(), Instant::now()));
                }
            } else {
                self.ch9_photo_since = None;
            }
        } else {
            self.ch9_photo_since = None;
        }

        // Conservative auto-record video (H.264 MP4 / AVI fallback) whenever live frames arrive
        if self.auto_record_video
            && !self.auto_record_started
            && !self.recording
            && (snap.cam1_frame.is_some() || snap.cam2_frame.is_some())
        {
            self.auto_record_started = true;
            trigger_rec = true;
        }

        if trigger_poi {
            let has_fix = is_valid_gps_coord(snap.telemetry.gps_lat, snap.telemetry.gps_lon);
            let base_lat = if has_fix { snap.telemetry.gps_lat } else { self.map_center_lat };
            let base_lon = if has_fix { snap.telemetry.gps_lon } else { self.map_center_lon };
            let (plat, plon) = mission_geo::offset_latlon_m(
                base_lat,
                base_lon,
                (snap.telemetry.yaw_rad as f64).cos() * 15.0,
                (snap.telemetry.yaw_rad as f64).sin() * 15.0,
            );
            let idx = self.pinpoints.len() + 1;
            self.pinpoints.push((plat, plon, format!("POI{idx}")));
        }
        if trigger_snap {
            let snap_dir = PathBuf::from(&self.output_dir).join("Photos");
            let tag = ist_timestamp_ms_tag();
            let ts_ms = self.start_time.elapsed().as_millis() as u64;
            let cam1 = if self.capture_cam_target.include_cam1() {
                snap.cam1_frame.as_ref().map(|f| {
                    let out =
                        if self.cam1_rot180 { Arc::new(rotate_live_frame_180(f)) } else { Arc::clone(f) };
                    (snap.cam1_label.clone(), out)
                })
            } else {
                None
            };
            let cam2 = if self.capture_cam_target.include_cam2() {
                snap.cam2_frame.as_ref().map(|f| {
                    let out =
                        if self.cam2_rot180 { Arc::new(rotate_live_frame_180(f)) } else { Arc::clone(f) };
                    (snap.cam2_label.clone(), out)
                })
            } else {
                None
            };
            let meta = serde_json::json!({
                "timestamp_tag": tag,
                "timestamp_ms": ts_ms,
                "photo_format": self.photo_format.label(),
                "gps_lat": snap.telemetry.gps_lat,
                "gps_lon": snap.telemetry.gps_lon,
                "agl_ft": snap.telemetry.agl_ft,
                "yaw_deg": snap.telemetry.yaw_rad.to_degrees(),
                "esp_temp_c": snap.telemetry.esp_temp_c,
                "esp_pressure_hpa": snap.telemetry.esp_pressure_hpa,
                "esp_humidity_pct": snap.telemetry.esp_humidity_pct,
                "detections": snap.detections.boxes.len(),
            });
            self.media_recorder.save_snapshot(snap_dir, tag, self.photo_format, cam1, cam2, meta);
        }
        if trigger_rec {
            self.recording = !self.recording;
            if self.recording {
                self.rec_start = Some(Instant::now());
                self.last_srt_sec = u64::MAX;
                self.last_rec_cam1_seq = 0;
                self.last_rec_cam2_seq = 0;
                let rec_path =
                    PathBuf::from(&self.output_dir).join("Subtitles").join("Flight_Bookmarks.jsonl");
                if let Some(par) = rec_path.parent() {
                    let _ = std::fs::create_dir_all(par);
                }
                self.recorder = Some(FlightRecorder::spawn(rec_path));
                if self.video_format != VideoFormat::TelemetryOnly {
                    let videos_dir = PathBuf::from(&self.output_dir).join("Videos");
                    self.media_recorder.start_video(
                        videos_dir,
                        ist_timestamp_tag(),
                        self.video_format,
                        self.capture_cam_target,
                    );
                }
                self.snap_toast = Some((
                    format!(
                        "REC STARTED ({} • {})",
                        self.video_format.label(),
                        self.capture_cam_target.label()
                    ),
                    Instant::now(),
                ));
            } else {
                self.rec_start = None;
                self.recorder = None;
                self.media_recorder.stop_video();
            }
        }
        if self.recording {
            if self.video_format != VideoFormat::TelemetryOnly {
                if self.capture_cam_target.include_cam1() {
                    if let Some(ref f1) = snap.cam1_frame {
                        if f1.seq != self.last_rec_cam1_seq {
                            self.last_rec_cam1_seq = f1.seq;
                            let out = if self.cam1_rot180 {
                                Arc::new(rotate_live_frame_180(f1))
                            } else {
                                Arc::clone(f1)
                            };
                            self.media_recorder.push_video_frame(0, out);
                        }
                    }
                }
                if self.capture_cam_target.include_cam2() {
                    if let Some(ref f2) = snap.cam2_frame {
                        if f2.seq != self.last_rec_cam2_seq {
                            self.last_rec_cam2_seq = f2.seq;
                            let out = if self.cam2_rot180 {
                                Arc::new(rotate_live_frame_180(f2))
                            } else {
                                Arc::clone(f2)
                            };
                            self.media_recorder.push_video_frame(1, out);
                        }
                    }
                }
            }
            if let Some(rs) = self.rec_start {
                let sec = rs.elapsed().as_secs();
                if sec != self.last_srt_sec {
                    self.last_srt_sec = sec;
                    let srt_path =
                        PathBuf::from(&self.output_dir).join("Subtitles").join("Flight_Telemetry.srt");
                    if let Some(par) = srt_path.parent() {
                        let _ = std::fs::create_dir_all(par);
                    }
                    let cue = format_srt_cue(
                        (sec + 1) as usize,
                        sec,
                        &snap.telemetry,
                        snap.wind.speed_mps,
                        snap.detections.boxes.len(),
                    );
                    if let Ok(mut f) = std::fs::OpenOptions::new().create(true).append(true).open(&srt_path) {
                        use std::io::Write;
                        let _ = f.write_all(cue.as_bytes());
                    }
                }
            }
        }
        if let Some(note) = self.media_recorder.take_status_note() {
            self.snap_toast = Some(note);
        }

        let atmo_sample = AtmoCsvSample {
            flight_mode: snap.telemetry.flight_mode.clone(),
            armed: snap.telemetry.armed,
            gps_lat: snap.telemetry.gps_lat,
            gps_lon: snap.telemetry.gps_lon,
            agl_ft: snap.telemetry.agl_ft,
            temp_c: snap.telemetry.esp_temp_c,
            pressure_hpa: snap.telemetry.esp_pressure_hpa,
            humidity_pct: snap.telemetry.esp_humidity_pct,
            baro1_press_temp: snap.baro1_press_temp,
            baro2_press_temp: snap.baro2_press_temp,
            bme_chip_id: snap.bme_chip_id,
            kill_state: format!("{:?}", snap.lora.state),
            lora_rssi_dbm: snap.lora_usb_connected.then_some(snap.lora.rssi_dbm),
        };
        if let Some(toggled_on) = self.atmo_logger.step(
            self.atmo_log_mode,
            &snap.rc_channels,
            snap.telemetry.telemetry_live,
            &PathBuf::from(&self.output_dir),
            &atmo_sample,
        ) {
            let msg = if toggled_on {
                format!("BME CSV LOGGING ON (S{} @ 2Hz)", self.atmo_logger.session_id)
            } else {
                format!("BME CSV LOGGING PAUSED ({} rows)", self.atmo_logger.rows_written)
            };
            self.snap_toast = Some((msg, Instant::now()));
        }

        let has_live_feed = snap.telemetry.telemetry_live
            || snap.cam1_frame.is_some()
            || snap.cam2_frame.is_some()
            || self.recording;
        let interval_ms = if snap.local_power_profile == PowerProfile::Eco {
            33
        } else if self.reflex_enabled && has_live_feed {
            (1000 / snap.panel_hz.clamp(30, 120) as u64).max(8)
        } else if has_live_feed {
            16
        } else {
            33
        };
        ctx.request_repaint_after(std::time::Duration::from_millis(interval_ms));
    }
}

impl Drop for GcsApp {
    fn drop(&mut self) {
        self.media_recorder.stop_video();
        self.recorder = None;
        self.atmo_logger.reset_file();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn generates_survey_corridor_and_exports_qgc_formats() {
        let grid = generate_survey_grid(12.8231, 77.5102, 25.0, 12.0, 20.0, 0.0, false);
        assert!(grid.len() >= 8);
        let wpl = export_qgc_wpl_110(12.8231, 77.5102, &grid);
        assert!(wpl.starts_with("QGC WPL 110\n"));
        assert!(wpl.lines().count() == grid.len() + 2);

        let corr = generate_corridor_scan(12.8231, 77.5102, 80.0, 15.0, 25.0);
        assert_eq!(corr.len(), 4);
        let plan = export_qgc_plan_json(
            12.8231,
            77.5102,
            &corr,
            &[(12.823, 77.510), (12.824, 77.510), (12.824, 77.511)],
            &[(12.8235, 77.5105)],
        );
        assert!(plan.contains("\"fileType\": \"Plan\""));
        assert!(plan.contains("\"rallyPoints\""));

        let orb = generate_orbit_pattern(12.8231, 77.5102, 25.0, 20.0, 12);
        assert_eq!(orb.len(), 13);
        let fac = generate_facade_scan(12.8231, 77.5102, 40.0, 10.0, 30.0, 3);
        assert_eq!(fac.len(), 6);
        assert!(compute_gsd_cm_px(25.0) > 0.5);
        let fp = compute_camera_footprint(12.8231, 77.5102, 20.0, 0.0);
        assert_ne!(fp[0], fp[2]);
    }

    #[test]
    fn collect_active_errors_surfaces_rpi_cam_link_and_fc_alerts() {
        let mut s = HudSnapshot {
            telemetry: NormalizedTelemetry::default(),
            detections: DetectionBoxSet { frame_id: 0, inference_ms: 0.0, boxes: Vec::new() },
            lora: LoraInterlockFrame::default(),
            lora_usb_connected: false,
            lora_devices: Vec::new(),
            rf_hits: Vec::new(),
            nodes: Vec::new(),
            assignments: gcs_scheduler::compute_assignments(&[], 1),
            mode: OperatingMode::BenchAndPitStop,
            local_power_profile: PowerProfile::Auto,
            panel_hz: 60,
            peer_lost_banner: None,
            cam1_label: "OFFLINE".to_string(),
            cam2_label: "OFFLINE".to_string(),
            cam1_frame: None,
            cam2_frame: None,
            rc_channels: [1500; 18],
            mavlink_packets: 0,
            fc_params: Arc::new(HashMap::new()),
            fc_statustext: None,
            servo_outputs: [1500; 8],
            vibe_xyz: [0.0; 3],
            vibe_clipping: [0; 3],
            ekf_pos_var: 0.0,
            ekf_vel_var: 0.0,
            ekf_compass_var: 0.0,
            mav_msg_stats: Arc::new(Vec::new()),
            telem_history: Arc::new(Vec::new()),
            edge_mode_b: false,
            wind: WindState::default(),
            baro1_press_temp: None,
            baro2_press_temp: None,
            bme_chip_id: None,
            mavftp_status: MavFtpUploadStatus::default(),
            r_int_ohm: 0.02,
            link_latency_ms: 0.0,
            rangefinder_m: 0.0,
            multi_pos: MultiSourcePositions::default(),
            adsb_targets: Vec::new(),
            mp_param_meta: None,
            cam1_fps: 0.0,
            cam2_fps: 0.0,
            active_link_label: "AUTO".to_string(),
            link_error: Some("COM19 busy".to_string()),
            detected_ports: Arc::new(Vec::new()),
            radio_health: RadioLinkHealth::default(),
            rate_profile: StreamRateProfile::AutoRate,
            udp_packets_rx: 0,
            stream_packets_rx: 0,
            active_serial_baud: None,
            param_total_count: 0,
            param_sync_rev: 0,
            param_sync_in_progress: false,
            last_command_ack: None,
            fc_logs: Vec::new(),
            log_dl_status: FcLogDownloadStatus::default(),
            mag_cal: MagCalFeedback::default(),
            pid_history: Arc::new(Vec::new()),
            fc_alerts: Arc::new(vec![(3, "PreArm: Compass not calibrated".to_string())]),
            rpi_temp_c: Some(82.5),
            rpi_throttled: Some(0x1),
            rpi_peer_ip: Some("10.32.108.97".to_string()),
            cam1_caps: None,
            cam2_caps: None,
            vrx_device_name: None,
            lan_candidates: Arc::new(Vec::new()),
            lan_scan_status: None,
        };
        let errs = collect_active_errors(&s, CameraViewMode::AutoHideAbsent);
        assert!(errs.iter().any(|(c, m)| *c && m.contains("COM19 busy")));
        assert!(errs.iter().any(|(c, m)| *c && m.contains("UNDERVOLTAGE")));
        assert!(errs.iter().any(|(c, m)| *c && m.contains("82.5")));
        assert!(errs.iter().any(|(c, m)| *c && m.contains("PreArm")));
        assert!(!errs.iter().any(|(_, m)| m.contains("Cam 2 offline")));

        let errs_dual = collect_active_errors(&s, CameraViewMode::DualAlways);
        assert!(errs_dual.iter().any(|(_, m)| m.contains("Cam 2 offline")));
        s.link_error = None;
    }
}
