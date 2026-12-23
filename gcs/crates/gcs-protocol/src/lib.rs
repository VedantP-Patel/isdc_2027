//! Zero-copy wire headers, mesh capability beacons, telemetry frames,
//! detection bounding boxes, and LoRa kill-switch interlock frames.

use bytemuck::{Pod, Zeroable};
use serde::{Deserialize, Serialize};
use thiserror::Error;

pub const MESH_MULTICAST_ADDR: [u8; 4] = [239, 255, 42, 99];
pub const MESH_PORT: u16 = 42099;
pub const MAX_PACKET_BYTES: usize = 1400;

/// Logical stream IDs for 256-slot O(1) sliding-window deduplication.
pub mod stream_id {
    pub const MESH_CONTROL: u16 = 0;
    pub const TELEMETRY: u16 = 1;
    pub const CAM1_FPV_VIDEO: u16 = 2;
    pub const CAM2_NADIR_VIDEO: u16 = 3;
    pub const DETECTIONS: u16 = 4;
    pub const LORA_INTERLOCK: u16 = 5;
    pub const MISSION_BOOKMARK: u16 = 6;
}

/// Exact 8-byte zero-copy multipath header prepended to every UDP datagram.
#[repr(C, packed)]
#[derive(Copy, Clone, Debug, PartialEq, Eq, Pod, Zeroable)]
pub struct WireHeader {
    pub stream_id: u16,
    pub seq_num: u32,
    pub tx_us: u16,
}

impl WireHeader {
    pub const SIZE: usize = core::mem::size_of::<Self>();

    #[inline]
    pub fn new(stream_id: u16, seq_num: u32, tx_us: u16) -> Self {
        Self {
            stream_id: stream_id.to_le(),
            seq_num: seq_num.to_le(),
            tx_us: tx_us.to_le(),
        }
    }

    #[inline]
    pub fn stream(&self) -> u16 {
        u16::from_le(self.stream_id)
    }

    #[inline]
    pub fn seq(&self) -> u32 {
        u32::from_le(self.seq_num)
    }

    #[inline]
    pub fn tx_micros(&self) -> u16 {
        u16::from_le(self.tx_us)
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub enum GpuTier {
    Cpu = 0,
    MIGraphX = 1,
    DirectML = 2,
    Cuda = 3,
    TensorRT = 4,
}

impl GpuTier {
    pub fn label(self) -> &'static str {
        match self {
            GpuTier::Cpu => "CPU",
            GpuTier::MIGraphX => "MIGraphX",
            GpuTier::DirectML => "DirectML",
            GpuTier::Cuda => "CUDA",
            GpuTier::TensorRT => "TensorRT",
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum PowerProfile {
    Auto,
    CompetitionMax,
    Eco,
}

impl PowerProfile {
    pub fn label(self) -> &'static str {
        match self {
            PowerProfile::Auto => "AUTO",
            PowerProfile::CompetitionMax => "COMP MAX",
            PowerProfile::Eco => "ECO",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NodeCapabilityBeacon {
    pub node_id: u64,
    pub hostname: String,
    pub gpu_tier: GpuTier,
    pub gpu_name: String,
    pub free_vram_mb: u32,
    pub gpu_util_pct: u8,
    pub cpu_util_pct: u8,
    pub ac_power: bool,
    pub battery_pct: u8,
    pub battery_saver: bool,
    pub power_profile: PowerProfile,
    pub panel_hz: u16,
    pub has_lora_usb: bool,
    pub has_bench_hid: bool,
    pub is_pilot_pinned: bool,
    pub active_links: Vec<String>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub enum WorkloadTask {
    HudRender,
    TtsAudioOut,
    Cam1FpvAi,
    Cam2NadirAiAndReticle,
    SuperResAndFrameGen,
    TerrainMap3D,
    LogAnomalyAndPostProcess,
}

impl WorkloadTask {
    pub fn is_pinned(self) -> bool {
        matches!(self, WorkloadTask::HudRender | WorkloadTask::TtsAudioOut)
    }

    pub fn label(self) -> &'static str {
        match self {
            WorkloadTask::HudRender => "HUD Render",
            WorkloadTask::TtsAudioOut => "Piper TTS",
            WorkloadTask::Cam1FpvAi => "Cam1 FPV AI",
            WorkloadTask::Cam2NadirAiAndReticle => "Cam2 Nadir AI",
            WorkloadTask::SuperResAndFrameGen => "DLSS/FSR3 SR",
            WorkloadTask::TerrainMap3D => "3D Survey Map",
            WorkloadTask::LogAnomalyAndPostProcess => "Logs & PostProc",
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum AutopilotKind {
    Unknown,
    ArduPilot,
    Px4,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct NormalizedTelemetry {
    pub telemetry_live: bool,
    pub autopilot: AutopilotKind,
    pub armed: bool,
    pub fc_kill_active: bool,
    pub fc_kill_reason: Option<String>,
    pub flight_mode: String,
    pub roll_rad: f32,
    pub pitch_rad: f32,
    pub yaw_rad: f32,
    pub agl_ft: f32,
    pub vx_mps: f32,
    pub vy_mps: f32,
    pub wind_vx_mps: f32,
    pub wind_vy_mps: f32,
    pub battery_v: f32,
    pub battery_a: f32,
    pub battery_cells: u8,
    pub battery_remaining_pct: u8,
    pub ekf_healthy: bool,
    pub vibration_peak: f32,
    pub gps_lat: f64,
    pub gps_lon: f64,
    pub gps_sats: u8,
    pub esp_temp_c: Option<f32>,
    pub esp_humidity_pct: Option<f32>,
    pub esp_pressure_hpa: Option<f32>,
    pub rc_aux_bookmark_zone: u8,
    pub rc_aux_reticle_toggle: bool,
    pub packet_loss_pct: f32,
}

impl Default for NormalizedTelemetry {
    fn default() -> Self {
        Self {
            telemetry_live: false,
            autopilot: AutopilotKind::Unknown,
            armed: false,
            fc_kill_active: false,
            fc_kill_reason: None,
            flight_mode: "NO LINK".to_string(),
            roll_rad: 0.0,
            pitch_rad: 0.0,
            yaw_rad: 0.0,
            agl_ft: 0.0,
            vx_mps: 0.0,
            vy_mps: 0.0,
            wind_vx_mps: 0.0,
            wind_vy_mps: 0.0,
            battery_v: 0.0,
            battery_a: 0.0,
            battery_cells: 0,
            battery_remaining_pct: 0,
            ekf_healthy: false,
            vibration_peak: 0.0,
            gps_lat: 0.0,
            gps_lon: 0.0,
            gps_sats: 0,
            esp_temp_c: None,
            esp_humidity_pct: None,
            esp_pressure_hpa: None,
            rc_aux_bookmark_zone: 0,
            rc_aux_reticle_toggle: true,
            packet_loss_pct: 0.0,
        }
    }
}

pub const VIDEO_CHUNK_MAGIC: [u8; 4] = *b"ISDC";
pub const VIDEO_CHUNK_HEADER_LEN: usize = 12;

/// Compact 12-byte MTU-safe UDP JPEG chunk header (`"ISDC" + seq(u32 LE) + idx(u16 LE) + total(u16 LE)`).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct VideoChunkHeader {
    pub frame_seq: u32,
    pub chunk_idx: u16,
    pub total_chunks: u16,
}

impl VideoChunkHeader {
    pub fn parse(pkt: &[u8]) -> Option<Self> {
        if pkt.len() < VIDEO_CHUNK_HEADER_LEN || pkt[..4] != VIDEO_CHUNK_MAGIC {
            return None;
        }
        let frame_seq = u32::from_le_bytes([pkt[4], pkt[5], pkt[6], pkt[7]]);
        let chunk_idx = u16::from_le_bytes([pkt[8], pkt[9]]);
        let total_chunks = u16::from_le_bytes([pkt[10], pkt[11]]);
        if total_chunks == 0 || chunk_idx >= total_chunks {
            return None;
        }
        Some(Self {
            frame_seq,
            chunk_idx,
            total_chunks,
        })
    }

    pub fn encode(&self) -> [u8; VIDEO_CHUNK_HEADER_LEN] {
        let mut hdr = [0u8; VIDEO_CHUNK_HEADER_LEN];
        hdr[..4].copy_from_slice(&VIDEO_CHUNK_MAGIC);
        hdr[4..8].copy_from_slice(&self.frame_seq.to_le_bytes());
        hdr[8..10].copy_from_slice(&self.chunk_idx.to_le_bytes());
        hdr[10..12].copy_from_slice(&self.total_chunks.to_le_bytes());
        hdr
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DetectionBox {
    pub id: u32,
    pub camera_id: u8, // 0 = Cam1 FPV, 1 = Cam2 Nadir
    pub label: String,
    pub confidence: f32,
    /// Normalized [x1, y1, x2, y2] in 0.0..=1.0
    pub bbox_norm: [f32; 4],
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct DetectionBoxSet {
    pub frame_id: u64,
    pub inference_ms: f32,
    pub boxes: Vec<DetectionBox>,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum KillSwitchState {
    Unknown,
    ArmedOk,
    Triggered,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum LoraModuleType {
    IsdcEsp32Kill,
    IsdcEsp32Scanner,
    ReyaxAt,
    SeeedWioE5,
    EbyteUart,
    GenericLoRa,
    Unknown,
}

impl LoraModuleType {
    pub fn label(self) -> &'static str {
        match self {
            Self::IsdcEsp32Kill => "ISDC ESP32-SX1262 Kill",
            Self::IsdcEsp32Scanner => "ISDC RF Scanner",
            Self::ReyaxAt => "Reyax RYLR AT",
            Self::SeeedWioE5 => "Seeed Wio-E5",
            Self::EbyteUart => "Ebyte E22/E32",
            Self::GenericLoRa => "UART LoRa",
            Self::Unknown => "Probing...",
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoraDeviceSummary {
    pub port_name: String,
    pub adapter_label: String,
    pub vid: Option<u16>,
    pub pid: Option<u16>,
    pub baud: u32,
    pub module_type: LoraModuleType,
    pub freq_mhz: f32,
    pub band_label: String,
    pub wpc_compliant: bool,
    pub rssi_dbm: i16,
    pub snr_db: f32,
    pub state: KillSwitchState,
    pub rx_frames: u64,
    pub tx_frames: u64,
    pub connected: bool,
    pub last_rx_age_ms: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RfEmitterHit {
    pub freq_mhz: f32,
    pub band_label: String,
    pub rssi_dbm: i16,
    pub snr_db: f32,
    pub sf: u8,
    pub bw_khz: u16,
    pub pkt_len: u16,
    pub emitter_class: String,
    pub wpc_compliant: bool,
    pub last_seen_ms: u64,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct LoraInterlockFrame {
    pub state: KillSwitchState,
    pub rssi_dbm: i16,
    pub snr_db: f32,
    pub freq_mhz: f32,
    pub link_healthy: bool,
    pub source_node_id: u64,
}

impl Default for LoraInterlockFrame {
    fn default() -> Self {
        Self {
            state: KillSwitchState::Unknown,
            rssi_dbm: -127,
            snr_db: -20.0,
            freq_mhz: 865.2,
            link_healthy: false,
            source_node_id: 0,
        }
    }
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum MeshMessage {
    Capability(NodeCapabilityBeacon),
    Telemetry(NormalizedTelemetry),
    Detections(DetectionBoxSet),
    LoraInterlock(LoraInterlockFrame),
    Bookmark { zone: u8, label: String },
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamModeOption {
    pub width: u32,
    pub height: u32,
    pub max_fps: f32,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RemoteCamCaps {
    pub cam_id: u8,
    pub name: String,
    pub active_width: u32,
    pub active_height: u32,
    pub active_fps: f32,
    pub active_quality: u8,
    pub modes: Vec<CamModeOption>,
}

#[derive(Copy, Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum CameraViewMode {
    /// Automatically hide Cam 2 dock and C2 indicators when no Cam 2 stream is live.
    #[default]
    AutoHideAbsent,
    /// Always focus exclusively on Camera 1 HUD view.
    SingleCam1Focus,
    /// Always display Dual Camera PiP / Split dock even while Cam 2 is on standby.
    DualAlways,
}

impl CameraViewMode {
    pub fn next(self) -> Self {
        match self {
            Self::AutoHideAbsent => Self::SingleCam1Focus,
            Self::SingleCam1Focus => Self::DualAlways,
            Self::DualAlways => Self::AutoHideAbsent,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::AutoHideAbsent => "Auto",
            Self::SingleCam1Focus => "1-Cam",
            Self::DualAlways => "Dual",
        }
    }
}

#[derive(Debug, Error)]
pub enum ProtocolError {
    #[error("packet too short for 8-byte WireHeader")]
    TooShort,
    #[error("serialization error: {0}")]
    Codec(#[from] bincode::Error),
}

pub fn encode_packet(
    stream_id: u16,
    seq_num: u32,
    tx_us: u16,
    msg: &MeshMessage,
) -> Result<Vec<u8>, ProtocolError> {
    let hdr = WireHeader::new(stream_id, seq_num, tx_us);
    let payload = bincode::serialize(msg)?;
    let mut buf = Vec::with_capacity(WireHeader::SIZE + payload.len());
    buf.extend_from_slice(bytemuck::bytes_of(&hdr));
    buf.extend_from_slice(&payload);
    Ok(buf)
}

pub fn decode_packet(bytes: &[u8]) -> Result<(WireHeader, MeshMessage), ProtocolError> {
    if bytes.len() < WireHeader::SIZE {
        return Err(ProtocolError::TooShort);
    }
    let hdr: WireHeader = *bytemuck::from_bytes(&bytes[..WireHeader::SIZE]);
    let msg: MeshMessage = bincode::deserialize(&bytes[WireHeader::SIZE..])?;
    Ok((hdr, msg))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wire_header_is_exact_8_bytes() {
        assert_eq!(WireHeader::SIZE, 8);
        let h = WireHeader::new(stream_id::TELEMETRY, 0x1234_5678, 999);
        assert_eq!(h.stream(), stream_id::TELEMETRY);
        assert_eq!(h.seq(), 0x1234_5678);
        assert_eq!(h.tx_micros(), 999);
    }

    #[test]
    fn packet_round_trip() {
        let msg = MeshMessage::LoraInterlock(LoraInterlockFrame::default());
        let encoded = encode_packet(stream_id::LORA_INTERLOCK, 42, 1234, &msg).unwrap();
        let (hdr, decoded) = decode_packet(&encoded).unwrap();
        assert_eq!(hdr.stream(), stream_id::LORA_INTERLOCK);
        assert_eq!(hdr.seq(), 42);
        assert_eq!(decoded, msg);
    }
}
