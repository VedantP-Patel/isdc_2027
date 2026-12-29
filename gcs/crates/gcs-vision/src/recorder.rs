//! Wait-free `rtrb` ring-buffer background flight recorder & dual-cam media recorder (`recorder.rs`).
//! Guarantees zero disk-I/O stalls on the 30-240 Hz render thread.

use crate::LiveFrame;
use gcs_protocol::NormalizedTelemetry;
use image::codecs::jpeg::JpegEncoder;
use image::codecs::png::PngEncoder;
use image::{ColorType, ImageEncoder};
use rtrb::{Consumer, Producer, RingBuffer};
use serde::Serialize;
use std::fs::{File, OpenOptions};
use std::io::{BufWriter, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{self, SyncSender};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum PhotoFormat {
    Jpg,
    Png,
}

impl PhotoFormat {
    pub fn extension(self) -> &'static str {
        match self {
            Self::Jpg => "jpg",
            Self::Png => "png",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Jpg => "JPG",
            Self::Png => "PNG",
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VideoFormat {
    AviMjpeg,
    Mp4Ffmpeg,
    TelemetryOnly,
}

impl VideoFormat {
    pub fn label(self) -> &'static str {
        match self {
            Self::AviMjpeg => "AVI (MJPEG)",
            Self::Mp4Ffmpeg => "MP4 (FFmpeg)",
            Self::TelemetryOnly => "SRT + JSONL Only",
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum CaptureCamTarget {
    Both,
    Cam1Only,
    Cam2Only,
}

impl CaptureCamTarget {
    pub fn include_cam1(self) -> bool {
        matches!(self, Self::Both | Self::Cam1Only)
    }

    pub fn include_cam2(self) -> bool {
        matches!(self, Self::Both | Self::Cam2Only)
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Both => "Both Cams",
            Self::Cam1Only => "Cam 1 Only",
            Self::Cam2Only => "Cam 2 Only",
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum AtmoLogMode {
    RcCh9,
    RcCh7,
    RcCh5,
    RcCh6,
    RcCh8,
    AlwaysOn,
    Off,
}

impl AtmoLogMode {
    pub fn rc_channel_1based(self) -> Option<usize> {
        match self {
            Self::RcCh9 => Some(9),
            Self::RcCh5 => Some(5),
            Self::RcCh6 => Some(6),
            Self::RcCh7 => Some(7),
            Self::RcCh8 => Some(8),
            Self::AlwaysOn | Self::Off => None,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::RcCh9 => "RC CH9 (>=1700)",
            Self::RcCh7 => "RC CH7 (>1500)",
            Self::RcCh5 => "RC CH5 (>1500)",
            Self::RcCh6 => "RC CH6 (>1500)",
            Self::RcCh8 => "RC CH8 (>1500)",
            Self::AlwaysOn => "Always On",
            Self::Off => "Off",
        }
    }
}

#[derive(Clone, Debug)]
pub struct AtmoCsvSample {
    pub flight_mode: String,
    pub armed: bool,
    pub gps_lat: f64,
    pub gps_lon: f64,
    pub agl_ft: f32,
    pub temp_c: Option<f32>,
    pub pressure_hpa: Option<f32>,
    pub humidity_pct: Option<f32>,
    pub baro1_press_temp: Option<(f32, f32)>,
    pub baro2_press_temp: Option<(f32, f32)>,
    pub bme_chip_id: Option<u8>,
    pub kill_state: String,
    pub lora_rssi_dbm: Option<i16>,
}

/// 2 Hz (500 ms) spreadsheet-friendly BMP/BME280 CSV logger (local date/time + 0.00-based elapsed timing).
pub struct AtmoCsvLogger {
    file_started_at: Option<Instant>,
    session_started_at: Option<Instant>,
    last_write_at: Option<Instant>,
    ch9_hold_since: Option<Instant>,
    pub active: bool,
    pub session_id: u32,
    pub rows_written: u64,
    pub current_csv_path: Option<PathBuf>,
    writer: Option<BufWriter<File>>,
}

impl Default for AtmoCsvLogger {
    fn default() -> Self {
        Self::new()
    }
}

impl AtmoCsvLogger {
    pub fn new() -> Self {
        Self {
            file_started_at: None,
            session_started_at: None,
            last_write_at: None,
            ch9_hold_since: None,
            active: false,
            session_id: 0,
            rows_written: 0,
            current_csv_path: None,
            writer: None,
        }
    }

    pub fn reset_file(&mut self) {
        if let Some(ref mut w) = self.writer {
            let _ = w.flush();
        }
        self.writer = None;
        self.current_csv_path = None;
        self.file_started_at = None;
        self.session_started_at = None;
    }

    /// Evaluate toggle & log at 2 Hz (`>= 480 ms` interval). Returns `Some(true)` on transition ON, `Some(false)` on OFF.
    pub fn step(
        &mut self,
        mode: AtmoLogMode,
        rc_channels: &[u16],
        telemetry_live: bool,
        out_dir: &Path,
        sample: &AtmoCsvSample,
    ) -> Option<bool> {
        let (want_active, rc_pwm) = match mode {
            AtmoLogMode::Off => {
                self.ch9_hold_since = None;
                (false, 0u16)
            }
            AtmoLogMode::AlwaysOn => {
                self.ch9_hold_since = None;
                let has_data = telemetry_live
                    || sample.temp_c.is_some()
                    || sample.pressure_hpa.is_some()
                    || sample.baro1_press_temp.is_some()
                    || sample.baro2_press_temp.is_some();
                (has_data, 0u16)
            }
            AtmoLogMode::RcCh9 => {
                let pwm = rc_channels.get(8).copied().unwrap_or(1500);
                if !telemetry_live || pwm == 0 || pwm > 2500 {
                    self.ch9_hold_since = None;
                    (false, pwm)
                } else if self.active {
                    (pwm >= 1625, pwm)
                } else if pwm >= 1700 {
                    let hold = self.ch9_hold_since.get_or_insert_with(Instant::now);
                    (hold.elapsed() >= std::time::Duration::from_millis(200), pwm)
                } else {
                    self.ch9_hold_since = None;
                    (false, pwm)
                }
            }
            _ => {
                let ch = mode.rc_channel_1based().unwrap_or(7);
                let pwm = rc_channels.get(ch.saturating_sub(1)).copied().unwrap_or(1500);
                (telemetry_live && pwm > 1500, pwm)
            }
        };

        let mut transition: Option<bool> = None;
        if want_active && !self.active {
            self.active = true;
            self.session_id += 1;
            self.session_started_at = Some(Instant::now());
            self.last_write_at = None;
            transition = Some(true);
        } else if !want_active && self.active {
            self.active = false;
            if let Some(ref mut w) = self.writer {
                let _ = w.flush();
            }
            transition = Some(false);
        }

        if !self.active {
            return transition;
        }
        if let Some(prev) = self.last_write_at {
            if prev.elapsed().as_millis() < 480 {
                return transition;
            }
        }
        let now = Instant::now();
        self.last_write_at = Some(now);

        if self.writer.is_none() {
            let tel_dir = out_dir.join("Telemetry");
            if std::fs::create_dir_all(&tel_dir).is_ok() {
                let path = tel_dir.join(format!("Flight_Log_{}.csv", ist_timestamp_tag()));
                if let Ok(file) = File::create(&path) {
                    let mut bw = BufWriter::new(file);
                    let _ = writeln!(
                        bw,
                        "ist_time,elapsed_s,flight_mode,armed,agl_m,agl_ft,temp_c,pressure_hpa,humidity_pct,dew_point_c,air_density_kg_m3,baro1_hpa,baro1_temp_c,baro2_hpa,baro2_temp_c,gps_lat,gps_lon,kill_state,lora_rssi_dbm,sensor_source,ist_date,session_id,rc_ch_pwm"
                    );
                    let _ = bw.flush();
                    self.file_started_at = Some(now);
                    self.current_csv_path = Some(path);
                    self.writer = Some(bw);
                }
            }
        }

        if let Some(ref mut w) = self.writer {
            let (iyr, imo, id, ihh, imm, iss) = ist_ymdhms();
            let ist_date = format!("{iyr:04}-{imo:02}-{id:02}");
            let ist_time = format!("{ihh:02}:{imm:02}:{iss:02}");
            let elapsed_raw =
                self.file_started_at.map(|t| now.saturating_duration_since(t).as_secs_f32()).unwrap_or(0.0);
            let elapsed_s = (elapsed_raw * 2.0).round() * 0.5;
            let agl_m = sample.agl_ft * 0.3048;

            let opt_f = |v: Option<f32>, prec: usize| -> String {
                v.map(|x| format!("{x:.prec$}")).unwrap_or_default()
            };
            let air_density = match (sample.temp_c, sample.pressure_hpa) {
                (Some(tc), Some(ph)) if ph > 10.0 => {
                    let rho = (ph * 100.0) / (287.05 * (tc + 273.15).max(50.0));
                    format!("{rho:.4}")
                }
                _ => String::new(),
            };
            let dew_point = match (sample.temp_c, sample.humidity_pct) {
                (Some(tc), Some(rh)) if (0.5..=99.8).contains(&rh) => {
                    let g = (rh / 100.0).ln() + (17.625 * tc) / (243.04 + tc);
                    let dp = (243.04 * g) / (17.625 - g);
                    format!("{dp:.2}")
                }
                _ => String::new(),
            };
            let (b1p, b1t) = sample
                .baro1_press_temp
                .map(|(p, t)| (format!("{p:.2}"), format!("{t:.2}")))
                .unwrap_or_default();
            let (b2p, b2t) = sample
                .baro2_press_temp
                .map(|(p, t)| (format!("{p:.2}"), format!("{t:.2}")))
                .unwrap_or_default();
            let sensor_lbl = match sample.bme_chip_id {
                Some(0x60) => "BME280_0x60",
                Some(0x58) => "BMP280_0x58",
                _ if sample.baro2_press_temp.is_some() => "BARO2_EXT",
                _ if sample.baro1_press_temp.is_some() => "BARO1_FC_FALLBACK",
                _ => "NONE",
            };
            let safe_mode = sample.flight_mode.replace(',', "_");
            let armed_str = if sample.armed { "ARMED" } else { "DISARMED" };
            let kill_clean =
                if sample.kill_state.is_empty() { "UNKNOWN" } else { sample.kill_state.as_str() };
            let rssi_str = sample.lora_rssi_dbm.map(|r| r.to_string()).unwrap_or_default();
            let lat_s =
                if sample.gps_lat.abs() > 0.05 { format!("{:.7}", sample.gps_lat) } else { String::new() };
            let lon_s =
                if sample.gps_lon.abs() > 0.05 { format!("{:.7}", sample.gps_lon) } else { String::new() };

            let _ = writeln!(
                w,
                "{ist_time},{elapsed_s:.1},{safe_mode},{armed_str},{agl_m:.2},{:.2},{},{},{},{dew_point},{air_density},{b1p},{b1t},{b2p},{b2t},{lat_s},{lon_s},{kill_clean},{rssi_str},{sensor_lbl},{ist_date},{},{rc_pwm}",
                sample.agl_ft,
                opt_f(sample.temp_c, 2),
                opt_f(sample.pressure_hpa, 2),
                opt_f(sample.humidity_pct, 1),
                self.session_id,
            );
            let _ = w.flush();
            self.rows_written += 1;
        }
        transition
    }
}

/// India Standard Time (`YYYY-MM-DD_HH-MM-SS_IST`) tag for organized logs and media.
pub fn ist_timestamp_tag() -> String {
    let (yr, m, d, hh, mm, ss) = ist_ymdhms();
    format!("{yr:04}-{m:02}-{d:02}_{hh:02}-{mm:02}-{ss:02}_IST")
}

/// India Standard Time (`YYYY-MM-DD_HH-MM-SS_mmm_IST`) tag with milliseconds for unique snaps.
pub fn ist_timestamp_ms_tag() -> String {
    let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = dur.as_secs() as i64 + 19_800;
    let ms = dur.subsec_millis();
    let (yr, m, d, hh, mm, ss, _ms) = unix_secs_to_ymdhms_ms(secs, 0);
    format!("{yr:04}-{m:02}-{d:02}_{hh:02}-{mm:02}-{ss:02}_{ms:03}_IST")
}

/// Pure-Rust local wall-clock tag (`YYYY-MM-DD_HH-MM-SS`) matching OS desktop file dates.
pub fn local_timestamp_tag() -> String {
    let (yr, m, d, hh, mm, ss, _ms) = local_ymdhms_ms();
    format!("{yr:04}-{m:02}-{d:02}_{hh:02}-{mm:02}-{ss:02}")
}

/// Pure-Rust UTC timestamp tag (`YYYYMMDD_HHMMSS`) without external date crates.
pub fn utc_timestamp_tag() -> String {
    let (yr, m, d, hh, mm, ss, _ms) = utc_ymdhms_ms();
    format!("{yr:04}{m:02}{d:02}_{hh:02}{mm:02}{ss:02}")
}

/// Pure-Rust UTC timestamp tag with milliseconds (`YYYYMMDD_HHMMSS_mmm`) for unique snaps.
pub fn utc_timestamp_ms_tag() -> String {
    let (yr, m, d, hh, mm, ss, ms) = utc_ymdhms_ms();
    format!("{yr:04}{m:02}{d:02}_{hh:02}{mm:02}{ss:02}_{ms:03}")
}

fn local_ymdhms_ms() -> (i64, i64, i64, i64, i64, i64, u32) {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        extern "system" {
            fn GetLocalTime(lp_system_time: *mut [u16; 8]);
        }
        let mut st = [0u16; 8];
        // SAFETY: `st` is an 8-u16 stack array matching Win32 `SYSTEMTIME`.
        unsafe { GetLocalTime(&mut st) };
        return (
            st[0] as i64,
            st[1] as i64,
            st[3] as i64,
            st[4] as i64,
            st[5] as i64,
            st[6] as i64,
            st[7] as u32,
        );
    }
    #[cfg(unix)]
    {
        #[repr(C)]
        struct PosixTm {
            tm_sec: i32,
            tm_min: i32,
            tm_hour: i32,
            tm_mday: i32,
            tm_mon: i32,
            tm_year: i32,
            _pad: [isize; 6],
        }
        extern "C" {
            fn localtime_r(timep: *const i64, result: *mut PosixTm) -> *mut PosixTm;
        }
        let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
        let secs = dur.as_secs() as i64;
        let ms = dur.subsec_millis();
        let mut tm =
            PosixTm { tm_sec: 0, tm_min: 0, tm_hour: 0, tm_mday: 1, tm_mon: 0, tm_year: 70, _pad: [0; 6] };
        // SAFETY: `secs` and `tm` are valid stack pointers passed to POSIX `localtime_r`.
        let ptr = unsafe { localtime_r(&secs, &mut tm) };
        if !ptr.is_null() {
            return (
                tm.tm_year as i64 + 1900,
                tm.tm_mon as i64 + 1,
                tm.tm_mday as i64,
                tm.tm_hour as i64,
                tm.tm_min as i64,
                tm.tm_sec as i64,
                ms,
            );
        }
        return utc_ymdhms_ms();
    }
    #[allow(unreachable_code)]
    utc_ymdhms_ms()
}

fn utc_ymdhms_ms() -> (i64, i64, i64, i64, i64, i64, u32) {
    let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = dur.as_secs() as i64;
    let ms = dur.subsec_millis();
    unix_secs_to_ymdhms_ms(secs, ms)
}

/// India Standard Time (`UTC+05:30`) 24-hour wall clock.
fn ist_ymdhms() -> (i64, i64, i64, i64, i64, i64) {
    let dur = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default();
    let secs = dur.as_secs() as i64 + 19_800;
    let (yr, m, d, hh, mm, ss, _ms) = unix_secs_to_ymdhms_ms(secs, 0);
    (yr, m, d, hh, mm, ss)
}

fn unix_secs_to_ymdhms_ms(secs: i64, ms: u32) -> (i64, i64, i64, i64, i64, i64, u32) {
    let days = secs.div_euclid(86_400);
    let rem = secs.rem_euclid(86_400);
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let y = yoe + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = doy - (153 * mp + 2) / 5 + 1;
    let m = mp + if mp < 10 { 3 } else { -9 };
    let yr = y + if m <= 2 { 1 } else { 0 };
    let hh = rem / 3600;
    let mm = (rem % 3600) / 60;
    let ss = rem % 60;
    (yr, m, d, hh, mm, ss, ms)
}

/// Encode `LiveFrame` RGBA buffer into JPEG bytes (strips alpha cleanly).
pub fn encode_frame_jpeg(frame: &LiveFrame, quality: u8) -> Result<Vec<u8>, String> {
    let expected = (frame.width as usize).saturating_mul(frame.height as usize).saturating_mul(4);
    if frame.width == 0 || frame.height == 0 || frame.rgba.len() < expected {
        return Err("invalid RGBA frame dimensions".to_string());
    }
    let mut rgb = Vec::with_capacity((frame.width * frame.height * 3) as usize);
    for px in frame.rgba[..expected].chunks_exact(4) {
        rgb.push(px[0]);
        rgb.push(px[1]);
        rgb.push(px[2]);
    }
    let mut out = Vec::with_capacity(64 * 1024);
    let enc = JpegEncoder::new_with_quality(&mut out, quality.clamp(20, 95));
    enc.write_image(&rgb, frame.width, frame.height, ColorType::Rgb8.into())
        .map_err(|e| format!("jpeg encode failed: {e}"))?;
    Ok(out)
}

/// Encode `LiveFrame` RGBA buffer into PNG bytes.
pub fn encode_frame_png(frame: &LiveFrame) -> Result<Vec<u8>, String> {
    let expected = (frame.width as usize).saturating_mul(frame.height as usize).saturating_mul(4);
    if frame.width == 0 || frame.height == 0 || frame.rgba.len() < expected {
        return Err("invalid RGBA frame dimensions".to_string());
    }
    let mut out = Vec::with_capacity(128 * 1024);
    let enc = PngEncoder::new(&mut out);
    enc.write_image(&frame.rgba[..expected], frame.width, frame.height, ColorType::Rgba8.into())
        .map_err(|e| format!("png encode failed: {e}"))?;
    Ok(out)
}

struct AviIndexEntry {
    offset_from_movi: u32,
    size: u32,
}

/// Zero-dependency RIFF AVI 1.0 MJPEG writer playable in VLC and Windows Media Player.
pub struct MjpegAviWriter {
    writer: BufWriter<File>,
    width: u32,
    height: u32,
    started_at: Instant,
    movi_payload_bytes: u32,
    max_frame_bytes: u32,
    index: Vec<AviIndexEntry>,
    finished: bool,
}

impl MjpegAviWriter {
    const OFFSET_RIFF_SIZE: u64 = 4;
    const OFFSET_AVIH_USEC: u64 = 32;
    const OFFSET_AVIH_MAX_BPS: u64 = 36;
    const OFFSET_AVIH_TOTAL_FRAMES: u64 = 48;
    const OFFSET_AVIH_BUF_SIZE: u64 = 60;
    const OFFSET_STRH_RATE: u64 = 132;
    const OFFSET_STRH_LENGTH: u64 = 140;
    const OFFSET_STRH_BUF_SIZE: u64 = 144;
    const OFFSET_MOVI_SIZE: u64 = 216;

    pub fn create(path: &Path, width: u32, height: u32) -> Result<Self, String> {
        if let Some(parent) = path.parent() {
            std::fs::create_dir_all(parent).map_err(|e| format!("mkdir failed: {e}"))?;
        }
        let file = File::create(path).map_err(|e| format!("create avi failed: {e}"))?;
        let mut w = BufWriter::new(file);

        let mut hdr = Vec::with_capacity(224);
        hdr.extend_from_slice(b"RIFF");
        hdr.extend_from_slice(&0u32.to_le_bytes()); // [4] patched on finish
        hdr.extend_from_slice(b"AVI ");

        // LIST hdrl (size = 192 bytes: 'hdrl' + avih(64) + LIST strl(124))
        hdr.extend_from_slice(b"LIST");
        hdr.extend_from_slice(&192u32.to_le_bytes());
        hdr.extend_from_slice(b"hdrl");

        // avih (56 bytes payload)
        hdr.extend_from_slice(b"avih");
        hdr.extend_from_slice(&56u32.to_le_bytes());
        hdr.extend_from_slice(&66_667u32.to_le_bytes()); // [32] dwMicroSecPerFrame (~15 fps)
        hdr.extend_from_slice(&2_000_000u32.to_le_bytes()); // [36] dwMaxBytesPerSec
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwPaddingGranularity
        hdr.extend_from_slice(&0x10u32.to_le_bytes()); // dwFlags: AVIF_HASINDEX
        hdr.extend_from_slice(&0u32.to_le_bytes()); // [48] dwTotalFrames
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwInitialFrames
        hdr.extend_from_slice(&1u32.to_le_bytes()); // dwStreams
        hdr.extend_from_slice(&(width * height * 3).to_le_bytes()); // [60] dwSuggestedBufferSize
        hdr.extend_from_slice(&width.to_le_bytes());
        hdr.extend_from_slice(&height.to_le_bytes());
        hdr.extend_from_slice(&[0u8; 16]); // dwReserved[4]

        // LIST strl (size = 116 bytes: 'strl' + strh(64) + strf(48))
        hdr.extend_from_slice(b"LIST");
        hdr.extend_from_slice(&116u32.to_le_bytes());
        hdr.extend_from_slice(b"strl");

        // strh (56 bytes payload)
        hdr.extend_from_slice(b"strh");
        hdr.extend_from_slice(&56u32.to_le_bytes());
        hdr.extend_from_slice(b"vids");
        hdr.extend_from_slice(b"MJPG");
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwFlags
        hdr.extend_from_slice(&0u16.to_le_bytes()); // wPriority
        hdr.extend_from_slice(&0u16.to_le_bytes()); // wLanguage
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwInitialFrames
        hdr.extend_from_slice(&1000u32.to_le_bytes()); // dwScale
        hdr.extend_from_slice(&15_000u32.to_le_bytes()); // [132] dwRate (15.0 fps)
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwStart
        hdr.extend_from_slice(&0u32.to_le_bytes()); // [140] dwLength
        hdr.extend_from_slice(&(width * height * 3).to_le_bytes()); // [144] dwSuggestedBufferSize
        hdr.extend_from_slice(&0xFFFF_FFFFu32.to_le_bytes()); // dwQuality
        hdr.extend_from_slice(&0u32.to_le_bytes()); // dwSampleSize
        hdr.extend_from_slice(&0i16.to_le_bytes());
        hdr.extend_from_slice(&0i16.to_le_bytes());
        hdr.extend_from_slice(&(width as i16).to_le_bytes());
        hdr.extend_from_slice(&(height as i16).to_le_bytes());

        // strf (40 bytes BITMAPINFOHEADER)
        hdr.extend_from_slice(b"strf");
        hdr.extend_from_slice(&40u32.to_le_bytes());
        hdr.extend_from_slice(&40u32.to_le_bytes()); // biSize
        hdr.extend_from_slice(&(width as i32).to_le_bytes());
        hdr.extend_from_slice(&(height as i32).to_le_bytes());
        hdr.extend_from_slice(&1u16.to_le_bytes()); // biPlanes
        hdr.extend_from_slice(&24u16.to_le_bytes()); // biBitCount
        hdr.extend_from_slice(b"MJPG");
        hdr.extend_from_slice(&(width * height * 3).to_le_bytes());
        hdr.extend_from_slice(&[0u8; 16]);

        // LIST movi header (total header = 224 bytes)
        hdr.extend_from_slice(b"LIST");
        hdr.extend_from_slice(&4u32.to_le_bytes()); // [216] movi size patched on finish
        hdr.extend_from_slice(b"movi");
        debug_assert_eq!(hdr.len(), 224);

        w.write_all(&hdr).map_err(|e| format!("write avi header failed: {e}"))?;

        Ok(Self {
            writer: w,
            width,
            height,
            started_at: Instant::now(),
            movi_payload_bytes: 0,
            max_frame_bytes: 0,
            index: Vec::new(),
            finished: false,
        })
    }

    pub fn write_jpeg_frame(&mut self, jpeg: &[u8]) -> Result<(), String> {
        let len = jpeg.len() as u32;
        let padded = len + (len & 1);
        // Offset relative to start of 'movi' data (after 'movi' FourCC = +4)
        let offset_from_movi = 4u32.saturating_add(self.movi_payload_bytes);
        self.writer
            .write_all(b"00dc")
            .and_then(|_| self.writer.write_all(&len.to_le_bytes()))
            .and_then(|_| self.writer.write_all(jpeg))
            .map_err(|e| format!("write avi frame failed: {e}"))?;
        if (len & 1) != 0 {
            self.writer.write_all(&[0u8]).map_err(|e| format!("write avi pad failed: {e}"))?;
        }
        self.movi_payload_bytes = self.movi_payload_bytes.saturating_add(8 + padded);
        self.max_frame_bytes = self.max_frame_bytes.max(len);
        self.index.push(AviIndexEntry { offset_from_movi, size: len });
        Ok(())
    }

    pub fn frame_count(&self) -> usize {
        self.index.len()
    }

    pub fn finish(&mut self) -> Result<usize, String> {
        if self.finished {
            return Ok(self.index.len());
        }
        self.finished = true;
        let frames = self.index.len() as u32;
        let idx1_bytes = frames.saturating_mul(16);
        self.writer
            .write_all(b"idx1")
            .and_then(|_| self.writer.write_all(&idx1_bytes.to_le_bytes()))
            .map_err(|e| format!("write idx1 header failed: {e}"))?;
        for entry in &self.index {
            self.writer
                .write_all(b"00dc")
                .and_then(|_| self.writer.write_all(&0x10u32.to_le_bytes()))
                .and_then(|_| self.writer.write_all(&entry.offset_from_movi.to_le_bytes()))
                .and_then(|_| self.writer.write_all(&entry.size.to_le_bytes()))
                .map_err(|e| format!("write idx1 entry failed: {e}"))?;
        }

        let elapsed_s = self.started_at.elapsed().as_secs_f64().max(0.1);
        let avg_fps = ((frames as f64) / elapsed_s).clamp(1.0, 120.0);
        let usec_per_frame = (1_000_000.0 / avg_fps).round() as u32;
        let rate_thousand = (avg_fps * 1000.0).round() as u32;
        let max_bps = (self.max_frame_bytes as f64 * avg_fps) as u32;
        let movi_size = 4u32.saturating_add(self.movi_payload_bytes);
        let total_file_bytes =
            224u32.saturating_add(self.movi_payload_bytes).saturating_add(8).saturating_add(idx1_bytes);
        let riff_size = total_file_bytes.saturating_sub(8);

        self.writer.flush().map_err(|e| format!("flush avi failed: {e}"))?;
        let file = self.writer.get_mut();
        let mut patch = |pos: u64, val: u32| -> Result<(), String> {
            file.seek(SeekFrom::Start(pos))
                .and_then(|_| file.write_all(&val.to_le_bytes()))
                .map_err(|e| format!("patch avi offset {pos} failed: {e}"))
        };
        patch(Self::OFFSET_RIFF_SIZE, riff_size)?;
        patch(Self::OFFSET_AVIH_USEC, usec_per_frame)?;
        patch(Self::OFFSET_AVIH_MAX_BPS, max_bps)?;
        patch(Self::OFFSET_AVIH_TOTAL_FRAMES, frames)?;
        patch(Self::OFFSET_AVIH_BUF_SIZE, self.max_frame_bytes.max(1024))?;
        patch(Self::OFFSET_STRH_RATE, rate_thousand)?;
        patch(Self::OFFSET_STRH_LENGTH, frames)?;
        patch(Self::OFFSET_STRH_BUF_SIZE, self.max_frame_bytes.max(1024))?;
        patch(Self::OFFSET_MOVI_SIZE, movi_size)?;
        file.flush().map_err(|e| format!("final avi flush failed: {e}"))?;
        Ok(self.index.len())
    }
}

impl Drop for MjpegAviWriter {
    fn drop(&mut self) {
        let _ = self.finish();
    }
}

enum ActiveStreamSink {
    Avi(MjpegAviWriter),
    Ffmpeg { child: Child, stdin: Option<ChildStdin>, frames: usize },
}

impl ActiveStreamSink {
    fn open(
        path_without_ext: &Path,
        width: u32,
        height: u32,
        format: VideoFormat,
    ) -> Result<(Self, PathBuf, bool), String> {
        if let Some(parent) = path_without_ext.parent() {
            std::fs::create_dir_all(parent).map_err(|e| format!("mkdir failed: {e}"))?;
        }
        if format == VideoFormat::Mp4Ffmpeg {
            let mp4_path = path_without_ext.with_extension("mp4");
            let ffmpeg_bin = resolve_ffmpeg_executable();
            let spawn_res = Command::new(&ffmpeg_bin)
                .args([
                    "-y",
                    "-loglevel",
                    "error",
                    "-f",
                    "image2pipe",
                    "-vcodec",
                    "mjpeg",
                    "-framerate",
                    "15",
                    "-i",
                    "-",
                    "-c:v",
                    "libx264",
                    "-preset",
                    "veryfast",
                    "-crf",
                    "23",
                    "-tune",
                    "zerolatency",
                    "-g",
                    "30",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+frag_keyframe+empty_moov+default_base_moof",
                ])
                .arg(&mp4_path)
                .stdin(Stdio::piped())
                .stdout(Stdio::null())
                .stderr(Stdio::null())
                .spawn();
            if let Ok(mut child) = spawn_res {
                let stdin = child.stdin.take();
                return Ok((Self::Ffmpeg { child, stdin, frames: 0 }, mp4_path, false));
            }
            // Fall back to pure-Rust AVI if ffmpeg is unavailable
            let avi_path = path_without_ext.with_extension("avi");
            let avi = MjpegAviWriter::create(&avi_path, width, height)?;
            return Ok((Self::Avi(avi), avi_path, true));
        }

        let avi_path = path_without_ext.with_extension("avi");
        let avi = MjpegAviWriter::create(&avi_path, width, height)?;
        Ok((Self::Avi(avi), avi_path, false))
    }

    fn dimensions(&self) -> Option<(u32, u32)> {
        match self {
            Self::Avi(w) => Some((w.width, w.height)),
            Self::Ffmpeg { .. } => None,
        }
    }

    fn write_jpeg(&mut self, jpeg: &[u8]) -> Result<(), String> {
        match self {
            Self::Avi(w) => w.write_jpeg_frame(jpeg),
            Self::Ffmpeg { stdin, frames, .. } => {
                let Some(ref mut pipe) = stdin else {
                    return Err("ffmpeg stdin closed".to_string());
                };
                pipe.write_all(jpeg).map_err(|e| format!("ffmpeg write failed: {e}"))?;
                *frames += 1;
                Ok(())
            }
        }
    }

    fn finish(mut self) -> usize {
        match &mut self {
            Self::Avi(w) => w.finish().unwrap_or(0),
            Self::Ffmpeg { child, stdin, frames } => {
                drop(stdin.take());
                let _ = child.wait();
                *frames
            }
        }
    }
}

enum MediaCommand {
    SaveSnap {
        snap_dir: PathBuf,
        tag: String,
        format: PhotoFormat,
        cam1: Option<(String, Arc<LiveFrame>)>,
        cam2: Option<(String, Arc<LiveFrame>)>,
        meta: serde_json::Value,
    },
    StartVideo {
        videos_dir: PathBuf,
        session_tag: String,
        format: VideoFormat,
        target: CaptureCamTarget,
    },
    PushVideoFrame {
        cam_idx: u8, // 0 = Cam 1, 1 = Cam 2
        frame: Arc<LiveFrame>,
    },
    StopVideo,
    Shutdown,
}

/// Non-blocking background worker for dual-camera snapshots (`JPG`/`PNG`) and video (`AVI`/`MP4`).
pub struct MediaRecorder {
    tx: SyncSender<MediaCommand>,
    status_note: Arc<Mutex<Option<(String, Instant)>>>,
    worker: Option<thread::JoinHandle<()>>,
}

impl MediaRecorder {
    pub fn spawn() -> Self {
        let (tx, rx) = mpsc::sync_channel::<MediaCommand>(32);
        let status_note: Arc<Mutex<Option<(String, Instant)>>> = Arc::new(Mutex::new(None));
        let status_w = Arc::clone(&status_note);

        let worker = thread::Builder::new()
            .name("gcs-media-recorder".to_string())
            .spawn(move || {
                struct ActiveSession {
                    videos_dir: PathBuf,
                    session_tag: String,
                    format: VideoFormat,
                    target: CaptureCamTarget,
                    cam1: Option<ActiveStreamSink>,
                    cam2: Option<ActiveStreamSink>,
                    fell_back_avi: bool,
                }

                let set_note = |msg: String| {
                    if let Ok(mut g) = status_w.lock() {
                        *g = Some((msg, Instant::now()));
                    }
                };

                let mut active: Option<ActiveSession> = None;

                let close_session = |sess: ActiveSession, notify: bool| {
                    let c1 = sess.cam1.map(ActiveStreamSink::finish).unwrap_or(0);
                    let c2 = sess.cam2.map(ActiveStreamSink::finish).unwrap_or(0);
                    if notify && (c1 > 0 || c2 > 0) {
                        let ext = if sess.format == VideoFormat::Mp4Ffmpeg && !sess.fell_back_avi {
                            "MP4"
                        } else {
                            "AVI"
                        };
                        set_note(format!(
                            "REC SAVED {ext}: C1={c1}f C2={c2}f ({})",
                            sess.videos_dir.display()
                        ));
                    }
                };

                while let Ok(cmd) = rx.recv() {
                    match cmd {
                        MediaCommand::SaveSnap { snap_dir, tag, format, cam1, cam2, mut meta } => {
                            let _ = std::fs::create_dir_all(&snap_dir);
                            let ext = format.extension();
                            let mut saved_cams = Vec::new();
                            for (slot_key, label_key, opt) in
                                [("cam1", "cam1_label", cam1), ("cam2", "cam2_label", cam2)]
                            {
                                if let Some((lbl, frame)) = opt {
                                    let encoded = match format {
                                        PhotoFormat::Jpg => encode_frame_jpeg(&frame, 92),
                                        PhotoFormat::Png => encode_frame_png(&frame),
                                    };
                                    if let Ok(bytes) = encoded {
                                        let fname = format!("snap_{tag}_{slot_key}.{ext}");
                                        let fpath = snap_dir.join(&fname);
                                        if std::fs::write(&fpath, &bytes).is_ok() {
                                            if let Some(obj) = meta.as_object_mut() {
                                                obj.insert(
                                                    format!("{slot_key}_file"),
                                                    serde_json::Value::String(fname),
                                                );
                                                obj.insert(
                                                    label_key.to_string(),
                                                    serde_json::Value::String(lbl),
                                                );
                                            }
                                            saved_cams.push(slot_key.to_uppercase());
                                        }
                                    }
                                }
                            }
                            let json_path = snap_dir.join(format!("snap_{tag}.json"));
                            if let Ok(js) = serde_json::to_string_pretty(&meta) {
                                let _ = std::fs::write(&json_path, js);
                            }
                            if saved_cams.is_empty() {
                                set_note(format!(
                                    "SNAP: NO LIVE CAM FRAME (JSON ONLY in {})",
                                    snap_dir.display()
                                ));
                            } else {
                                set_note(format!(
                                    "SNAP SAVED [{} {}] -> {}",
                                    saved_cams.join("+"),
                                    format.label(),
                                    snap_dir.display()
                                ));
                            }
                        }
                        MediaCommand::StartVideo { videos_dir, session_tag, format, target } => {
                            if let Some(prev) = active.take() {
                                close_session(prev, false);
                            }
                            let _ = std::fs::create_dir_all(&videos_dir);
                            active = Some(ActiveSession {
                                videos_dir,
                                session_tag,
                                format,
                                target,
                                cam1: None,
                                cam2: None,
                                fell_back_avi: false,
                            });
                        }
                        MediaCommand::PushVideoFrame { cam_idx, frame } => {
                            let Some(ref mut sess) = active else {
                                continue;
                            };
                            if (cam_idx == 0 && !sess.target.include_cam1())
                                || (cam_idx == 1 && !sess.target.include_cam2())
                                || sess.format == VideoFormat::TelemetryOnly
                            {
                                continue;
                            }
                            let Ok(jpeg) = encode_frame_jpeg(&frame, 82) else {
                                continue;
                            };
                            let slot = if cam_idx == 0 { &mut sess.cam1 } else { &mut sess.cam2 };
                            if let Some(ref existing) = slot {
                                if let Some((w, h)) = existing.dimensions() {
                                    if w != frame.width || h != frame.height {
                                        // Resolution changed mid-stream; rotate clip cleanly
                                        if let Some(old) = slot.take() {
                                            let _ = old.finish();
                                        }
                                    }
                                }
                            }
                            if slot.is_none() {
                                let cam_name = if cam_idx == 0 { "cam1" } else { "cam2" };
                                let stem =
                                    sess.videos_dir.join(format!("rec_{}_{cam_name}", sess.session_tag));
                                match ActiveStreamSink::open(&stem, frame.width, frame.height, sess.format) {
                                    Ok((sink, _path, fallback)) => {
                                        if fallback && !sess.fell_back_avi {
                                            sess.fell_back_avi = true;
                                            set_note(
                                                "FFmpeg not found: recording AVI (MJPEG) instead of MP4"
                                                    .to_string(),
                                            );
                                        }
                                        *slot = Some(sink);
                                    }
                                    Err(e) => {
                                        set_note(format!("REC ERR: {e}"));
                                        continue;
                                    }
                                }
                            }
                            if let Some(ref mut sink) = slot {
                                if let Err(e) = sink.write_jpeg(&jpeg) {
                                    set_note(format!("REC WRITE ERR: {e}"));
                                }
                            }
                        }
                        MediaCommand::StopVideo => {
                            if let Some(prev) = active.take() {
                                close_session(prev, true);
                            }
                        }
                        MediaCommand::Shutdown => {
                            if let Some(prev) = active.take() {
                                close_session(prev, false);
                            }
                            break;
                        }
                    }
                }
            })
            .ok();

        Self { tx, status_note, worker }
    }

    pub fn save_snapshot(
        &self,
        snap_dir: PathBuf,
        tag: String,
        format: PhotoFormat,
        cam1: Option<(String, Arc<LiveFrame>)>,
        cam2: Option<(String, Arc<LiveFrame>)>,
        meta: serde_json::Value,
    ) {
        let _ = self.tx.try_send(MediaCommand::SaveSnap { snap_dir, tag, format, cam1, cam2, meta });
    }

    pub fn start_video(
        &self,
        videos_dir: PathBuf,
        session_tag: String,
        format: VideoFormat,
        target: CaptureCamTarget,
    ) {
        let _ = self.tx.try_send(MediaCommand::StartVideo { videos_dir, session_tag, format, target });
    }

    pub fn push_video_frame(&self, cam_idx: u8, frame: Arc<LiveFrame>) {
        let _ = self.tx.try_send(MediaCommand::PushVideoFrame { cam_idx, frame });
    }

    pub fn stop_video(&self) {
        let _ = self.tx.try_send(MediaCommand::StopVideo);
    }

    pub fn take_status_note(&self) -> Option<(String, Instant)> {
        self.status_note.lock().ok().and_then(|mut g| g.take())
    }
}

impl Drop for MediaRecorder {
    fn drop(&mut self) {
        let _ = self.tx.send(MediaCommand::Shutdown);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

#[derive(Clone, Debug, Serialize)]
pub struct BookmarkRecord {
    pub timestamp_ms: u64,
    pub label: String,
    pub agl_ft: f32,
    pub gps_lat: f64,
    pub gps_lon: f64,
    pub esp_temp_c: Option<f32>,
    pub esp_humidity_pct: Option<f32>,
    pub esp_pressure_hpa: Option<f32>,
}

impl BookmarkRecord {
    pub fn from_telemetry(timestamp_ms: u64, label: &str, t: &NormalizedTelemetry) -> Self {
        Self {
            timestamp_ms,
            label: label.to_string(),
            agl_ft: t.agl_ft,
            gps_lat: t.gps_lat,
            gps_lon: t.gps_lon,
            esp_temp_c: t.esp_temp_c,
            esp_humidity_pct: t.esp_humidity_pct,
            esp_pressure_hpa: t.esp_pressure_hpa,
        }
    }
}

pub struct FlightRecorder {
    tx: Producer<BookmarkRecord>,
    stop: Arc<AtomicBool>,
    worker: Option<thread::JoinHandle<()>>,
}

impl FlightRecorder {
    pub fn spawn(output_jsonl: PathBuf) -> Self {
        let (tx, mut rx): (Producer<BookmarkRecord>, Consumer<BookmarkRecord>) = RingBuffer::new(256);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_w = Arc::clone(&stop);
        let worker = thread::Builder::new()
            .name("gcs-flight-recorder".to_string())
            .spawn(move || {
                if let Some(parent) = output_jsonl.parent() {
                    let _ = std::fs::create_dir_all(parent);
                }
                let mut file = OpenOptions::new().create(true).append(true).open(&output_jsonl).ok();
                loop {
                    let mut wrote = false;
                    while let Ok(rec) = rx.pop() {
                        if let Some(ref mut f) = file {
                            if let Ok(line) = serde_json::to_string(&rec) {
                                let _ = writeln!(f, "{line}");
                                wrote = true;
                            }
                        }
                    }
                    if wrote {
                        if let Some(ref mut f) = file {
                            let _ = f.flush();
                        }
                    }
                    if stop_w.load(Ordering::Relaxed) {
                        break;
                    }
                    thread::sleep(std::time::Duration::from_millis(25));
                }
            })
            .ok();
        Self { tx, stop, worker }
    }

    pub fn push_bookmark(&mut self, rec: BookmarkRecord) -> bool {
        self.tx.push(rec).is_ok()
    }
}

impl Drop for FlightRecorder {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
        if let Some(h) = self.worker.take() {
            let _ = h.join();
        }
    }
}

/// Formats one `.srt` telemetry subtitle block (DJI/MP playback compatible).
pub fn format_srt_cue(
    seq: usize,
    sec_start: u64,
    t: &NormalizedTelemetry,
    wind_mps: f32,
    det_count: usize,
) -> String {
    let format_ts = |s: u64| -> String {
        let h = s / 3600;
        let m = (s % 3600) / 60;
        let sec = s % 60;
        format!("{h:02}:{m:02}:{sec:02},000")
    };
    let speed_kmh = (t.vx_mps * t.vx_mps + t.vy_mps * t.vy_mps).sqrt() * 3.6;
    format!(
        "{seq}\n{} --> {}\nAGL {:.1}ft | {:.0}km/h | GPS {:.5},{:.5} | BATT {:.1}V ({}%) | WIND {:.1}m/s | DET {}\n\n",
        format_ts(sec_start),
        format_ts(sec_start + 1),
        t.agl_ft,
        speed_kmh,
        t.gps_lat,
        t.gps_lon,
        t.battery_v,
        t.battery_remaining_pct,
        wind_mps,
        det_count
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn formats_valid_srt_telemetry_cue() {
        let t = NormalizedTelemetry::default();
        let cue = format_srt_cue(1, 65, &t, 4.2, 3);
        assert!(cue.contains("00:01:05,000 --> 00:01:06,000"));
        assert!(cue.contains("WIND 4.2m/s | DET 3"));
    }

    fn make_test_frame(seq: u64, r: u8, g: u8, b: u8) -> Arc<LiveFrame> {
        let w = 32u32;
        let h = 24u32;
        let mut rgba = Vec::with_capacity((w * h * 4) as usize);
        for _ in 0..(w * h) {
            rgba.extend_from_slice(&[r, g, b, 255]);
        }
        Arc::new(LiveFrame { width: w, height: h, rgba, seq })
    }

    #[test]
    fn writes_valid_riff_mjpeg_avi_and_dual_cam_snaps() {
        let tmp = std::env::temp_dir().join(format!("isdc_media_test_{}", utc_timestamp_ms_tag()));
        let snaps_dir = tmp.join("snaps");
        let videos_dir = tmp.join("videos");

        let rec = MediaRecorder::spawn();
        let f1 = make_test_frame(1, 220, 80, 40);
        let f2 = make_test_frame(2, 40, 140, 220);

        rec.save_snapshot(
            snaps_dir.clone(),
            "test_jpg".to_string(),
            PhotoFormat::Jpg,
            Some(("FRONT FPV".to_string(), Arc::clone(&f1))),
            Some(("NADIR CAM".to_string(), Arc::clone(&f2))),
            serde_json::json!({"agl_ft": 12.5}),
        );
        rec.save_snapshot(
            snaps_dir.clone(),
            "test_png".to_string(),
            PhotoFormat::Png,
            Some(("FRONT FPV".to_string(), Arc::clone(&f1))),
            None,
            serde_json::json!({"agl_ft": 14.0}),
        );

        rec.start_video(
            videos_dir.clone(),
            "sess1".to_string(),
            VideoFormat::AviMjpeg,
            CaptureCamTarget::Both,
        );
        for s in 1..=3 {
            rec.push_video_frame(0, make_test_frame(s, 200, 90, 50));
            rec.push_video_frame(1, make_test_frame(s, 50, 120, 210));
        }
        rec.stop_video();
        drop(rec); // Joins worker thread so all writes & AVI headers are flushed

        // Verify JPG + PNG dual-cam snaps decode cleanly
        assert!(snaps_dir.join("snap_test_jpg_cam1.jpg").is_file());
        assert!(snaps_dir.join("snap_test_jpg_cam2.jpg").is_file());
        assert!(snaps_dir.join("snap_test_jpg.json").is_file());
        assert!(snaps_dir.join("snap_test_png_cam1.png").is_file());
        assert!(!snaps_dir.join("snap_test_png_cam2.png").exists());
        let img1 = image::open(snaps_dir.join("snap_test_jpg_cam1.jpg")).unwrap();
        assert_eq!((img1.width(), img1.height()), (32, 24));
        let img_png = image::open(snaps_dir.join("snap_test_png_cam1.png")).unwrap();
        assert_eq!((img_png.width(), img_png.height()), (32, 24));

        // Verify dual-cam AVI MJPEG structure (RIFF..AVI , MJPG, idx1, dwTotalFrames == 3)
        for cam in ["cam1", "cam2"] {
            let avi_bytes = std::fs::read(videos_dir.join(format!("rec_sess1_{cam}.avi"))).unwrap();
            assert_eq!(&avi_bytes[0..4], b"RIFF");
            assert_eq!(&avi_bytes[8..12], b"AVI ");
            assert!(avi_bytes.windows(4).any(|w| w == b"MJPG"));
            assert!(avi_bytes.windows(4).any(|w| w == b"idx1"));
            let total_frames = u32::from_le_bytes(avi_bytes[48..52].try_into().unwrap());
            assert_eq!(total_frames, 3);
        }

        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn logs_2hz_atmo_csv_on_rc_ch7_toggle() {
        let tmp = std::env::temp_dir().join(format!("isdc_atmo_csv_{}", utc_timestamp_ms_tag()));
        let mut logger = AtmoCsvLogger::new();
        let mut rc = [1500u16; 8];
        let sample = AtmoCsvSample {
            flight_mode: "GUIDED".to_string(),
            armed: true,
            gps_lat: 12.8231,
            gps_lon: 77.5102,
            agl_ft: 15.0,
            temp_c: Some(26.5),
            pressure_hpa: Some(912.4),
            humidity_pct: Some(48.2),
            baro1_press_temp: Some((912.1, 33.0)),
            baro2_press_temp: Some((912.4, 26.5)),
            bme_chip_id: Some(0x60),
            kill_state: "ARMED_OK".to_string(),
            lora_rssi_dbm: Some(-88),
        };

        // CH7 <= 1500 -> stays off
        rc[6] = 1050;
        assert_eq!(logger.step(AtmoLogMode::RcCh7, &rc, true, &tmp, &sample), None);
        assert!(!logger.active);
        assert_eq!(logger.rows_written, 0);

        // CH7 > 1500 -> transitions ON (session 1) and writes row starting at log_elapsed_s=0.00
        rc[6] = 1950;
        assert_eq!(logger.step(AtmoLogMode::RcCh7, &rc, true, &tmp, &sample), Some(true));
        assert!(logger.active);
        assert_eq!(logger.session_id, 1);
        assert_eq!(logger.rows_written, 1);

        // Immediate call (<480 ms) throttled at 2 Hz
        assert_eq!(logger.step(AtmoLogMode::RcCh7, &rc, true, &tmp, &sample), None);
        assert_eq!(logger.rows_written, 1);

        // Backdate last_write_at by 520 ms -> logs second 2 Hz row
        logger.last_write_at = Some(Instant::now() - std::time::Duration::from_millis(520));
        logger.step(AtmoLogMode::RcCh7, &rc, true, &tmp, &sample);
        assert_eq!(logger.rows_written, 2);

        // CH7 <= 1500 -> transitions OFF cleanly
        rc[6] = 1100;
        assert_eq!(logger.step(AtmoLogMode::RcCh7, &rc, true, &tmp, &sample), Some(false));
        assert!(!logger.active);

        let csv_path = logger.current_csv_path.clone().unwrap();
        let body = std::fs::read_to_string(&csv_path).unwrap();
        assert!(body
            .contains("ist_time,elapsed_s,flight_mode,armed,agl_m,agl_ft,temp_c,pressure_hpa,humidity_pct"));
        assert!(body.contains(",0.0,GUIDED,ARMED,"));
        assert!(body.contains("26.50,912.40,48.2"));
        assert!(body.contains("BME280_0x60,"));
        assert!(body.contains(",1,1950"));

        logger.reset_file();
        let _ = std::fs::remove_dir_all(&tmp);
    }

    #[test]
    fn logs_2hz_atmo_csv_on_rc_ch9_safe_hysteresis() {
        let tmp = std::env::temp_dir().join(format!("isdc_atmo_ch9_{}", utc_timestamp_ms_tag()));
        let mut logger = AtmoCsvLogger::new();
        let mut rc = [1500u16; 18];
        let sample = AtmoCsvSample {
            flight_mode: "LOITER".to_string(),
            armed: true,
            gps_lat: 21.1614,
            gps_lon: 72.7856,
            agl_ft: 8.0,
            temp_c: Some(27.2),
            pressure_hpa: Some(1015.1),
            humidity_pct: Some(45.5),
            baro1_press_temp: Some((1015.0, 31.0)),
            baro2_press_temp: Some((1015.1, 27.2)),
            bme_chip_id: Some(0x60),
            kill_state: "ARMED_OK".to_string(),
            lora_rssi_dbm: Some(-90),
        };

        // 1500 rest & 1600 bump stay idle
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), None);
        rc[8] = 1600;
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), None);
        assert!(!logger.active);

        // CH9 >= 1700 (does not require max 2000) needs 200 ms hold
        rc[8] = 1800;
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), None);
        logger.ch9_hold_since = Some(Instant::now() - std::time::Duration::from_millis(250));
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), Some(true));
        assert!(logger.active);
        assert_eq!(logger.rows_written, 1);

        // Hysteresis holds through 1650 and pauses below 1625
        rc[8] = 1650;
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), None);
        assert!(logger.active);
        rc[8] = 1500;
        assert_eq!(logger.step(AtmoLogMode::RcCh9, &rc, true, &tmp, &sample), Some(false));
        assert!(!logger.active);

        logger.reset_file();
        let _ = std::fs::remove_dir_all(&tmp);
    }
}

fn resolve_ffmpeg_executable() -> PathBuf {
    #[cfg(windows)]
    {
        if let Ok(local_app) = std::env::var("LOCALAPPDATA") {
            let pkg_root = PathBuf::from(local_app).join("Microsoft").join("WinGet").join("Packages");
            if let Ok(entries) = std::fs::read_dir(&pkg_root) {
                for ent in entries.flatten() {
                    if ent.file_name().to_string_lossy().to_ascii_lowercase().contains("ffmpeg") {
                        if let Ok(sub) = std::fs::read_dir(ent.path()) {
                            for child in sub.flatten() {
                                let bin = child.path().join("bin").join("ffmpeg.exe");
                                if bin.is_file() {
                                    return bin;
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    PathBuf::from("ffmpeg")
}
