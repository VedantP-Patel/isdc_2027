//! Wait-free `rtrb` ring-buffer background flight recorder (`recorder.rs`).
//! Guarantees zero disk-I/O stalls on the 30-240 Hz render thread.

use gcs_protocol::NormalizedTelemetry;
use rtrb::{Consumer, Producer, RingBuffer};
use serde::Serialize;
use std::fs::OpenOptions;
use std::io::Write;
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::thread;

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
        let (tx, mut rx): (Producer<BookmarkRecord>, Consumer<BookmarkRecord>) =
            RingBuffer::new(256);
        let stop = Arc::new(AtomicBool::new(false));
        let stop_w = Arc::clone(&stop);
        let worker = thread::Builder::new()
            .name("gcs-flight-recorder".to_string())
            .spawn(move || {
                if let Some(parent) = output_jsonl.parent() {
                    let _ = std::fs::create_dir_all(parent);
                }
                let mut file = OpenOptions::new()
                    .create(true)
                    .append(true)
                    .open(&output_jsonl)
                    .ok();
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
}
