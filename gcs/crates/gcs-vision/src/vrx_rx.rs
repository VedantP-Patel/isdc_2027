//! USB 5.8 GHz VRX / UVC Capture Receiver via FFmpeg DirectShow (Windows) with Hot-Plug Auto-Retry.

use crate::edge_rx::ensure_jpeg_dht;
use crate::LiveFrame;
use image::ImageFormat;
use std::io::Read;
use std::process::{Child, Command, Stdio};
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::thread;
use std::time::{Duration, Instant};

#[cfg(windows)]
const CREATE_NO_WINDOW: u32 = 0x0800_0000;

/// Parse video device names from `ffmpeg -list_devices true -f dshow -i dummy` output.
pub fn parse_dshow_video_devices(stderr_text: &str) -> Vec<String> {
    let mut out = Vec::new();
    for line in stderr_text.lines() {
        let trimmed = line.trim();
        if !trimmed.contains("(video)") || trimmed.contains("Alternative name") {
            continue;
        }
        if let Some(start) = trimmed.find('"') {
            if let Some(end_rel) = trimmed[start + 1..].find('"') {
                let name = trimmed[start + 1..start + 1 + end_rel].trim();
                if !name.is_empty() && !out.iter().any(|x| x == name) {
                    out.push(name.to_string());
                }
            }
        }
    }
    out
}

/// Score DirectShow video capture device names so external USB VRX receivers (`USB2.0 PC CAMERA`,
/// `AV TO USB`, `UVC`, `VRX`, `EasyCap`) are chosen over built-in laptop webcams or phone virtual cams.
pub fn select_vrx_dshow_device(devices: &[String]) -> Option<String> {
    let score_of = |name: &str| -> i32 {
        let l = name.to_ascii_lowercase();
        if l.contains("integrated")
            || l.contains("webcam")
            || l.contains("virtual")
            || l.contains("obs")
            || l.contains("snap")
            || l.contains("facetime")
            || l.contains("ir camera")
        {
            return -100;
        }
        let mut s = 10;
        if l.contains("vrx") || l.contains("fpv") || l.contains("skydroid") || l.contains("rotg") {
            s += 90;
        }
        if l.contains("usb2.0 pc camera") || l.contains("usb 2.0 pc camera") {
            s += 80;
        }
        if l.contains("av to usb") || l.contains("easycap") || l.contains("uvc") || l.contains("macrosilicon")
        {
            s += 70;
        }
        if l.contains("usb") || l.contains("capture") || l.contains("video") {
            s += 40;
        }
        s
    };

    devices
        .iter()
        .filter_map(|d| {
            let sc = score_of(d);
            if sc > 0 {
                Some((sc, d))
            } else {
                None
            }
        })
        .max_by_key(|(sc, _)| *sc)
        .map(|(_, d)| d.clone())
}

pub struct UsbVrxLink {
    pub latest_frame: Arc<Mutex<Option<Arc<LiveFrame>>>>,
    pub last_rx_at: Arc<Mutex<Option<Instant>>>,
    pub device_name: Arc<Mutex<Option<String>>>,
    pub frames_rx: Arc<AtomicU64>,
    pub stop: Arc<AtomicBool>,
}

impl UsbVrxLink {
    pub fn spawn() -> Self {
        let latest_frame = Arc::new(Mutex::new(None));
        let last_rx_at = Arc::new(Mutex::new(None));
        let device_name = Arc::new(Mutex::new(None));
        let frames_rx = Arc::new(AtomicU64::new(0));
        let stop = Arc::new(AtomicBool::new(false));

        let lf = Arc::clone(&latest_frame);
        let lr = Arc::clone(&last_rx_at);
        let dn = Arc::clone(&device_name);
        let fc = Arc::clone(&frames_rx);
        let st = Arc::clone(&stop);

        thread::Builder::new()
            .name("gcs-usb-vrx".to_string())
            .spawn(move || vrx_worker_loop(lf, lr, dn, fc, st))
            .ok();

        Self { latest_frame, last_rx_at, device_name, frames_rx, stop }
    }

    pub fn fresh_frame(&self, max_age: Duration) -> Option<Arc<LiveFrame>> {
        let fresh =
            self.last_rx_at.lock().ok().and_then(|g| *g).map(|t| t.elapsed() <= max_age).unwrap_or(false);
        if !fresh {
            return None;
        }
        self.latest_frame.lock().ok().and_then(|g| g.clone())
    }

    pub fn active_device_label(&self) -> Option<String> {
        self.device_name.lock().ok().and_then(|g| g.clone())
    }
}

impl Drop for UsbVrxLink {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

fn dshow_probe_device() -> Option<String> {
    let mut cmd = Command::new("ffmpeg");
    cmd.args(["-hide_banner", "-list_devices", "true", "-f", "dshow", "-i", "dummy"])
        .stdin(Stdio::null())
        .stdout(Stdio::null())
        .stderr(Stdio::piped());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    let out = cmd.output().ok()?;
    let txt = String::from_utf8_lossy(&out.stderr);
    let devs = parse_dshow_video_devices(&txt);
    select_vrx_dshow_device(&devs)
}

fn spawn_dshow_mjpeg(dev_name: &str) -> Option<Child> {
    let mut cmd = Command::new("ffmpeg");
    let spec = format!("video={dev_name}");
    cmd.args([
        "-hide_banner",
        "-loglevel",
        "error",
        "-fflags",
        "nobuffer",
        "-flags",
        "low_delay",
        "-f",
        "dshow",
        "-rtbufsize",
        "32M",
        "-i",
        &spec,
        "-f",
        "image2pipe",
        "-vcodec",
        "mjpeg",
        "-q:v",
        "4",
        "-",
    ])
    .stdin(Stdio::null())
    .stdout(Stdio::piped())
    .stderr(Stdio::null());
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(CREATE_NO_WINDOW);
    }
    cmd.spawn().ok()
}

fn vrx_worker_loop(
    latest_frame: Arc<Mutex<Option<Arc<LiveFrame>>>>,
    last_rx_at: Arc<Mutex<Option<Instant>>>,
    device_name: Arc<Mutex<Option<String>>>,
    frames_rx: Arc<AtomicU64>,
    stop: Arc<AtomicBool>,
) {
    let mut seq = 0u64;
    while !stop.load(Ordering::Relaxed) {
        #[cfg(not(windows))]
        {
            let _ = (&latest_frame, &last_rx_at, &device_name, &frames_rx);
            thread::sleep(Duration::from_secs(3));
            continue;
        }
        #[cfg(windows)]
        {
            let Some(dev) = dshow_probe_device() else {
                if let Ok(mut g) = device_name.lock() {
                    *g = None;
                }
                thread::sleep(Duration::from_secs(2));
                continue;
            };
            if let Ok(mut g) = device_name.lock() {
                *g = Some(dev.clone());
            }
            let Some(mut child) = spawn_dshow_mjpeg(&dev) else {
                thread::sleep(Duration::from_secs(2));
                continue;
            };
            let Some(mut stdout) = child.stdout.take() else {
                let _ = child.kill();
                let _ = child.wait();
                thread::sleep(Duration::from_secs(2));
                continue;
            };

            let mut acc: Vec<u8> = Vec::with_capacity(256 * 1024);
            let mut tmp = [0u8; 32 * 1024];
            let mut empty_reads = 0usize;

            while !stop.load(Ordering::Relaxed) {
                match stdout.read(&mut tmp) {
                    Ok(0) => break,
                    Ok(n) => {
                        empty_reads = 0;
                        acc.extend_from_slice(&tmp[..n]);
                        // Extract complete SOI..EOI JPEG frames (keep latest if multiple queued)
                        let mut newest_jpg: Option<Vec<u8>> = None;
                        loop {
                            let Some(soi) = acc.windows(2).position(|w| w == [0xFF, 0xD8]) else {
                                if acc.len() > 512 * 1024 {
                                    acc.clear();
                                }
                                break;
                            };
                            if soi > 0 {
                                acc.drain(..soi);
                            }
                            let Some(eoi_rel) = acc[2..].windows(2).position(|w| w == [0xFF, 0xD9]) else {
                                break;
                            };
                            let end = 2 + eoi_rel + 2;
                            newest_jpg = Some(acc.drain(..end).collect());
                        }
                        if let Some(jpg) = newest_jpg {
                            let repaired = ensure_jpeg_dht(&jpg);
                            if let Ok(img) =
                                image::load_from_memory_with_format(repaired.as_ref(), ImageFormat::Jpeg)
                            {
                                let rgba_img = img.to_rgba8();
                                let (w, h) = rgba_img.dimensions();
                                seq += 1;
                                frames_rx.fetch_add(1, Ordering::Relaxed);
                                let frame = Arc::new(LiveFrame {
                                    width: w,
                                    height: h,
                                    rgba: rgba_img.into_raw(),
                                    seq,
                                });
                                if let Ok(mut g) = latest_frame.lock() {
                                    *g = Some(frame);
                                }
                                if let Ok(mut g) = last_rx_at.lock() {
                                    *g = Some(Instant::now());
                                }
                            }
                        }
                    }
                    Err(_) => {
                        empty_reads += 1;
                        if empty_reads > 5 {
                            break;
                        }
                        thread::sleep(Duration::from_millis(10));
                    }
                }
            }
            let _ = child.kill();
            let _ = child.wait();
            if !stop.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(900));
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dshow_parser_and_vrx_selector_prefer_usb_vrx_over_integrated_webcam() {
        let sample = r#"
[dshow @ 0001] "Integrated Camera" (video)
[dshow @ 0001]   Alternative name "@device_pnp_\\?\usb#vid_04f2"
[dshow @ 0001] "USB2.0 PC CAMERA" (video)
[dshow @ 0001]   Alternative name "@device_pnp_\\?\usb#vid_18ec&pid_5850"
[dshow @ 0001] "Redmi 13 5G (Windows Virtual Camera)" (video)
[dshow @ 0001] "Microphone (USB2.0 MIC)" (audio)
"#;
        let devs = parse_dshow_video_devices(sample);
        assert_eq!(
            devs,
            vec![
                "Integrated Camera".to_string(),
                "USB2.0 PC CAMERA".to_string(),
                "Redmi 13 5G (Windows Virtual Camera)".to_string()
            ]
        );
        assert_eq!(select_vrx_dshow_device(&devs).as_deref(), Some("USB2.0 PC CAMERA"));
        assert_eq!(select_vrx_dshow_device(&["Integrated Camera".to_string()]), None);
    }
}
