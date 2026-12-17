//! Laptop Built-in Webcam Capture (`nokhwa` Windows MediaFoundation, max native FPS/res).

use crate::phone_bridge::LiveFrame;
use nokhwa::pixel_format::RgbAFormat;
use nokhwa::utils::{CameraFormat, CameraIndex, FrameFormat, RequestedFormat, RequestedFormatType};
use nokhwa::Camera;
use std::sync::{Arc, Mutex};
use std::thread;

pub fn spawn_laptop_webcam(index: u32) -> Arc<Mutex<Option<Arc<LiveFrame>>>> {
    let latest = Arc::new(Mutex::new(None));
    let out = Arc::clone(&latest);

    thread::Builder::new()
        .name("gcs-laptop-webcam".to_string())
        .spawn(move || {
            let max_fps_req = RequestedFormat::new::<RgbAFormat>(
                RequestedFormatType::AbsoluteHighestFrameRate,
            );
            let mut cam = Camera::new(CameraIndex::Index(index), max_fps_req).ok();
            let Some(ref mut cam) = cam else { return };
            // Pick highest resolution (720p/1080p) that still supports >=25 FPS, preferring MJPEG
            if let Ok(formats) = cam.compatible_camera_formats() {
                let best: Option<CameraFormat> = formats
                    .into_iter()
                    .filter(|f| f.frame_rate() >= 25)
                    .max_by_key(|f| {
                        let px = (f.width() as u64) * (f.height() as u64);
                        let mjpg_bonus = if f.format() == FrameFormat::MJPEG { 1u64 } else { 0u64 };
                        (px, f.frame_rate() as u64, mjpg_bonus)
                    });
                if let Some(fmt) = best {
                    let _ = cam.set_camera_format(fmt);
                }
            }
            if cam.open_stream().is_err() {
                return;
            }
            let mut seq = 0u64;
            loop {
                if let Ok(frame) = cam.frame() {
                    if let Ok(decoded) = frame.decode_image::<RgbAFormat>() {
                        let (w, h) = decoded.dimensions();
                        seq += 1;
                        let arc_frame = Arc::new(LiveFrame {
                            width: w,
                            height: h,
                            rgba: decoded.into_raw(),
                            seq,
                        });
                        if let Ok(mut guard) = latest.lock() {
                            *guard = Some(arc_frame);
                        }
                    }
                } else {
                    thread::sleep(std::time::Duration::from_millis(4));
                }
            }
        })
        .ok();

    out
}
