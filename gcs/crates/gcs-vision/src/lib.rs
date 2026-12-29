//! Layer 3: Dual-Camera HUD Display Helpers, Chunked UDP Frame RX & Background Flight Recorder

pub mod edge_rx;
pub mod postprocess;
pub mod recorder;
pub mod vrx_rx;

use gcs_protocol::DetectionBoxSet;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum VideoSourceMode {
    /// USB VRX primary when live, auto-fallback to RPi UDP :5600; uses RPi as Cam2 when both live.
    AutoVrxPrimary,
    /// RPi UDP :5600 primary when live, auto-fallback to USB VRX if UDP offline.
    AutoRpiPrimary,
    /// Force USB VRX feed only.
    UsbVrxOnly,
    /// Force RPi UDP :5600 feed only.
    RpiUdpOnly,
}

impl VideoSourceMode {
    pub fn label(self) -> &'static str {
        match self {
            Self::AutoVrxPrimary => "AUTO (USB VRX -> RPi UDP)",
            Self::AutoRpiPrimary => "AUTO (RPi UDP -> USB VRX)",
            Self::UsbVrxOnly => "USB VRX Only",
            Self::RpiUdpOnly => "RPi UDP Only",
        }
    }

    pub fn next(self) -> Self {
        match self {
            Self::AutoVrxPrimary => Self::AutoRpiPrimary,
            Self::AutoRpiPrimary => Self::UsbVrxOnly,
            Self::UsbVrxOnly => Self::RpiUdpOnly,
            Self::RpiUdpOnly => Self::AutoVrxPrimary,
        }
    }
}

/// Rotate an RGBA LiveFrame by 180 degrees cleanly (reverses 4-byte pixels in sequence).
pub fn rotate_live_frame_180(frame: &LiveFrame) -> LiveFrame {
    let expected = (frame.width as usize).saturating_mul(frame.height as usize).saturating_mul(4);
    if frame.width == 0 || frame.height == 0 || frame.rgba.len() < expected {
        return frame.clone();
    }
    let mut out = Vec::with_capacity(expected);
    for px in frame.rgba[..expected].chunks_exact(4).rev() {
        out.extend_from_slice(px);
    }
    LiveFrame { width: frame.width, height: frame.height, rgba: out, seq: frame.seq }
}

#[derive(Clone, Debug)]
pub struct LiveFrame {
    pub width: u32,
    pub height: u32,
    pub rgba: Vec<u8>,
    pub seq: u64,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum UpscalerMode {
    NativeSharpRcas,
}

#[derive(Clone, Debug)]
pub struct VisionPipelineConfig {
    pub cam1_fpv_zero_queue: bool,
    pub cam2_nadir_tile_2x2: bool,
    pub lab_clahe_enabled: bool,
    pub upscaler: UpscalerMode,
    pub rcas_sharpness: f32,
    pub loupe_zoom: f32,
}

impl Default for VisionPipelineConfig {
    fn default() -> Self {
        Self {
            cam1_fpv_zero_queue: true,
            cam2_nadir_tile_2x2: true,
            lab_clahe_enabled: false,
            upscaler: UpscalerMode::NativeSharpRcas,
            rcas_sharpness: 0.48,
            loupe_zoom: 4.0,
        }
    }
}

/// Extract normalized [u0, v0, u1, v1] ROI for the Target Loupe from real detections.
pub fn compute_loupe_roi(detections: &DetectionBoxSet, zoom: f32) -> Option<[f32; 4]> {
    let best = detections.boxes.iter().max_by(|a, b| a.confidence.total_cmp(&b.confidence))?;

    let cx = 0.5 * (best.bbox_norm[0] + best.bbox_norm[2]);
    let cy = 0.5 * (best.bbox_norm[1] + best.bbox_norm[3]);
    let half = (0.5 / zoom.max(1.5)).clamp(0.05, 0.45);
    let x0 = (cx - half).clamp(0.0, 1.0 - 2.0 * half);
    let y0 = (cy - half).clamp(0.0, 1.0 - 2.0 * half);
    Some([x0, y0, x0 + 2.0 * half, y0 + 2.0 * half])
}

#[cfg(test)]
mod tests {
    use super::*;
    use gcs_protocol::DetectionBox;

    #[test]
    fn loupe_roi_centers_on_highest_confidence_target() {
        let set = DetectionBoxSet {
            frame_id: 1,
            inference_ms: 1.5,
            boxes: vec![DetectionBox {
                id: 1,
                camera_id: 1,
                label: "orange_cone".to_string(),
                confidence: 0.92,
                bbox_norm: [0.46, 0.44, 0.54, 0.56],
            }],
        };
        let roi = compute_loupe_roi(&set, 4.0).unwrap();
        assert!((roi[2] - roi[0] - 0.25).abs() < 1e-4);
        assert!(roi[0] >= 0.0 && roi[2] <= 1.0);
    }

    #[test]
    fn rotate_live_frame_180_flips_corners_exact() {
        let f = LiveFrame {
            width: 2,
            height: 2,
            rgba: vec![
                1, 0, 0, 255, 2, 0, 0, 255,
                3, 0, 0, 255, 4, 0, 0, 255,
            ],
            seq: 9,
        };
        let r = rotate_live_frame_180(&f);
        assert_eq!(
            r.rgba,
            vec![
                4, 0, 0, 255, 3, 0, 0, 255,
                2, 0, 0, 255, 1, 0, 0, 255,
            ]
        );
        assert_eq!(r.seq, 9);
    }
}
