//! Layer 3: Dual-Camera HUD Display Helpers, Chunked UDP Frame RX & Background Flight Recorder

pub mod edge_rx;
pub mod postprocess;
pub mod recorder;

use gcs_protocol::DetectionBoxSet;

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
    let best = detections
        .boxes
        .iter()
        .max_by(|a, b| a.confidence.total_cmp(&b.confidence))?;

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
}
