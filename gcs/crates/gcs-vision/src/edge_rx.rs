//! Edge Raspberry Pi / Gazebo Dual-Camera UDP Receiver (:5600 Front, :5601 Downward Nadir)
//! Supports MTU-safe `"ISDC"` chunked JPEG frames, legacy raw JPEG datagrams, Annex-K DHT repair,
//! capability advertisement (`cam_caps`), live config (`SET_CAM_CFG`), and JSON detection boxes.

use crate::LiveFrame;
use gcs_protocol::{
    CamModeOption, DetectionBox, DetectionBoxSet, RemoteCamCaps, VideoChunkHeader, VIDEO_CHUNK_HEADER_LEN,
};
use serde::Deserialize;
use std::borrow::Cow;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

/// Standard ISO/IEC 10918-1 Annex K Huffman tables (`0xFFC4`, 420 bytes) for UVC AVI1 MJPG cams.
#[rustfmt::skip]
const ANNEX_K_DHT: [u8; 420] = [
    0xFF, 0xC4, 0x01, 0xA2,
    0x00, 0x00, 0x01, 0x05, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x10, 0x00, 0x02, 0x01, 0x03, 0x03, 0x02, 0x04, 0x03, 0x05, 0x05, 0x04, 0x04, 0x00, 0x00, 0x01,
    0x7D, 0x01, 0x02, 0x03, 0x00, 0x04, 0x11, 0x05, 0x12, 0x21, 0x31, 0x41, 0x06, 0x13, 0x51, 0x61,
    0x07, 0x22, 0x71, 0x14, 0x32, 0x81, 0x91, 0xA1, 0x08, 0x23, 0x42, 0xB1, 0xC1, 0x15, 0x52, 0xD1,
    0xF0, 0x24, 0x33, 0x62, 0x72, 0x82, 0x09, 0x0A, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x25, 0x26, 0x27,
    0x28, 0x29, 0x2A, 0x34, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47, 0x48,
    0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67, 0x68,
    0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x83, 0x84, 0x85, 0x86, 0x87, 0x88,
    0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4, 0xA5, 0xA6,
    0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2, 0xC3, 0xC4,
    0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9, 0xDA, 0xE1,
    0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF1, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7,
    0xF8, 0xF9, 0xFA,
    0x01, 0x00, 0x03, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B,
    0x11, 0x00, 0x02, 0x01, 0x02, 0x04, 0x04, 0x03, 0x04, 0x07, 0x05, 0x04, 0x04, 0x00, 0x01, 0x02,
    0x77, 0x00, 0x01, 0x02, 0x03, 0x11, 0x04, 0x05, 0x21, 0x31, 0x06, 0x12, 0x41, 0x51, 0x07, 0x61,
    0x71, 0x13, 0x22, 0x32, 0x81, 0x08, 0x14, 0x42, 0x91, 0xA1, 0xB1, 0xC1, 0x09, 0x23, 0x33, 0x52,
    0xF0, 0x15, 0x62, 0x72, 0xD1, 0x0A, 0x16, 0x24, 0x34, 0xE1, 0x25, 0xF1, 0x17, 0x18, 0x19, 0x1A,
    0x26, 0x27, 0x28, 0x29, 0x2A, 0x35, 0x36, 0x37, 0x38, 0x39, 0x3A, 0x43, 0x44, 0x45, 0x46, 0x47,
    0x48, 0x49, 0x4A, 0x53, 0x54, 0x55, 0x56, 0x57, 0x58, 0x59, 0x5A, 0x63, 0x64, 0x65, 0x66, 0x67,
    0x68, 0x69, 0x6A, 0x73, 0x74, 0x75, 0x76, 0x77, 0x78, 0x79, 0x7A, 0x82, 0x83, 0x84, 0x85, 0x86,
    0x87, 0x88, 0x89, 0x8A, 0x92, 0x93, 0x94, 0x95, 0x96, 0x97, 0x98, 0x99, 0x9A, 0xA2, 0xA3, 0xA4,
    0xA5, 0xA6, 0xA7, 0xA8, 0xA9, 0xAA, 0xB2, 0xB3, 0xB4, 0xB5, 0xB6, 0xB7, 0xB8, 0xB9, 0xBA, 0xC2,
    0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8, 0xC9, 0xCA, 0xD2, 0xD3, 0xD4, 0xD5, 0xD6, 0xD7, 0xD8, 0xD9,
    0xDA, 0xE2, 0xE3, 0xE4, 0xE5, 0xE6, 0xE7, 0xE8, 0xE9, 0xEA, 0xF2, 0xF3, 0xF4, 0xF5, 0xF6, 0xF7,
    0xF8, 0xF9, 0xFA,
];

/// Inject Annex K Huffman tables when a hardware UVC MJPG frame omits `0xFFC4`.
pub fn ensure_jpeg_dht(raw: &[u8]) -> Cow<'_, [u8]> {
    if raw.len() < 8 || raw[0] != 0xFF || raw[1] != 0xD8 || raw.windows(2).any(|w| w == [0xFF, 0xC4]) {
        return Cow::Borrowed(raw);
    }
    let split = raw.windows(2).position(|w| w == [0xFF, 0xC0] || w == [0xFF, 0xDA]).unwrap_or(2);
    let mut out = Vec::with_capacity(raw.len() + ANNEX_K_DHT.len());
    out.extend_from_slice(&raw[..split]);
    out.extend_from_slice(&ANNEX_K_DHT);
    out.extend_from_slice(&raw[split..]);
    Cow::Owned(out)
}

#[derive(Clone, Debug, Deserialize)]
pub struct EdgeModeBPayload {
    pub silicon: Option<String>,
    pub seq: Option<u64>,
    pub boxes: Vec<EdgeBox>,
}

#[derive(Clone, Debug, Deserialize)]
pub struct EdgeBox {
    pub label: String,
    pub conf: f32,
    pub bbox: [f32; 4],
}

#[derive(Clone, Debug, Deserialize)]
struct CamCapsWire {
    kind: String,
    cam_id: Option<u8>,
    name: Option<String>,
    active: Option<Vec<f32>>,
    modes: Option<Vec<[f32; 3]>>,
}

pub fn parse_cam_caps_json(pkt: &[u8]) -> Option<RemoteCamCaps> {
    let w = serde_json::from_slice::<CamCapsWire>(pkt).ok()?;
    if w.kind != "cam_caps" {
        return None;
    }
    let act = w.active.unwrap_or_default();
    let modes = w
        .modes
        .unwrap_or_default()
        .into_iter()
        .filter(|m| m[0] >= 160.0 && m[1] >= 120.0)
        .map(|m| CamModeOption { width: m[0] as u32, height: m[1] as u32, max_fps: m[2].max(1.0) })
        .collect();
    Some(RemoteCamCaps {
        cam_id: w.cam_id.unwrap_or(0),
        name: w.name.unwrap_or_else(|| "RPi5 Cam".to_string()),
        active_width: act.first().copied().unwrap_or(640.0) as u32,
        active_height: act.get(1).copied().unwrap_or(480.0) as u32,
        active_fps: act.get(2).copied().unwrap_or(15.0),
        active_quality: act.get(3).copied().unwrap_or(55.0).clamp(20.0, 95.0) as u8,
        modes,
    })
}

pub struct ChunkAssembler {
    current_seq: u32,
    total_chunks: usize,
    received_count: usize,
    chunks: Vec<Option<Vec<u8>>>,
    last_rx: Instant,
}

impl Default for ChunkAssembler {
    fn default() -> Self {
        Self {
            current_seq: 0,
            total_chunks: 0,
            received_count: 0,
            chunks: Vec::new(),
            last_rx: Instant::now(),
        }
    }
}

impl ChunkAssembler {
    pub fn ingest(&mut self, pkt: &[u8]) -> Option<Vec<u8>> {
        let hdr = VideoChunkHeader::parse(pkt)?;
        let total = hdr.total_chunks as usize;
        let idx = hdr.chunk_idx as usize;
        if total == 0 || total > 1024 || idx >= total {
            return None;
        }
        let now = Instant::now();
        let stream_idle = now.duration_since(self.last_rx).as_millis() > 750;
        let sender_restarted = hdr.frame_seq <= 3 && self.current_seq > 10;
        if hdr.frame_seq != self.current_seq || self.total_chunks != total || stream_idle {
            let minor_reorder = !stream_idle
                && !sender_restarted
                && hdr.frame_seq < self.current_seq
                && self.current_seq.wrapping_sub(hdr.frame_seq) <= 8;
            if minor_reorder {
                return None; // Drop late chunk from recently completed frame
            }
            self.current_seq = hdr.frame_seq;
            self.total_chunks = total;
            self.received_count = 0;
            self.chunks.clear();
            self.chunks.resize(total, None);
        }
        self.last_rx = now;
        if self.chunks[idx].is_none() {
            self.chunks[idx] = Some(pkt[VIDEO_CHUNK_HEADER_LEN..].to_vec());
            self.received_count += 1;
        }
        if self.received_count == self.total_chunks {
            let mut full = Vec::new();
            for c in &self.chunks {
                full.extend_from_slice(c.as_ref()?);
            }
            self.total_chunks = 0;
            self.received_count = 0;
            return Some(full);
        }
        None
    }
}

fn configure_udp_rx_buf(sock: &UdpSocket, bytes: i32) {
    #[cfg(windows)]
    {
        use std::os::windows::io::AsRawSocket;
        use windows_sys::Win32::Networking::WinSock::{setsockopt, SOL_SOCKET, SO_RCVBUF};
        let raw = sock.as_raw_socket() as usize;
        let val = bytes;
        unsafe {
            setsockopt(
                raw,
                SOL_SOCKET as i32,
                SO_RCVBUF as i32,
                (&val as *const i32).cast::<u8>(),
                std::mem::size_of::<i32>() as i32,
            );
        }
    }
    #[cfg(not(windows))]
    {
        let _ = (sock, bytes);
    }
}

pub struct EdgeRpiLink {
    pub latest_frame: Arc<Mutex<Option<Arc<LiveFrame>>>>,
    pub last_rx_at: Arc<Mutex<Option<Instant>>>,
    pub latest_boxes: Arc<Mutex<Option<(DetectionBoxSet, Instant)>>>,
    pub latest_caps: Arc<Mutex<Option<RemoteCamCaps>>>,
    pub last_peer: Arc<Mutex<Option<SocketAddr>>>,
    pub packets_rx: Arc<AtomicU64>,
    pub mode_b_active: bool,
    cam_id: u8,
    ctrl_sock: Option<UdpSocket>,
}

impl EdgeRpiLink {
    pub fn spawn(bind_port: u16, cam_id: u8) -> Self {
        let latest_frame = Arc::new(Mutex::new(None));
        let last_rx_at = Arc::new(Mutex::new(None));
        let latest_boxes = Arc::new(Mutex::new(None));
        let latest_caps = Arc::new(Mutex::new(None));
        let last_peer = Arc::new(Mutex::new(None));
        let packets_rx = Arc::new(AtomicU64::new(0));

        let b_ref = Arc::clone(&latest_boxes);
        let caps_ref = Arc::clone(&latest_caps);
        let p_ref = Arc::clone(&last_peer);
        let c_ref = Arc::clone(&packets_rx);

        let sock = UdpSocket::bind(("0.0.0.0", bind_port)).ok();
        if let Some(ref s) = sock {
            configure_udp_rx_buf(s, 4 * 1024 * 1024);
            let _ = s.set_nonblocking(true);
            let _ = s.set_broadcast(true);
        }
        let ctrl_sock = sock.as_ref().and_then(|s| s.try_clone().ok());

        if bind_port > 0 {
            let pending_jpeg: Arc<(Mutex<Option<Vec<u8>>>, Condvar)> =
                Arc::new((Mutex::new(None), Condvar::new()));
            let f_dec = Arc::clone(&latest_frame);
            let r_dec = Arc::clone(&last_rx_at);
            let mail_dec = Arc::clone(&pending_jpeg);
            std::thread::Builder::new()
                .name(format!("isdc-edge-dec{cam_id}"))
                .spawn(move || {
                    let mut seq = 1u64;
                    loop {
                        let jpeg_opt = {
                            let (lock, cv) = &*mail_dec;
                            let Ok(mut guard) = lock.lock() else { break };
                            while guard.is_none() {
                                guard = match cv.wait(guard) {
                                    Ok(g) => g,
                                    Err(_) => return,
                                };
                            }
                            guard.take()
                        };
                        if let Some(jpeg_bytes) = jpeg_opt {
                            let repaired = ensure_jpeg_dht(&jpeg_bytes);
                            if let Ok(img) = image::load_from_memory(repaired.as_ref()) {
                                let rgba = img.to_rgba8();
                                let (w, h) = rgba.dimensions();
                                seq += 1;
                                if let Ok(mut fg) = f_dec.lock() {
                                    *fg = Some(Arc::new(LiveFrame {
                                        width: w,
                                        height: h,
                                        rgba: rgba.into_raw(),
                                        seq,
                                    }));
                                }
                                if let Ok(mut rg) = r_dec.lock() {
                                    *rg = Some(Instant::now());
                                }
                            }
                        }
                    }
                })
                .ok();

            let mail_rx = Arc::clone(&pending_jpeg);
            std::thread::Builder::new()
                .name(format!("isdc-edge-cam{cam_id}-{bind_port}"))
                .spawn(move || {
                    let mut buf = vec![0u8; 65536];
                    let mut assembler = ChunkAssembler::default();
                    let mut active_sock = sock;
                    let seq = 1u64;
                    loop {
                        if active_sock.is_none() {
                            if let Ok(s) = UdpSocket::bind(("0.0.0.0", bind_port)) {
                                configure_udp_rx_buf(&s, 4 * 1024 * 1024);
                                let _ = s.set_nonblocking(true);
                                let _ = s.set_broadcast(true);
                                active_sock = Some(s);
                            } else {
                                std::thread::sleep(std::time::Duration::from_millis(1500));
                                continue;
                            }
                        }
                        let Some(ref s) = active_sock else { continue };
                        match s.recv_from(&mut buf) {
                            Ok((len, peer)) => {
                                c_ref.fetch_add(1, Ordering::Relaxed);
                                if let Ok(mut pg) = p_ref.lock() {
                                    *pg = Some(peer);
                                }
                                let pkt = &buf[..len];
                                if pkt.starts_with(b"{") {
                                    if let Some(caps) = parse_cam_caps_json(pkt) {
                                        if let Ok(mut cg) = caps_ref.lock() {
                                            *cg = Some(caps);
                                        }
                                    } else if let Ok(payload) =
                                        serde_json::from_slice::<EdgeModeBPayload>(pkt)
                                    {
                                        let boxes = payload
                                            .boxes
                                            .into_iter()
                                            .enumerate()
                                            .map(|(i, b)| DetectionBox {
                                                id: (i + 1) as u32,
                                                camera_id: cam_id,
                                                label: b.label,
                                                confidence: b.conf.clamp(0.0, 0.99),
                                                bbox_norm: b.bbox,
                                            })
                                            .collect();
                                        if let Ok(mut bg) = b_ref.lock() {
                                            *bg = Some((
                                                DetectionBoxSet {
                                                    frame_id: payload.seq.unwrap_or(seq),
                                                    inference_ms: 0.2,
                                                    boxes,
                                                },
                                                Instant::now(),
                                            ));
                                        }
                                    }
                                } else {
                                    let maybe_jpeg: Option<Vec<u8>> =
                                        if VideoChunkHeader::parse(pkt).is_some() {
                                            assembler.ingest(pkt)
                                        } else if pkt.len() > 16 && pkt[0] == 0xFF && pkt[1] == 0xD8 {
                                            Some(pkt.to_vec())
                                        } else {
                                            None
                                        };
                                    if let Some(jpeg_bytes) = maybe_jpeg {
                                        let (lock, cv) = &*mail_rx;
                                        if let Ok(mut guard) = lock.lock() {
                                            *guard = Some(jpeg_bytes);
                                            cv.notify_one();
                                        }
                                    }
                                }
                            }
                            Err(_) => std::thread::sleep(std::time::Duration::from_millis(2)),
                        }
                    }
                })
                .ok();
        }

        Self {
            latest_frame,
            last_rx_at,
            latest_boxes,
            latest_caps,
            last_peer,
            packets_rx,
            mode_b_active: false,
            cam_id,
            ctrl_sock,
        }
    }

    pub fn fresh_frame(&self, max_age: std::time::Duration) -> Option<Arc<LiveFrame>> {
        let fresh = self
            .last_rx_at
            .lock()
            .ok()
            .and_then(|g| *g)
            .map(|t| t.elapsed() <= max_age)
            .unwrap_or(false);
        if !fresh {
            return None;
        }
        self.latest_frame.lock().ok().and_then(|g| g.clone())
    }

    pub fn send_hello(&self, host_or_broadcast: &str, target_port: u16) {
        let Some(ref s) = self.ctrl_sock else { return };
        let target = format!("{}:{}", host_or_broadcast.trim(), target_port);
        if let Ok(mut addrs) = target.to_socket_addrs() {
            if let Some(addr) = addrs.next() {
                let _ = s.send_to(b"ISDC_HELLO", addr);
            }
        }
    }

    pub fn set_cam_config(&self, width: u32, height: u32, fps: f32, quality: u8) {
        let cmd = format!(
            r#"{{"cmd":"SET_CAM_CFG","cam_id":{},"width":{},"height":{},"fps":{:.1},"quality":{}}}"#,
            self.cam_id,
            width,
            height,
            fps.clamp(1.0, 30.0),
            quality.clamp(20, 95)
        );
        if let (Some(ref s), Ok(peer_guard)) = (&self.ctrl_sock, self.last_peer.lock()) {
            if let Some(peer) = *peer_guard {
                let _ = s.send_to(cmd.as_bytes(), peer);
            }
        }
    }

    pub fn set_rf_mode(&mut self, mode_b: bool) {
        self.mode_b_active = mode_b;
        let cmd = if mode_b { b"ISDC_EDGE_MODE_B" as &[u8] } else { b"ISDC_EDGE_MODE_A" as &[u8] };
        if let (Some(ref s), Ok(peer_guard)) = (&self.ctrl_sock, self.last_peer.lock()) {
            if let Some(peer) = *peer_guard {
                let _ = s.send_to(cmd, peer);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn reassembles_out_of_order_chunks() {
        let mut asm = ChunkAssembler::default();
        let h0 = VideoChunkHeader { frame_seq: 42, chunk_idx: 0, total_chunks: 2 }.encode();
        let h1 = VideoChunkHeader { frame_seq: 42, chunk_idx: 1, total_chunks: 2 }.encode();
        let mut p1 = h1.to_vec();
        p1.extend_from_slice(b"WORLD");
        let mut p0 = h0.to_vec();
        p0.extend_from_slice(b"HELLO");

        assert!(asm.ingest(&p1).is_none());
        let done = asm.ingest(&p0).unwrap();
        assert_eq!(done, b"HELLOWORLD");
    }

    #[test]
    fn recovers_when_sender_restarts_from_seq_1() {
        let mut asm = ChunkAssembler::default();
        let old = VideoChunkHeader { frame_seq: 420, chunk_idx: 0, total_chunks: 1 }.encode();
        let mut p_old = old.to_vec();
        p_old.extend_from_slice(b"OLD");
        assert_eq!(asm.ingest(&p_old).unwrap(), b"OLD");

        // Simulated Gazebo / Pi bridge restart sends frame_seq=1 immediately
        let new1 = VideoChunkHeader { frame_seq: 1, chunk_idx: 0, total_chunks: 1 }.encode();
        let mut p_new = new1.to_vec();
        p_new.extend_from_slice(b"NEW");
        assert_eq!(asm.ingest(&p_new).unwrap(), b"NEW");
    }

    #[test]
    fn injects_annex_k_dht_only_when_missing() {
        let raw_no_dht = [0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x04, 0xFF, 0xC0, 0x11];
        let fixed = ensure_jpeg_dht(&raw_no_dht);
        assert!(fixed.windows(2).any(|w| w == [0xFF, 0xC4]));
        assert_eq!(fixed.len(), raw_no_dht.len() + ANNEX_K_DHT.len());

        let has_dht = [0xFF, 0xD8, 0xFF, 0xC4, 0x00, 0x04, 0xFF, 0xD9];
        assert!(matches!(ensure_jpeg_dht(&has_dht), Cow::Borrowed(_)));
    }

    #[test]
    fn parses_cam_caps_json() {
        let js = br#"{"kind":"cam_caps","cam_id":0,"name":"HZ Cam","active":[640,480,15,55],"modes":[[640,480,30],[1280,720,30]]}"#;
        let caps = parse_cam_caps_json(js).expect("cam_caps parsed");
        assert_eq!(caps.name, "HZ Cam");
        assert_eq!(caps.active_width, 640);
        assert_eq!(caps.modes.len(), 2);
        assert_eq!(caps.modes[1].width, 1280);
    }
}
