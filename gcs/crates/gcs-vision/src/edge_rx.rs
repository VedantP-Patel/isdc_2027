//! Edge Raspberry Pi / Gazebo Dual-Camera UDP Receiver (:5600 Front, :5601 Downward Nadir)
//! Supports MTU-safe `"ISDC"` chunked JPEG frames, legacy raw JPEG datagrams, and JSON detection boxes.

use crate::LiveFrame;
use gcs_protocol::{DetectionBox, DetectionBoxSet, VideoChunkHeader, VIDEO_CHUNK_HEADER_LEN};
use serde::Deserialize;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex};
use std::time::Instant;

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
        if total == 0 || total > 256 || idx >= total {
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

pub struct EdgeRpiLink {
    pub latest_frame: Arc<Mutex<Option<Arc<LiveFrame>>>>,
    pub latest_boxes: Arc<Mutex<Option<(DetectionBoxSet, Instant)>>>,
    pub last_peer: Arc<Mutex<Option<SocketAddr>>>,
    pub packets_rx: Arc<AtomicU64>,
    pub mode_b_active: bool,
    ctrl_sock: Option<UdpSocket>,
}

impl EdgeRpiLink {
    pub fn spawn(bind_port: u16, cam_id: u8) -> Self {
        let latest_frame = Arc::new(Mutex::new(None));
        let latest_boxes = Arc::new(Mutex::new(None));
        let last_peer = Arc::new(Mutex::new(None));
        let packets_rx = Arc::new(AtomicU64::new(0));

        let b_ref = Arc::clone(&latest_boxes);
        let p_ref = Arc::clone(&last_peer);
        let c_ref = Arc::clone(&packets_rx);

        let sock = UdpSocket::bind(("0.0.0.0", bind_port)).ok();
        let ctrl_sock = sock.as_ref().and_then(|s| s.try_clone().ok());

        if let Some(s) = sock {
            let _ = s.set_nonblocking(true);
            let _ = s.set_broadcast(true);
            // Single-slot latest-JPEG mailbox decouples UDP socket draining from CPU JPEG decode
            let pending_jpeg: Arc<(Mutex<Option<Vec<u8>>>, Condvar)> =
                Arc::new((Mutex::new(None), Condvar::new()));
            let f_dec = Arc::clone(&latest_frame);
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
                            if let Ok(img) = image::load_from_memory(&jpeg_bytes) {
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
                    let seq = 1u64;
                    loop {
                        match s.recv_from(&mut buf) {
                            Ok((len, peer)) => {
                                c_ref.fetch_add(1, Ordering::Relaxed);
                                if let Ok(mut pg) = p_ref.lock() {
                                    *pg = Some(peer);
                                }
                                let pkt = &buf[..len];
                                if pkt.starts_with(b"{") {
                                    if let Ok(payload) =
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
                                        } else if pkt.len() > 16 && pkt[0] == 0xFF && pkt[1] == 0xD8
                                        {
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
            latest_boxes,
            last_peer,
            packets_rx,
            mode_b_active: false,
            ctrl_sock,
        }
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

    pub fn set_rf_mode(&mut self, mode_b: bool) {
        self.mode_b_active = mode_b;
        let cmd = if mode_b {
            b"ISDC_EDGE_MODE_B" as &[u8]
        } else {
            b"ISDC_EDGE_MODE_A" as &[u8]
        };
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
        let h0 = VideoChunkHeader {
            frame_seq: 42,
            chunk_idx: 0,
            total_chunks: 2,
        }
        .encode();
        let h1 = VideoChunkHeader {
            frame_seq: 42,
            chunk_idx: 1,
            total_chunks: 2,
        }
        .encode();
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
        let old = VideoChunkHeader {
            frame_seq: 420,
            chunk_idx: 0,
            total_chunks: 1,
        }
        .encode();
        let mut p_old = old.to_vec();
        p_old.extend_from_slice(b"OLD");
        assert_eq!(asm.ingest(&p_old).unwrap(), b"OLD");

        // Simulated Gazebo / Pi bridge restart sends frame_seq=1 immediately
        let new1 = VideoChunkHeader {
            frame_seq: 1,
            chunk_idx: 0,
            total_chunks: 1,
        }
        .encode();
        let mut p_new = new1.to_vec();
        p_new.extend_from_slice(b"NEW");
        assert_eq!(asm.ingest(&p_new).unwrap(), b"NEW");
    }
}
