//! Layer 5 (Safety Interlock & Multi-Band Sub-GHz Bridge): `gcs-lora-bridge`
//!
//! - Auto-discovers multiple active LoRa USB dongles across adapters (ESP32-S3 0x303A, CP210x, CH340,
//!   FTDI, PL2303, CDC) and bauds (`115200`, `9600`, `57600`, `38400`, `19200`, `230400`, `460800`, `921600`).
//! - Parses multiple LoRa serial dialects:
//!   1. ISDC ESP32-SX1262 Kill TX JSON (`esp32-kill-tx`)
//!   2. ISDC ESP32-SX1262 RF Frequency Scanner JSON (`esp32-rf-scanner`)
//!   3. Reyax RYLR896/RYLR998 AT responses (`+RCV=...`, `+BAND=...`)
//!   4. Seeed Wio-E5 / LoRa-E5 (`+TEST: RXLRPKT`, `+MSG:`)
//!   5. Generic UART key-value / kill token lines (`FREQ=`, `RSSI=`, `SNR=`, `KILL` / `ESTOP` / `ARMED_OK`)
//! - Keeps persistent serial handles (avoiding DTR/RTS ESP32 resets) and backs off immediately if
//!   MAVLink (`0xFD` / `0xFE`) traffic appears on a port.

use gcs_protocol::{
    KillSwitchState, LoraDeviceSummary, LoraInterlockFrame, LoraModuleType, RfEmitterHit,
};
use serde::Deserialize;
use std::collections::HashMap;
use std::io::{ErrorKind, Read, Write};
use std::time::{Duration, Instant};

#[cfg(not(target_os = "android"))]
type LoraPortStream = Box<dyn serialport::SerialPort>;
#[cfg(target_os = "android")]
type LoraPortStream = std::net::TcpStream;

#[derive(Debug, Deserialize)]
struct EspJsonLine {
    #[serde(rename = "type", default)]
    kind: String,
    #[serde(default)]
    lora_rssi: Option<i16>,
    #[serde(default)]
    rssi: Option<i16>,
    #[serde(default)]
    lora_snr: Option<f32>,
    #[serde(default)]
    snr: Option<f32>,
    #[serde(default)]
    freq_mhz: Option<f32>,
    #[serde(default)]
    kill_switch_state: String,
    #[serde(default)]
    sf: u8,
    #[serde(default)]
    bw_khz: u16,
    #[serde(default)]
    pkt_len: u16,
    #[serde(default)]
    proto: String,
}

#[derive(Clone, Debug, PartialEq)]
pub enum ParsedLoraLine {
    Interlock {
        frame: LoraInterlockFrame,
        module_type: LoraModuleType,
    },
    RfHit(RfEmitterHit),
    BandInfo {
        freq_mhz: f32,
        module_type: LoraModuleType,
    },
}

/// Classify sub-GHz or 2.4 GHz ISM frequency (MHz) and India WPC compliance (433 / IN865 / 2.4 GHz).
pub fn classify_band(freq_mhz: f32) -> (&'static str, bool) {
    if (865.0..=868.0).contains(&freq_mhz) {
        ("IN865 (865-868 MHz)", true)
    } else if (433.05..=434.79).contains(&freq_mhz) {
        ("ISM 433 MHz", true)
    } else if (2400.0..=2484.0).contains(&freq_mhz) {
        ("2.4GHz ISM", true)
    } else if (868.0..=870.0).contains(&freq_mhz) {
        ("EU868 (Unlicensed EU)", false)
    } else if (902.0..=928.0).contains(&freq_mhz) {
        ("US915 (PROHIBITED IN)", false)
    } else if (470.0..=510.0).contains(&freq_mhz) {
        ("CN470 MHz", false)
    } else if freq_mhz > 100.0 {
        ("Sub-GHz Other", false)
    } else {
        ("Unknown Band", false)
    }
}

/// Validate India WPC unlicensed LoRa/ISM band compliance (blocks prohibited 915 MHz).
pub fn is_india_wpc_compliant(freq_mhz: f32) -> bool {
    (865.0..=868.0).contains(&freq_mhz)
        || (433.05..=434.79).contains(&freq_mhz)
        || (2400.0..=2484.0).contains(&freq_mhz)
}

pub fn parse_esp_line(line: &str, local_node_id: u64) -> Option<LoraInterlockFrame> {
    match parse_lora_line(line, local_node_id) {
        Some(ParsedLoraLine::Interlock { frame, .. }) => Some(frame),
        _ => None,
    }
}

fn parse_freq_mhz_token(val: &str) -> Option<f32> {
    let f = val
        .trim_end_matches(|c: char| !c.is_ascii_digit() && c != '.')
        .parse::<f32>()
        .ok()?;
    if f > 1_000_000.0 {
        Some(f / 1_000_000.0)
    } else if f > 100.0 && f < 1_000.0 {
        Some(f)
    } else {
        None
    }
}

fn map_kill_token(s: &str, compliant: bool) -> KillSwitchState {
    let u = s.trim().to_ascii_uppercase();
    if u.contains("TRIGGERED") || u.contains("KILL") || u.contains("ESTOP") || u.contains("E-STOP")
    {
        KillSwitchState::Triggered
    } else if (u.contains("ARMED_OK") || u.contains("ARMED")) && compliant {
        KillSwitchState::ArmedOk
    } else {
        KillSwitchState::Unknown
    }
}

/// Multi-dialect LoRa serial line parser (ISDC JSON, RF Scanner, Reyax AT, Wio-E5, generic key-value).
pub fn parse_lora_line(line: &str, local_node_id: u64) -> Option<ParsedLoraLine> {
    let trimmed = line.trim();
    if trimmed.is_empty() {
        return None;
    }

    // 1. JSON (ISDC Kill TX or ISDC RF Scanner)
    if trimmed.starts_with('{') {
        let parsed: EspJsonLine = serde_json::from_str(trimmed).ok()?;
        let freq_mhz = parsed.freq_mhz.unwrap_or(865.2);
        let (band_label, compliant) = classify_band(freq_mhz);
        let rssi_dbm = parsed.lora_rssi.or(parsed.rssi).unwrap_or(-120);
        let snr_db = parsed.lora_snr.or(parsed.snr).unwrap_or(-20.0);

        if parsed.kind.eq_ignore_ascii_case("rf_hit") {
            let emitter = if parsed.proto.is_empty() {
                "LORA_ACTIVE".to_string()
            } else {
                parsed.proto
            };
            return Some(ParsedLoraLine::RfHit(RfEmitterHit {
                freq_mhz,
                band_label: band_label.to_string(),
                rssi_dbm,
                snr_db,
                sf: parsed.sf,
                bw_khz: parsed.bw_khz,
                pkt_len: parsed.pkt_len,
                emitter_class: emitter,
                wpc_compliant: compliant,
                last_seen_ms: 0,
            }));
        }

        if !parsed.kill_switch_state.is_empty() {
            let state = map_kill_token(&parsed.kill_switch_state, compliant);
            return Some(ParsedLoraLine::Interlock {
                frame: LoraInterlockFrame {
                    state,
                    rssi_dbm,
                    snr_db,
                    freq_mhz,
                    link_healthy: compliant && state == KillSwitchState::ArmedOk,
                    source_node_id: local_node_id,
                },
                module_type: LoraModuleType::IsdcEsp32Kill,
            });
        }
    }

    // 2. Reyax RYLR896 / RYLR998 AT protocol
    if let Some(rest) = trimmed.strip_prefix("+RCV=") {
        let parts: Vec<&str> = rest.split(',').collect();
        if parts.len() >= 5 {
            let payload = parts[2];
            let rssi_dbm = parts[3].trim().parse::<i16>().unwrap_or(-100);
            let snr_db = parts[4].trim().parse::<f32>().unwrap_or(0.0);
            let freq_mhz = 865.2;
            let state = map_kill_token(payload, true);
            return Some(ParsedLoraLine::Interlock {
                frame: LoraInterlockFrame {
                    state,
                    rssi_dbm,
                    snr_db,
                    freq_mhz,
                    link_healthy: state == KillSwitchState::ArmedOk,
                    source_node_id: local_node_id,
                },
                module_type: LoraModuleType::ReyaxAt,
            });
        }
    }
    if let Some(rest) = trimmed.strip_prefix("+BAND=") {
        if let Some(freq_mhz) = parse_freq_mhz_token(rest) {
            return Some(ParsedLoraLine::BandInfo {
                freq_mhz,
                module_type: LoraModuleType::ReyaxAt,
            });
        }
    }

    // 3. Seeed Wio-E5 / LoRa-E5 (+TEST: RXLRPKT or +MSG: ... RSSI: -64, SNR: 8)
    let upper = trimmed.to_ascii_uppercase();
    if upper.starts_with("+TEST:") || upper.starts_with("+MSG:") {
        let rssi_dbm = extract_labeled_num(&upper, "RSSI")
            .map(|v| v as i16)
            .unwrap_or(-95);
        let snr_db = extract_labeled_num(&upper, "SNR").unwrap_or(0.0);
        let freq_mhz = extract_labeled_num(&upper, "FREQ").unwrap_or(865.2);
        let state = map_kill_token(&upper, is_india_wpc_compliant(freq_mhz));
        return Some(ParsedLoraLine::Interlock {
            frame: LoraInterlockFrame {
                state,
                rssi_dbm,
                snr_db,
                freq_mhz,
                link_healthy: is_india_wpc_compliant(freq_mhz) && state == KillSwitchState::ArmedOk,
                source_node_id: local_node_id,
            },
            module_type: LoraModuleType::SeeedWioE5,
        });
    }

    // 4. Generic UART LoRa key-value (`FREQ=865.2 RSSI=-64 SNR=8.5 ARMED_OK` or `KILL`)
    let has_rf_kw = upper.contains("RSSI") || upper.contains("SNR") || upper.contains("FREQ");
    let has_kill_kw = upper.contains("KILL_SWITCH")
        || upper.contains("ARMED_OK")
        || upper.contains("TRIGGERED")
        || upper.contains("ESTOP");
    if has_rf_kw || has_kill_kw {
        let freq_mhz = extract_labeled_num(&upper, "FREQ").unwrap_or(865.2);
        let compliant = is_india_wpc_compliant(freq_mhz);
        let rssi_dbm = extract_labeled_num(&upper, "RSSI")
            .map(|v| v as i16)
            .unwrap_or(-95);
        let snr_db = extract_labeled_num(&upper, "SNR").unwrap_or(0.0);
        let state = map_kill_token(&upper, compliant);
        return Some(ParsedLoraLine::Interlock {
            frame: LoraInterlockFrame {
                state,
                rssi_dbm,
                snr_db,
                freq_mhz,
                link_healthy: compliant && state == KillSwitchState::ArmedOk,
                source_node_id: local_node_id,
            },
            module_type: LoraModuleType::GenericLoRa,
        });
    }

    None
}

fn extract_labeled_num(upper: &str, key: &str) -> Option<f32> {
    let idx = upper.find(key)?;
    let rest =
        upper[idx + key.len()..].trim_start_matches(|c: char| c == ':' || c == '=' || c == ' ');
    let token: String = rest
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '-' || *c == '.')
        .collect();
    if token.is_empty() || token == "-" || token == "." {
        return None;
    }
    let val = token.parse::<f32>().ok()?;
    if key == "FREQ" && val > 1_000_000.0 {
        Some(val / 1_000_000.0)
    } else {
        Some(val)
    }
}

pub fn is_port_excluded(port_name: &str, excluded_ports: &[String]) -> bool {
    excluded_ports
        .iter()
        .any(|ex| ex.eq_ignore_ascii_case(port_name))
}

/// Ordered candidate baud rates prioritized by USB bridge VID.
pub fn lora_bauds_for_usb(vid: Option<u16>) -> Vec<u32> {
    match vid {
        // Espressif ESP32-S3/C3 native USB-CDC
        Some(0x303A) => vec![115_200, 921_600, 57_600],
        // CH340 / CP210x / FTDI / PL2303 / Reyax / Ebyte UART bridges
        Some(0x10C4) | Some(0x1A86) | Some(0x0403) | Some(0x067B) => {
            vec![
                115_200, 9_600, 57_600, 38_400, 19_200, 230_400, 460_800, 921_600,
            ]
        }
        _ => vec![115_200, 9_600, 57_600, 38_400],
    }
}

fn contains_mavlink_framing(buf: &[u8]) -> bool {
    buf.windows(2)
        .any(|w| w[0] == 0xFD || (w[0] == 0xFE && w[1] > 0))
        && buf.iter().filter(|&&b| b == 0xFD || b == 0xFE).count() >= 2
        && !buf
            .iter()
            .all(|&b| b.is_ascii() || b == b'\r' || b == b'\n')
}

struct ActiveLoraPort {
    port_name: String,
    adapter_label: String,
    vid: Option<u16>,
    pid: Option<u16>,
    baud: u32,
    serial: LoraPortStream,
    rx_buf: Vec<u8>,
    claimed: bool,
    module_type: LoraModuleType,
    freq_mhz: f32,
    rssi_dbm: i16,
    snr_db: f32,
    state: KillSwitchState,
    rx_frames: u64,
    tx_frames: u64,
    opened_at: Instant,
    last_rx_at: Option<Instant>,
    at_probed: bool,
}

impl ActiveLoraPort {
    fn to_summary(&self) -> LoraDeviceSummary {
        let (band_label, wpc_compliant) = classify_band(self.freq_mhz);
        LoraDeviceSummary {
            port_name: self.port_name.clone(),
            adapter_label: self.adapter_label.clone(),
            vid: self.vid,
            pid: self.pid,
            baud: self.baud,
            module_type: self.module_type,
            freq_mhz: self.freq_mhz,
            band_label: band_label.to_string(),
            wpc_compliant,
            rssi_dbm: self.rssi_dbm,
            snr_db: self.snr_db,
            state: self.state,
            rx_frames: self.rx_frames,
            tx_frames: self.tx_frames,
            connected: self.claimed,
            last_rx_age_ms: self
                .last_rx_at
                .map(|t| t.elapsed().as_millis() as u64)
                .unwrap_or(0),
        }
    }
}

/// Persistent non-blocking multi-adapter / multi-band LoRa USB manager.
pub struct LoraManager {
    local_node_id: u64,
    ports: HashMap<String, ActiveLoraPort>,
    mavlink_rejected: HashMap<String, Instant>,
    rf_hits: Vec<(RfEmitterHit, Instant)>,
    probe_queue: Vec<(String, String, Option<u16>, Option<u16>, u32)>,
    probe_idx: usize,
    last_scan: Instant,
    start_time: Instant,
}

impl LoraManager {
    pub fn new(local_node_id: u64) -> Self {
        Self {
            local_node_id,
            ports: HashMap::new(),
            mavlink_rejected: HashMap::new(),
            rf_hits: Vec::new(),
            probe_queue: Vec::new(),
            probe_idx: 0,
            last_scan: Instant::now() - Duration::from_secs(10),
            start_time: Instant::now(),
        }
    }

    pub fn force_rescan(&mut self) {
        self.mavlink_rejected.clear();
        self.probe_queue.clear();
        self.probe_idx = 0;
        self.last_scan = Instant::now() - Duration::from_secs(10);
    }

    pub fn claimed_ports(&self) -> Vec<String> {
        self.ports.values().map(|p| p.port_name.clone()).collect()
    }

    pub fn devices(&self) -> Vec<LoraDeviceSummary> {
        let mut out: Vec<LoraDeviceSummary> = self
            .ports
            .values()
            .filter(|p| p.claimed)
            .map(ActiveLoraPort::to_summary)
            .collect();
        out.sort_by(|a, b| a.port_name.cmp(&b.port_name));
        out
    }

    pub fn rf_hits(&self) -> Vec<RfEmitterHit> {
        self.rf_hits.iter().map(|(h, _)| h.clone()).collect()
    }

    /// Aggregates primary interlock status across ALL connected LoRa dongles (any `Triggered` wins).
    pub fn primary_interlock(&self) -> (LoraInterlockFrame, bool) {
        let active: Vec<&ActiveLoraPort> = self.ports.values().filter(|p| p.claimed).collect();
        if active.is_empty() {
            return (LoraInterlockFrame::default(), false);
        }
        let fresh_window = Duration::from_secs(5);
        let mut best: Option<&ActiveLoraPort> = None;
        for p in &active {
            let fresh = p
                .last_rx_at
                .map(|t| t.elapsed() < fresh_window)
                .unwrap_or(false);
            if p.state == KillSwitchState::Triggered && fresh {
                best = Some(*p);
                break;
            }
            if best.is_none() || (p.state == KillSwitchState::ArmedOk && fresh) {
                best = Some(*p);
            }
        }
        let dev = best.unwrap_or(active[0]);
        let fresh = dev
            .last_rx_at
            .map(|t| t.elapsed() < fresh_window)
            .unwrap_or(false);
        let compliant = is_india_wpc_compliant(dev.freq_mhz);
        // If an armed LoRa dongle loses RF/USB updates (>5s) after claiming, escalate cleanly
        let state = if !fresh && dev.state == KillSwitchState::ArmedOk {
            KillSwitchState::Unknown
        } else {
            dev.state
        };
        (
            LoraInterlockFrame {
                state,
                rssi_dbm: dev.rssi_dbm,
                snr_db: dev.snr_db,
                freq_mhz: dev.freq_mhz,
                link_healthy: fresh && compliant && state == KillSwitchState::ArmedOk,
                source_node_id: self.local_node_id,
            },
            true,
        )
    }

    /// Send a newline-terminated command (`{"cmd":"PING"}\n`, `AT+BAND?\r\n`, etc.) to one or all claimed LoRa ports.
    pub fn send_command(&mut self, target_port: Option<&str>, cmd: &str) -> Result<usize, String> {
        let line = if cmd.ends_with('\n') {
            cmd.to_string()
        } else if cmd.starts_with("AT") {
            format!("{}\r\n", cmd)
        } else {
            format!("{}\n", cmd)
        };
        let mut sent = 0usize;
        for p in self.ports.values_mut() {
            if !p.claimed {
                continue;
            }
            if let Some(tp) = target_port {
                if !p.port_name.eq_ignore_ascii_case(tp) {
                    continue;
                }
            }
            if p.serial.write_all(line.as_bytes()).is_ok() {
                let _ = p.serial.flush();
                p.tx_frames += 1;
                sent += 1;
            }
        }
        if sent == 0 {
            Err("No claimed LoRa USB port available for TX".to_string())
        } else {
            Ok(sent)
        }
    }

    /// Non-blocking poll tick (~10-20 Hz): drains active LoRa ports & advances background USB probe queue.
    pub fn poll(&mut self, excluded_mavlink_ports: &[String]) {
        // 1. Drop any port that MAVLink explicitly owns, lost I/O, or timed out un-claimed
        let mut to_remove: Vec<String> = Vec::new();
        let mut mark_mavlink: Vec<String> = Vec::new();
        let mut new_hits: Vec<RfEmitterHit> = Vec::new();
        let now_ms = self.start_time.elapsed().as_millis() as u64;

        for (key, dev) in &mut self.ports {
            if is_port_excluded(&dev.port_name, excluded_mavlink_ports) {
                to_remove.push(key.clone());
                continue;
            }

            let mut tmp = [0u8; 512];
            let mut io_dead = false;
            loop {
                match dev.serial.read(&mut tmp) {
                    Ok(0) => break,
                    Ok(n) => dev.rx_buf.extend_from_slice(&tmp[..n]),
                    Err(e) if matches!(e.kind(), ErrorKind::WouldBlock | ErrorKind::TimedOut) => {
                        break
                    }
                    Err(_) => {
                        io_dead = true;
                        break;
                    }
                }
                if dev.rx_buf.len() > 8192 {
                    let excess = dev.rx_buf.len() - 4096;
                    dev.rx_buf.drain(..excess);
                }
            }
            if io_dead {
                to_remove.push(key.clone());
                continue;
            }

            // Back off immediately if MAVLink binary telemetry appears on this port
            if !dev.claimed && contains_mavlink_framing(&dev.rx_buf) {
                mark_mavlink.push(key.clone());
                to_remove.push(key.clone());
                continue;
            }

            // If silent during probe after 120ms, issue a single safe AT band query (wakes Reyax/Wio-E5)
            if !dev.claimed
                && !dev.at_probed
                && dev.rx_buf.is_empty()
                && dev.opened_at.elapsed() >= Duration::from_millis(120)
            {
                dev.at_probed = true;
                let _ = dev.serial.write_all(b"AT+BAND?\r\n");
                let _ = dev.serial.flush();
            }

            // Extract newline-delimited frames cleanly (tolerates partial first fragment on connect!)
            while let Some(pos) = dev.rx_buf.iter().position(|&b| b == b'\n') {
                let raw_line: Vec<u8> = dev.rx_buf.drain(..=pos).collect();
                let s = String::from_utf8_lossy(&raw_line);
                if let Some(parsed) = parse_lora_line(&s, self.local_node_id) {
                    dev.claimed = true;
                    dev.last_rx_at = Some(Instant::now());
                    dev.rx_frames += 1;
                    match parsed {
                        ParsedLoraLine::Interlock { frame, module_type } => {
                            dev.module_type = module_type;
                            dev.freq_mhz = frame.freq_mhz;
                            dev.rssi_dbm = frame.rssi_dbm;
                            dev.snr_db = frame.snr_db;
                            dev.state = frame.state;
                        }
                        ParsedLoraLine::RfHit(mut hit) => {
                            dev.module_type = LoraModuleType::IsdcEsp32Scanner;
                            dev.freq_mhz = hit.freq_mhz;
                            dev.rssi_dbm = hit.rssi_dbm;
                            dev.snr_db = hit.snr_db;
                            hit.last_seen_ms = now_ms;
                            new_hits.push(hit);
                        }
                        ParsedLoraLine::BandInfo {
                            freq_mhz,
                            module_type,
                        } => {
                            dev.module_type = module_type;
                            dev.freq_mhz = freq_mhz;
                        }
                    }
                }
            }

            if !dev.claimed && dev.opened_at.elapsed() > Duration::from_millis(320) {
                to_remove.push(key.clone());
            } else if dev.claimed
                && dev
                    .last_rx_at
                    .map(|t| t.elapsed() > Duration::from_secs(12))
                    .unwrap_or(false)
            {
                // Keep claimed scanner/AT idle longer, only drop truly unplugged/dead ports
                if dev.module_type == LoraModuleType::GenericLoRa
                    || dev.module_type == LoraModuleType::IsdcEsp32Kill
                {
                    to_remove.push(key.clone());
                }
            }
        }

        for k in mark_mavlink {
            self.mavlink_rejected.insert(k, Instant::now());
        }
        for k in to_remove {
            self.ports.remove(&k);
        }

        // Update deduplicated RF hit list & prune >15s old hits
        for hit in new_hits {
            if let Some(existing) = self.rf_hits.iter_mut().find(|(h, _)| {
                (h.freq_mhz - hit.freq_mhz).abs() < 0.08 && h.emitter_class == hit.emitter_class
            }) {
                *existing = (hit, Instant::now());
            } else {
                self.rf_hits.push((hit, Instant::now()));
            }
        }
        self.rf_hits
            .retain(|(_, ts)| ts.elapsed() < Duration::from_secs(15));
        self.rf_hits.sort_by(|a, b| b.0.rssi_dbm.cmp(&a.0.rssi_dbm));

        // 2. Periodically refresh candidate ports if not already open
        if self.last_scan.elapsed() >= Duration::from_secs(3) {
            self.last_scan = Instant::now();
            self.rebuild_probe_queue(excluded_mavlink_ports);
        }

        // 3. Open one probe candidate at a time if fewer than 1 un-claimed probe active
        self.advance_probe_queue(excluded_mavlink_ports);
    }

    #[cfg(not(target_os = "android"))]
    fn advance_probe_queue(&mut self, excluded_mavlink_ports: &[String]) {
        let probing_now = self.ports.values().any(|p| !p.claimed);
        if !probing_now {
            while self.probe_idx < self.probe_queue.len() {
                let (port_name, adapter_label, vid, pid, baud) =
                    self.probe_queue[self.probe_idx].clone();
                self.probe_idx += 1;
                if self.ports.contains_key(&port_name)
                    || is_port_excluded(&port_name, excluded_mavlink_ports)
                {
                    continue;
                }
                if let Some(rejected_at) = self.mavlink_rejected.get(&port_name) {
                    if rejected_at.elapsed() < Duration::from_secs(20) {
                        continue;
                    }
                }
                if let Ok(serial) = serialport::new(&port_name, baud)
                    .timeout(Duration::from_millis(5))
                    .open()
                {
                    self.ports.insert(
                        port_name.clone(),
                        ActiveLoraPort {
                            port_name,
                            adapter_label,
                            vid,
                            pid,
                            baud,
                            serial,
                            rx_buf: Vec::with_capacity(512),
                            claimed: false,
                            module_type: LoraModuleType::Unknown,
                            freq_mhz: 865.2,
                            rssi_dbm: -127,
                            snr_db: -20.0,
                            state: KillSwitchState::Unknown,
                            rx_frames: 0,
                            tx_frames: 0,
                            opened_at: Instant::now(),
                            last_rx_at: None,
                            at_probed: false,
                        },
                    );
                    break;
                }
            }
        }
    }

    #[cfg(target_os = "android")]
    fn advance_probe_queue(&mut self, _excluded_mavlink_ports: &[String]) {
        if self.ports.contains_key("USB-OTG:14556") {
            return;
        }
        let addr: std::net::SocketAddr = match "127.0.0.1:14556".parse() {
            Ok(a) => a,
            Err(_) => return,
        };
        if let Ok(stream) = std::net::TcpStream::connect_timeout(&addr, Duration::from_millis(15)) {
            let _ = stream.set_nonblocking(true);
            let _ = stream.set_nodelay(true);
            self.ports.insert(
                "USB-OTG:14556".to_string(),
                ActiveLoraPort {
                    port_name: "USB-OTG:14556".to_string(),
                    adapter_label: "Android USB-OTG LoRa Bridge".to_string(),
                    vid: Some(0x303A),
                    pid: None,
                    baud: 115_200,
                    serial: stream,
                    rx_buf: Vec::with_capacity(512),
                    claimed: true,
                    module_type: LoraModuleType::GenericLoRa,
                    freq_mhz: 865.2,
                    rssi_dbm: -127,
                    snr_db: -20.0,
                    state: KillSwitchState::Unknown,
                    rx_frames: 0,
                    tx_frames: 0,
                    opened_at: Instant::now(),
                    last_rx_at: Some(Instant::now()),
                    at_probed: false,
                },
            );
        }
    }

    #[cfg(not(target_os = "android"))]
    fn rebuild_probe_queue(&mut self, excluded_mavlink_ports: &[String]) {
        let Ok(ports) = serialport::available_ports() else {
            return;
        };
        let mut q = Vec::new();
        for p in ports {
            if self.ports.contains_key(&p.port_name)
                || is_port_excluded(&p.port_name, excluded_mavlink_ports)
            {
                continue;
            }
            let low = p.port_name.to_ascii_lowercase();
            if !low.contains("com") && !low.contains("ttyusb") && !low.contains("ttyacm") {
                continue;
            }
            let (vid, pid, label) = match &p.port_type {
                serialport::SerialPortType::UsbPort(u) => {
                    let prod = u.product.clone().unwrap_or_default();
                    let mfg = u.manufacturer.clone().unwrap_or_default();
                    let txt = format!("{} {}", mfg.trim(), prod.trim()).trim().to_string();
                    let lbl = if txt.is_empty() {
                        format!("USB {:04X}:{:04X}", u.vid, u.pid)
                    } else {
                        txt
                    };
                    (Some(u.vid), Some(u.pid), lbl)
                }
                _ => (None, None, "Serial Port".to_string()),
            };
            // Skip known Pixhawk native USB-C bootloader/FC VIDs immediately
            if matches!(
                vid,
                Some(0x2DAE) | Some(0x1209) | Some(0x26AC) | Some(0x3162)
            ) {
                continue;
            }
            for baud in lora_bauds_for_usb(vid) {
                q.push((p.port_name.clone(), label.clone(), vid, pid, baud));
            }
        }
        self.probe_queue = q;
        self.probe_idx = 0;
    }

    #[cfg(target_os = "android")]
    fn rebuild_probe_queue(&mut self, _excluded_mavlink_ports: &[String]) {}
}

/// Legacy compatibility helper: single-shot probe preserving existing callers/tests.
#[cfg(not(target_os = "android"))]
pub fn probe_and_read_with_cache(
    local_node_id: u64,
    excluded_ports: &[String],
    cached_port: &mut Option<String>,
) -> Option<LoraInterlockFrame> {
    if let Some(ref prev) = cached_port.clone() {
        if !is_port_excluded(prev, excluded_ports) {
            if let Ok(port) = serialport::new(prev, 115_200)
                .timeout(Duration::from_millis(80))
                .open()
            {
                let mut reader = std::io::BufReader::new(port);
                let mut line = String::new();
                if std::io::BufRead::read_line(&mut reader, &mut line).is_ok() {
                    if let Some(f) = parse_esp_line(&line, local_node_id) {
                        return Some(f);
                    }
                }
            }
        }
        *cached_port = None;
    }
    let ports = serialport::available_ports().ok()?;
    for p in ports {
        if is_port_excluded(&p.port_name, excluded_ports) {
            continue;
        }
        let name_lower = p.port_name.to_lowercase();
        if !name_lower.contains("com")
            && !name_lower.contains("ttyusb")
            && !name_lower.contains("ttyacm")
        {
            continue;
        }
        if let Ok(port) = serialport::new(&p.port_name, 115_200)
            .timeout(Duration::from_millis(80))
            .open()
        {
            let mut reader = std::io::BufReader::new(port);
            let mut line = String::new();
            if std::io::BufRead::read_line(&mut reader, &mut line).is_ok() {
                if let Some(f) = parse_esp_line(&line, local_node_id) {
                    *cached_port = Some(p.port_name);
                    return Some(f);
                }
            }
        }
    }
    None
}

#[cfg(target_os = "android")]
pub fn probe_and_read_with_cache(
    _local_node_id: u64,
    _excluded_ports: &[String],
    _cached_port: &mut Option<String>,
) -> Option<LoraInterlockFrame> {
    None
}

pub fn probe_and_read_once_excluding(
    local_node_id: u64,
    excluded_ports: &[String],
) -> Option<LoraInterlockFrame> {
    let mut dummy = None;
    probe_and_read_with_cache(local_node_id, excluded_ports, &mut dummy)
}

pub fn probe_and_read_once(local_node_id: u64) -> Option<LoraInterlockFrame> {
    probe_and_read_once_excluding(local_node_id, &[])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn enforces_in865_compliance_and_rejects_915() {
        assert!(is_india_wpc_compliant(865.2));
        assert!(is_india_wpc_compliant(433.5));
        assert!(is_india_wpc_compliant(2412.0));
        assert!(!is_india_wpc_compliant(915.0));

        let ok_line =
            r#"{"lora_rssi":-62,"lora_snr":9.5,"freq_mhz":865.2,"kill_switch_state":"ARMED_OK"}"#;
        let frame = parse_esp_line(ok_line, 1).unwrap();
        assert_eq!(frame.state, KillSwitchState::ArmedOk);
        assert!(frame.link_healthy);

        let bad_band =
            r#"{"lora_rssi":-62,"lora_snr":9.5,"freq_mhz":915.0,"kill_switch_state":"ARMED_OK"}"#;
        let blocked = parse_esp_line(bad_band, 1).unwrap();
        assert!(!blocked.link_healthy);
    }

    #[test]
    fn parses_reyax_wio_generic_and_rf_scanner_dialects() {
        // Reyax RYLR +RCV kill switch triggered
        let reyax = "+RCV=12,4,KILL,-58,8.5";
        match parse_lora_line(reyax, 1).unwrap() {
            ParsedLoraLine::Interlock { frame, module_type } => {
                assert_eq!(module_type, LoraModuleType::ReyaxAt);
                assert_eq!(frame.state, KillSwitchState::Triggered);
                assert_eq!(frame.rssi_dbm, -58);
            }
            _ => panic!("expected Interlock"),
        }

        // Reyax +BAND response in Hz
        match parse_lora_line("+BAND=865200000", 1).unwrap() {
            ParsedLoraLine::BandInfo {
                freq_mhz,
                module_type,
            } => {
                assert_eq!(module_type, LoraModuleType::ReyaxAt);
                assert!((freq_mhz - 865.2).abs() < 1e-3);
            }
            _ => panic!("expected BandInfo"),
        }

        // Generic UART LoRa @ 433.5 MHz
        match parse_lora_line("FREQ=433.5 RSSI=-71 SNR=6.0 ARMED_OK", 1).unwrap() {
            ParsedLoraLine::Interlock { frame, module_type } => {
                assert_eq!(module_type, LoraModuleType::GenericLoRa);
                assert_eq!(frame.state, KillSwitchState::ArmedOk);
                assert!(frame.link_healthy);
            }
            _ => panic!("expected Interlock"),
        }

        // ISDC RF Scanner hit @ 915.0 MHz (flagged non-compliant)
        let scan = r#"{"type":"rf_hit","freq_mhz":915.0,"rssi":-49,"snr":10.5,"sf":7,"bw_khz":125,"pkt_len":16,"proto":"LORA_ACTIVE"}"#;
        match parse_lora_line(scan, 1).unwrap() {
            ParsedLoraLine::RfHit(hit) => {
                assert_eq!(hit.emitter_class, "LORA_ACTIVE");
                assert!(!hit.wpc_compliant);
                assert_eq!(hit.sf, 7);
            }
            _ => panic!("expected RfHit"),
        }
    }

    #[test]
    fn excludes_active_mavlink_ports_case_insensitively() {
        let excluded = vec!["COM5".to_string(), "/dev/ttyUSB0".to_string()];
        assert!(is_port_excluded("com5", &excluded));
        assert!(is_port_excluded("COM5", &excluded));
        assert!(!is_port_excluded("COM7", &excluded));
        assert_eq!(lora_bauds_for_usb(Some(0x303A))[0], 115_200);
    }
}
