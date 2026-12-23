//! Layer 5 (Safety Interlock): Hot-Pluggable ESP32 SX1262 USB Bridge (`gcs-lora-bridge`)
//!
//! - Strictly enforces India DoT/WPC IN865 (865.0-868.0 MHz) or 433 MHz compliance.
//! - Parses `\n`-delimited JSON telemetry from `esp32-kill-tx` over USB-C.
//! - Locks out software arming on all mesh nodes unless hardware kill loop is `ARMED_OK`.

use gcs_protocol::{KillSwitchState, LoraInterlockFrame};
use serde::Deserialize;
use std::io::{BufRead, BufReader};
use std::time::Duration;

#[derive(Debug, Deserialize)]
struct EspJsonLine {
    #[serde(default)]
    lora_rssi: i16,
    #[serde(default)]
    lora_snr: f32,
    #[serde(default = "default_freq")]
    freq_mhz: f32,
    #[serde(default)]
    kill_switch_state: String,
}

fn default_freq() -> f32 {
    865.2
}

/// Validate India WPC unlicensed LoRa band compliance (blocks prohibited 915 MHz).
pub fn is_india_wpc_compliant(freq_mhz: f32) -> bool {
    (865.0..=868.0).contains(&freq_mhz) || (433.05..=434.79).contains(&freq_mhz)
}

pub fn parse_esp_line(line: &str, local_node_id: u64) -> Option<LoraInterlockFrame> {
    let parsed: EspJsonLine = serde_json::from_str(line.trim()).ok()?;
    let compliant = is_india_wpc_compliant(parsed.freq_mhz);
    let state = match parsed.kill_switch_state.as_str() {
        "ARMED_OK" if compliant => KillSwitchState::ArmedOk,
        "TRIGGERED" => KillSwitchState::Triggered,
        _ => KillSwitchState::Unknown,
    };
    Some(LoraInterlockFrame {
        state,
        rssi_dbm: parsed.lora_rssi,
        snr_db: parsed.lora_snr,
        freq_mhz: parsed.freq_mhz,
        link_healthy: compliant && state == KillSwitchState::ArmedOk,
        source_node_id: local_node_id,
    })
}

pub fn is_port_excluded(port_name: &str, excluded_ports: &[String]) -> bool {
    excluded_ports
        .iter()
        .any(|ex| ex.eq_ignore_ascii_case(port_name))
}

fn try_read_esp_port(port_name: &str, local_node_id: u64) -> Option<LoraInterlockFrame> {
    let port = serialport::new(port_name, 115_200)
        .timeout(Duration::from_millis(80))
        .open()
        .ok()?;
    let mut reader = BufReader::new(port);
    let mut line = String::new();
    if reader.read_line(&mut line).is_ok() {
        return parse_esp_line(&line, local_node_id);
    }
    None
}

/// Probe attached USB-CDC serial ports for an active `esp32-kill-tx` dongle,
/// reusing the cached port first and skipping any COM ports owned or probed by MAVLink telemetry.
pub fn probe_and_read_with_cache(
    local_node_id: u64,
    excluded_ports: &[String],
    cached_port: &mut Option<String>,
) -> Option<LoraInterlockFrame> {
    if let Some(ref prev) = cached_port.clone() {
        if !is_port_excluded(prev, excluded_ports) {
            if let Some(frame) = try_read_esp_port(prev, local_node_id) {
                return Some(frame);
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
        if !name_lower.contains("com") && !name_lower.contains("ttyusb") && !name_lower.contains("ttyacm") {
            continue;
        }
        if let Some(frame) = try_read_esp_port(&p.port_name, local_node_id) {
            *cached_port = Some(p.port_name);
            return Some(frame);
        }
    }
    None
}

/// Probe attached USB-CDC serial ports for an active `esp32-kill-tx` dongle,
/// skipping any COM ports currently owned or probed by MAVLink telemetry.
pub fn probe_and_read_once_excluding(
    local_node_id: u64,
    excluded_ports: &[String],
) -> Option<LoraInterlockFrame> {
    let mut dummy = None;
    probe_and_read_with_cache(local_node_id, excluded_ports, &mut dummy)
}

/// Probe attached USB-CDC serial ports for an active `esp32-kill-tx` dongle.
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
        assert!(!is_india_wpc_compliant(915.0));

        let ok_line = r#"{"lora_rssi":-62,"lora_snr":9.5,"freq_mhz":865.2,"kill_switch_state":"ARMED_OK"}"#;
        let frame = parse_esp_line(ok_line, 1).unwrap();
        assert_eq!(frame.state, KillSwitchState::ArmedOk);
        assert!(frame.link_healthy);

        let bad_band = r#"{"lora_rssi":-62,"lora_snr":9.5,"freq_mhz":915.0,"kill_switch_state":"ARMED_OK"}"#;
        let blocked = parse_esp_line(bad_band, 1).unwrap();
        assert!(!blocked.link_healthy);
    }

    #[test]
    fn excludes_active_mavlink_ports_case_insensitively() {
        let excluded = vec!["COM5".to_string(), "/dev/ttyUSB0".to_string()];
        assert!(is_port_excluded("com5", &excluded));
        assert!(is_port_excluded("COM5", &excluded));
        assert!(!is_port_excluded("COM7", &excluded));
    }
}
