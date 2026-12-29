//! Universal Self-Contained Ground Control Station Binary (`isdc-gcs.exe`)

use clap::{Parser, ValueEnum};
use eframe::egui;
use gcs_autopilot::{
    is_valid_baud, load_installed_mp_metadata, FcLogDownloadStatus, LinkMode, MagCalFeedback,
    MavFtpUploadStatus, MavlinkUdpReader, MultiSourcePositions, OperatingMode, ParamMetaItem,
    RadioLinkHealth, StreamRateProfile, WindState,
};
use gcs_protocol::{
    DetectionBoxSet, GpuTier, LoraDeviceSummary, LoraInterlockFrame, NodeCapabilityBeacon,
    NormalizedTelemetry, PowerProfile, RfEmitterHit,
};
use gcs_scheduler::{compute_assignments, query_display_refresh_hz, query_system_power};
use gcs_ui::{BenchCommand, GcsApp, HudSnapshot};
use gcs_vision::edge_rx::EdgeRpiLink;
use gcs_vision::vrx_rx::UsbVrxLink;
use gcs_vision::{LiveFrame, VideoSourceMode};
#[cfg(not(target_os = "android"))]
use mimalloc::MiMalloc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};
use triple_buffer::TripleBuffer;

#[cfg(not(target_os = "android"))]
#[global_allocator]
static GLOBAL: MiMalloc = MiMalloc;

fn cached_rpi_json_path() -> Option<std::path::PathBuf> {
    let home = std::env::var_os("USERPROFILE").or_else(|| std::env::var_os("HOME"))?;
    Some(std::path::PathBuf::from(home).join(".isdc_rpi5_display.json"))
}

fn read_cached_rpi_ip() -> Option<String> {
    let path = cached_rpi_json_path()?;
    let raw = std::fs::read_to_string(path).ok()?;
    let idx = raw.find("host_ip")?;
    let after_colon = raw[idx..].split_once(':')?.1;
    let first_q = after_colon.find('"')?;
    let rest = &after_colon[first_q + 1..];
    let end_q = rest.find('"')?;
    let cand = rest[..end_q].trim();
    cand.parse::<std::net::Ipv4Addr>().ok().map(|a| a.to_string())
}

fn write_cached_rpi_ip(ip: &str) {
    if ip.parse::<std::net::Ipv4Addr>().is_err() || ip.starts_with("127.") {
        return;
    }
    let Some(path) = cached_rpi_json_path() else {
        return;
    };
    let json = format!("{{\n    \"user\":  \"pi\",\n    \"host_ip\":  \"{ip}\"\n}}\n");
    let _ = std::fs::write(path, json);
}

/// Enumerate all non-virtual local IPv4 directed broadcast addresses (`IP | !Mask`)
/// so Windows never drops limited broadcasts (`255.255.255.255`) into `vEthernet (WSL)`.
fn local_ipv4_subnets_and_bcasts() -> (Vec<String>, Vec<std::net::Ipv4Addr>) {
    let mut bcasts = Vec::new();
    let mut self_ips = Vec::new();
    #[cfg(windows)]
    {
        use std::net::Ipv4Addr;
        use windows_sys::Win32::NetworkManagement::IpHelper::{
            GetIfEntry, GetIpAddrTable, MIB_IFROW, MIB_IPADDRTABLE,
        };
        let mut sz: u32 = 0;
        unsafe {
            let _ = GetIpAddrTable(std::ptr::null_mut(), &mut sz, 0);
            if sz > 0 {
                let mut buf = vec![0u8; sz as usize];
                let tbl = buf.as_mut_ptr().cast::<MIB_IPADDRTABLE>();
                if GetIpAddrTable(tbl, &mut sz, 0) == 0 {
                    let count = (*tbl).dwNumEntries as usize;
                    let rows = std::slice::from_raw_parts((*tbl).table.as_ptr(), count);
                    for row in rows {
                        let ip = Ipv4Addr::from(u32::from_be(row.dwAddr));
                        let mask = Ipv4Addr::from(u32::from_be(row.dwMask));
                        let oct = ip.octets();
                        if ip.is_loopback() || row.dwMask == 0 || (oct[0] == 169 && oct[1] == 254) {
                            continue;
                        }
                        // Query actual adapter description via GetIfEntry so virtual WSL/Hyper-V/Docker bridges
                        // are skipped while physical Wi-Fi / Mobile Hotspot (including 172.16-31.x) works!
                        let mut if_row: MIB_IFROW = std::mem::zeroed();
                        if_row.dwIndex = row.dwIndex;
                        if GetIfEntry(&mut if_row) == 0 {
                            let dlen = (if_row.dwDescrLen as usize).min(if_row.bDescr.len());
                            let desc = String::from_utf8_lossy(&if_row.bDescr[..dlen]).to_ascii_lowercase();
                            if desc.contains("wsl")
                                || desc.contains("hyper-v")
                                || desc.contains("vethernet")
                                || desc.contains("virtualbox")
                                || desc.contains("vmware")
                                || desc.contains("docker")
                                || desc.contains("loopback")
                            {
                                continue;
                            }
                        }
                        self_ips.push(ip);
                        let ip_u = u32::from(ip);
                        let mask_u = u32::from(mask);
                        let bcast = Ipv4Addr::from(ip_u | !mask_u).to_string();
                        if !bcasts.contains(&bcast) {
                            bcasts.push(bcast);
                        }
                    }
                }
            }
        }
    }
    #[cfg(not(windows))]
    {
        // Fast non-blocking socket-route probe for Linux/macOS/Android Wi-Fi & hotspot subnets
        for probe in ["8.8.8.8:80", "192.168.1.1:80"] {
            if let Ok(sock) = std::net::UdpSocket::bind("0.0.0.0:0") {
                if sock.connect(probe).is_ok() {
                    if let Ok(std::net::SocketAddr::V4(v4)) = sock.local_addr() {
                        let ip = *v4.ip();
                        if !ip.is_loopback() && !self_ips.contains(&ip) {
                            self_ips.push(ip);
                            let [a, b, c, _] = ip.octets();
                            let bcast = format!("{a}.{b}.{c}.255");
                            if !bcasts.contains(&bcast) {
                                bcasts.push(bcast);
                            }
                        }
                    }
                }
            }
        }
    }
    (bcasts, self_ips)
}

struct ScanActiveGuard(Arc<AtomicBool>);
impl Drop for ScanActiveGuard {
    fn drop(&mut self) {
        self.0.store(false, Ordering::Release);
    }
}

fn spawn_lan_rpi_scan(
    mdns_slot: Arc<Mutex<Option<String>>>,
    scan_results: Arc<Mutex<(Vec<String>, Option<String>)>>,
    scan_active: Arc<AtomicBool>,
    cam1_port: u16,
    cam2_port: u16,
) {
    if scan_active.swap(true, Ordering::AcqRel) {
        return;
    }
    let edge_sock = std::net::UdpSocket::bind("0.0.0.0:0").ok();
    let scan_active_c = Arc::clone(&scan_active);
    if std::thread::Builder::new()
        .name("isdc-lan-scan".to_string())
        .spawn(move || {
            let _guard = ScanActiveGuard(scan_active_c);
            use std::net::{SocketAddr, TcpStream, ToSocketAddrs};
            if let Ok(mut g) = scan_results.lock() {
                g.1 = Some("Scanning LAN / Hotspot / mDNS / USB-C OTG...".to_string());
            }
            let (bcasts, self_ips) = local_ipv4_subnets_and_bcasts();
            let mut candidates: Vec<std::net::Ipv4Addr> = Vec::new();
            for host in ["raspberrypi.local:22", "rpi5.local:22"] {
                if let Ok(addrs) = host.to_socket_addrs() {
                    for a in addrs {
                        if let SocketAddr::V4(v4) = a {
                            if let Ok(mut mg) = mdns_slot.lock() {
                                *mg = Some(v4.ip().to_string());
                            }
                            if !candidates.contains(v4.ip()) {
                                candidates.push(*v4.ip());
                            }
                        }
                    }
                }
            }
            if let Some(cached) = read_cached_rpi_ip().and_then(|s| s.parse().ok()) {
                if !candidates.contains(&cached) {
                    candidates.push(cached);
                }
            }
            for otg in ["10.55.0.1", "192.168.7.2"] {
                if let Ok(ip) = otg.parse() {
                    if !candidates.contains(&ip) {
                        candidates.push(ip);
                    }
                }
            }
            // Wake UDP camera + MAVLink ports across every subnet broadcast before TCP sweep
            if let Some(ref s) = edge_sock {
                let _ = s.set_broadcast(true);
                for b in &bcasts {
                    for p in [cam1_port, cam2_port, 14550u16] {
                        if let Ok(addr) = format!("{b}:{p}").parse::<SocketAddr>() {
                            let _ = s.send_to(b"ISDC_HELLO", addr);
                        }
                    }
                }
            }
            // Probe /24 of each non-virtual Windows interface, prioritizing .97 first (24 threads x 400ms)
            let mut all_ips: Vec<std::net::Ipv4Addr> = candidates.clone();
            for sip in &self_ips {
                let o = sip.octets();
                let hot97 = std::net::Ipv4Addr::new(o[0], o[1], o[2], 97);
                if &hot97 != sip && !all_ips.contains(&hot97) {
                    all_ips.push(hot97);
                }
                for last in 1u8..=254 {
                    let ip = std::net::Ipv4Addr::new(o[0], o[1], o[2], last);
                    if &ip != sip && !all_ips.contains(&ip) {
                        all_ips.push(ip);
                    }
                }
            }
            let found = Arc::new(Mutex::new(Vec::<String>::new()));
            let mut workers = Vec::new();
            let chunk_size = (all_ips.len() / 8).max(1);
            for chunk in all_ips.chunks(chunk_size) {
                let sub = chunk.to_vec();
                let found_c = Arc::clone(&found);
                workers.push(std::thread::spawn(move || {
                    for ip in sub {
                        let addr = SocketAddr::from((ip, 22));
                        if TcpStream::connect_timeout(&addr, Duration::from_millis(250)).is_ok() {
                            if let Ok(mut fg) = found_c.lock() {
                                let label = format!("{ip} [SSH:22]");
                                if !fg.contains(&label) {
                                    fg.push(label);
                                }
                            }
                        }
                    }
                }));
            }
            for w in workers {
                let _ = w.join();
            }
            let list = found.lock().map(|g| g.clone()).unwrap_or_default();
            if let Some(first_ip) = list.first().and_then(|s| s.split_whitespace().next()) {
                write_cached_rpi_ip(first_ip);
                if let Ok(mut mg) = mdns_slot.lock() {
                    *mg = Some(first_ip.to_string());
                }
            }
            if let Ok(mut g) = scan_results.lock() {
                g.1 = Some(if list.is_empty() {
                    "LAN scan finished: no SSH:22 Raspberry Pi host found on active subnets".to_string()
                } else {
                    format!("LAN scan found {} host(s)", list.len())
                });
                g.0 = list;
            }
        })
        .is_err()
    {
        scan_active.store(false, Ordering::Release);
    }
}

fn dispatch_cam_hellos(
    edge_front: &EdgeRpiLink,
    edge_nadir: &EdgeRpiLink,
    mav_udp: &MavlinkUdpReader,
    cam1_port: u16,
    cam2_port: u16,
    rpi_discovery_host: &str,
    cached_mdns_ip: Option<&str>,
    unicast_sweep: bool,
) {
    let fallback_sock = std::net::UdpSocket::bind("0.0.0.0:0").ok();
    if let Some(ref s) = fallback_sock {
        let _ = s.set_broadcast(true);
    }
    let send_14550 = |host: &str| {
        mav_udp.send_udp_hello(host, 14550);
        if let Some(ref s) = fallback_sock {
            if let Ok(addr) = format!("{host}:14550").parse::<std::net::SocketAddr>() {
                let _ = s.send_to(b"ISDC_HELLO", addr);
            }
        }
    };
    if rpi_discovery_host.eq_ignore_ascii_case("auto") {
        let (bcasts, _self_ips) = local_ipv4_subnets_and_bcasts();
        let _ = unicast_sweep;
        edge_front.send_hello("255.255.255.255", cam1_port);
        edge_nadir.send_hello("255.255.255.255", cam2_port);
        send_14550("255.255.255.255");
        for b in &bcasts {
            edge_front.send_hello(b, cam1_port);
            edge_nadir.send_hello(b, cam2_port);
            send_14550(b);
        }
        if let Some(ip) = read_cached_rpi_ip() {
            edge_front.send_hello(&ip, cam1_port);
            edge_nadir.send_hello(&ip, cam2_port);
            send_14550(&ip);
        }
        if let Some(ip) = cached_mdns_ip {
            edge_front.send_hello(ip, cam1_port);
            edge_nadir.send_hello(ip, cam2_port);
            send_14550(ip);
        }
        for otg in ["10.55.0.1", "192.168.7.2"] {
            edge_front.send_hello(otg, cam1_port);
            edge_nadir.send_hello(otg, cam2_port);
            send_14550(otg);
        }
    } else if !rpi_discovery_host.trim().is_empty() {
        edge_front.send_hello(rpi_discovery_host, cam1_port);
        edge_nadir.send_hello(rpi_discovery_host, cam2_port);
        send_14550(rpi_discovery_host);
    }
}

#[derive(Copy, Clone, ValueEnum)]
pub enum CliPowerProfile {
    Auto,
    Max,
    Eco,
}

#[derive(Clone, Parser)]
#[command(name = "isdc-gcs", version, about = "ISDC 2027 Tactical Ground Control Station")]
pub struct Cli {
    #[arg(long)]
    pub bench_mode: bool,
    #[arg(long, value_enum, default_value = "max")]
    pub power_profile: CliPowerProfile,
    #[arg(long, default_value = "auto")]
    pub link_mode: String,
    #[arg(long)]
    pub serial: Option<String>,
    #[arg(long, default_value = "auto")]
    pub baud: String,
    #[arg(long)]
    pub tcp: Option<String>,
    #[arg(long, default_value_t = 14550)]
    pub udp_port: u16,
    #[arg(long, default_value = "auto")]
    pub remote_host: String,
    #[arg(long, default_value_t = 5600)]
    pub cam1_port: u16,
    #[arg(long, default_value_t = 5601)]
    pub cam2_port: u16,
    #[arg(long, default_value = "auto")]
    pub stream_rate: String,
    #[arg(long)]
    pub verify_cam: bool,
    #[arg(long)]
    pub verify_kill: bool,
    #[arg(long)]
    pub set_cam: Option<String>,
}

impl Cli {
    pub fn android_defaults() -> Self {
        Self {
            bench_mode: false,
            power_profile: CliPowerProfile::Max,
            link_mode: "auto".to_string(),
            serial: None,
            baud: "auto".to_string(),
            tcp: None,
            udp_port: 14550,
            remote_host: "auto".to_string(),
            cam1_port: 5600,
            cam2_port: 5601,
            stream_rate: "auto".to_string(),
            verify_cam: false,
            verify_kill: false,
            set_cam: None,
        }
    }
}

fn build_cli_mav_reader(cli: &Cli) -> MavlinkUdpReader {
    let mut mav_udp = MavlinkUdpReader::bind(cli.udp_port);
    mav_udp.set_rate_profile(StreamRateProfile::from_str_arg(&cli.stream_rate));
    if !cli.remote_host.eq_ignore_ascii_case("auto") && !cli.remote_host.trim().is_empty() {
        mav_udp.set_udp_config(cli.udp_port, Some(cli.remote_host.clone()));
    }
    let parsed_baud = cli.baud.trim().parse::<u32>().ok().filter(|&b| is_valid_baud(b));
    if let Some(ref p) = cli.serial {
        mav_udp.set_link_mode(LinkMode::Serial { port: p.clone(), baud: parsed_baud });
    } else if let Some(ref t) = cli.tcp {
        mav_udp.set_link_mode(LinkMode::Tcp { addr: t.clone() });
    } else {
        match cli.link_mode.trim().to_ascii_lowercase().as_str() {
            "udp" => mav_udp.set_link_mode(LinkMode::UdpOnly),
            "tcp" => mav_udp.set_link_mode(LinkMode::Tcp { addr: "raspberrypi.local:5760".to_string() }),
            _ => mav_udp.set_link_mode(LinkMode::Auto),
        }
    }
    mav_udp
}

fn parse_set_cam_spec(spec: &str) -> Option<(u32, u32, f32)> {
    let (res, fps_s) = spec.split_once('@').unwrap_or((spec, "15"));
    let (ws, hs) = res.split_once('x').or_else(|| res.split_once('X'))?;
    let w: u32 = ws.trim().parse().ok()?;
    let h: u32 = hs.trim().parse().ok()?;
    let fps: f32 = fps_s.trim().parse().unwrap_or(15.0);
    Some((w, h, fps.clamp(1.0, 30.0)))
}

fn run_headless_verify_cam(cli: &Cli) -> i32 {
    println!(
        "=== ISDC Live Camera Stream Verifier (Front :{}, Nadir :{}, Host={}) ===",
        cli.cam1_port, cli.cam2_port, cli.remote_host
    );
    let edge_front = EdgeRpiLink::spawn(cli.cam1_port, 0);
    let edge_nadir = EdgeRpiLink::spawn(cli.cam2_port, 1);
    let mut mav_udp = build_cli_mav_reader(cli);
    let mut telem = NormalizedTelemetry::default();
    let start = Instant::now();
    let mut last_hello = Instant::now() - Duration::from_secs(5);
    let mut hello_count = 0u32;
    while start.elapsed() < Duration::from_secs(12) {
        if last_hello.elapsed() >= Duration::from_secs(1) {
            last_hello = Instant::now();
            dispatch_cam_hellos(
                &edge_front,
                &edge_nadir,
                &mav_udp,
                cli.cam1_port,
                cli.cam2_port,
                &cli.remote_host,
                None,
                hello_count % 3 == 0,
            );
            hello_count = hello_count.wrapping_add(1);
        }
        mav_udp.poll_into(&mut telem);
        let has_frame = edge_front.latest_frame.lock().ok().and_then(|g| g.clone());
        if let Some(frame) = has_frame {
            if frame.seq >= 3 || start.elapsed() > Duration::from_secs(2) {
                let peer = edge_front
                    .last_peer
                    .lock()
                    .ok()
                    .and_then(|g| *g)
                    .map(|a| a.to_string())
                    .unwrap_or_else(|| "unknown".to_string());
                let pkts = edge_front.packets_rx.load(std::sync::atomic::Ordering::Relaxed);
                let caps = edge_front.latest_caps.lock().ok().and_then(|g| g.clone());
                println!(
                    "[CAM1 LIVE] {}x{} pkts={} peer={} caps={}",
                    frame.width,
                    frame.height,
                    pkts,
                    peer,
                    caps.as_ref()
                        .map(|c| format!("{} ({} modes)", c.name, c.modes.len()))
                        .unwrap_or_else(|| "none".to_string())
                );
                if let Some(ref spec) = cli.set_cam {
                    if let Some((tw, th, tfps)) = parse_set_cam_spec(spec) {
                        println!("[CAM1 SWITCH] Requesting {}x{}@{:.0}fps live...", tw, th, tfps);
                        let init_seq = frame.seq;
                        edge_front.set_cam_config(tw, th, tfps, 55);
                        let sw_t = Instant::now();
                        while sw_t.elapsed() < Duration::from_secs(6) {
                            if let Some(nf) = edge_front.latest_frame.lock().ok().and_then(|g| g.clone()) {
                                if nf.seq > init_seq && nf.width == tw && nf.height == th {
                                    println!(
                                        "[CAM1 SWITCHED] {}x{} verified live (seq={} -> {})",
                                        nf.width, nf.height, init_seq, nf.seq
                                    );
                                    return 0;
                                }
                            }
                            std::thread::sleep(Duration::from_millis(50));
                        }
                        eprintln!("[ERR] Timed out waiting for {}x{} switch frame", tw, th);
                        return 3;
                    }
                }
                return 0;
            }
        }
        std::thread::sleep(Duration::from_millis(30));
    }
    eprintln!(
        "[ERR] No decoded frames on Front UDP :{} after 12s (pkts_rx={})",
        cli.cam1_port,
        edge_front.packets_rx.load(std::sync::atomic::Ordering::Relaxed)
    );
    2
}

fn extract_json_str_field<'a>(raw: &'a str, key: &str) -> Option<&'a str> {
    let needle = format!("\"{key}\"");
    let pos = raw.find(&needle)?;
    let rest = raw[pos + needle.len()..].trim_start().strip_prefix(':')?.trim_start();
    let rest = rest.strip_prefix('"')?;
    let end = rest.find('"')?;
    Some(&rest[..end])
}

fn parse_rpi_14555_state(raw: &str) -> Option<(gcs_protocol::KillSwitchState, String)> {
    let trimmed = raw.trim();
    if !trimmed.contains("\"ack\":true") && !trimmed.contains("\"ack\": true") {
        return None;
    }
    let ks_str = extract_json_str_field(trimmed, "kill_switch_state")?;
    let rf_chip = extract_json_str_field(trimmed, "rf_chip").unwrap_or("RPi5").to_string();
    let ks = match ks_str.trim().to_ascii_uppercase().as_str() {
        "TRIGGERED" | "KILL" => gcs_protocol::KillSwitchState::Triggered,
        "ARMED_OK" => gcs_protocol::KillSwitchState::ArmedOk,
        _ => gcs_protocol::KillSwitchState::Unknown,
    };
    Some((ks, rf_chip))
}

fn run_headless_verify_kill(cli: &Cli) -> i32 {
    println!("=== ISDC End-to-End Kill Switch Verifier (Safe Land -> Disarm) ===");
    let mut lora_mgr = gcs_lora_bridge::LoraManager::new(0x15DC_0001);
    let mut mav_udp = build_cli_mav_reader(cli);
    let mut telem = NormalizedTelemetry::default();
    let deadline = Instant::now() + Duration::from_secs(12);
    let mut last_ping = Instant::now() - Duration::from_secs(2);
    let mut fc_live = false;
    let mut spotter_ok = false;

    while Instant::now() < deadline {
        if last_ping.elapsed() >= Duration::from_millis(600) {
            last_ping = Instant::now();
            let _ = lora_mgr.send_command(None, r#"{"cmd":"PING"}"#);
        }
        let mut excl = Vec::new();
        if let Some(ref p) = mav_udp.active_serial_port {
            excl.push(p.clone());
        }
        lora_mgr.poll(&excl);
        if !lora_mgr.devices().is_empty() {
            spotter_ok = true;
        }
        mav_udp.poll_into(&mut telem);
        if mav_udp.packets_rx >= 3 && !fc_live {
            fc_live = true;
            println!(
                "[FC LIVE] link={} armed={} landed_state={} pkts={}",
                mav_udp.active_link_label, telem.armed, mav_udp.landed_state, mav_udp.packets_rx
            );
            println!("[KILL TEST] Triggering 2s Hover -> Safe Land (mode=9) -> Disarm sequence...");
            if spotter_ok {
                let _ = lora_mgr.send_command(None, "KILL");
            }
            mav_udp.trigger_safe_land_kill();
            break;
        }
        std::thread::sleep(Duration::from_millis(40));
    }

    if !fc_live {
        eprintln!("[ERR] No Pixhawk MAVLink telemetry received within 12s ({})", mav_udp.active_link_label);
        return 2;
    }

    let pump_until = Instant::now() + Duration::from_secs(7);
    let mut saw_hover_ack = false;
    let mut saw_land_ack = false;
    let mut saw_disarm_ack = false;
    while Instant::now() < pump_until {
        mav_udp.poll_into(&mut telem);
        lora_mgr.poll(&[]);
        if let Some(ref ack_s) = mav_udp.last_command_ack {
            if ack_s.contains("DO_SET_MODE") && ack_s.contains("ACCEPTED") {
                if matches!(mav_udp.safe_kill_stage, gcs_autopilot::mavlink_reader::SafeKillStage::HoverWait)
                {
                    saw_hover_ack = true;
                } else {
                    saw_land_ack = true;
                }
            }
            if ack_s.contains("COMPONENT_ARM_DISARM") && ack_s.contains("ACCEPTED") {
                saw_disarm_ack = true;
            }
        }
        if matches!(mav_udp.safe_kill_stage, gcs_autopilot::mavlink_reader::SafeKillStage::DisarmSent)
            && saw_disarm_ack
        {
            break;
        }
        std::thread::sleep(Duration::from_millis(40));
    }

    let final_stage = mav_udp.safe_kill_stage;
    if spotter_ok {
        let _ = lora_mgr.send_command(None, "ARM");
    }
    mav_udp.cancel_safe_kill();

    println!(
        "[TELEM CHECK] mode={} agl_ft={:.2} batt_v={:.3}V sats={} landed={} bme=({:?},{:?},{:?})",
        telem.flight_mode,
        telem.agl_ft,
        telem.battery_v,
        telem.gps_sats,
        mav_udp.landed_state,
        telem.esp_temp_c,
        telem.esp_pressure_hpa,
        telem.esp_humidity_pct,
    );
    println!(
        "[KILL RESULT] stage={:?} landed_state={} hover_ack={} land_ack={} disarm_ack={} last_ack={:?} spotter_devices={} lora_rx_at_fc={}",
        final_stage,
        mav_udp.landed_state,
        saw_hover_ack,
        saw_land_ack,
        saw_disarm_ack,
        mav_udp.last_command_ack,
        lora_mgr.devices().len(),
        mav_udp.mavlink_lora.is_some()
    );
    if matches!(
        final_stage,
        gcs_autopilot::mavlink_reader::SafeKillStage::DisarmSent
            | gcs_autopilot::mavlink_reader::SafeKillStage::LandSent
            | gcs_autopilot::mavlink_reader::SafeKillStage::HoverWait
    ) && (saw_hover_ack || saw_land_ack || saw_disarm_ack)
    {
        0
    } else {
        3
    }
}

fn select_cam_feeds(
    source_mode: VideoSourceMode,
    swapped: bool,
    vrx_frame: Option<Arc<LiveFrame>>,
    vrx_name: Option<&str>,
    front_frame: Option<Arc<LiveFrame>>,
    nadir_frame: Option<Arc<LiveFrame>>,
) -> (String, Option<Arc<LiveFrame>>, String, Option<Arc<LiveFrame>>) {
    let vrx_lbl = vrx_name.map(|n| format!("USB VRX ({n})")).unwrap_or_else(|| "USB VRX".to_string());
    let (primary, secondary) = match source_mode {
        VideoSourceMode::AutoVrxPrimary => match (vrx_frame, front_frame, nadir_frame) {
            (Some(vf), Some(ff), _) => ((vrx_lbl, Some(vf)), ("RPi CAM (:5600)".to_string(), Some(ff))),
            (Some(vf), None, Some(nf)) => ((vrx_lbl, Some(vf)), ("NADIR CAM (:5601)".to_string(), Some(nf))),
            (Some(vf), None, None) => ((vrx_lbl, Some(vf)), ("RPi OFFLINE".to_string(), None)),
            (None, Some(ff), Some(nf)) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("NADIR CAM (:5601)".to_string(), Some(nf)))
            }
            (None, Some(ff), None) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("VRX / CAM 2 OFFLINE".to_string(), None))
            }
            (None, None, Some(nf)) => {
                (("NADIR CAM (:5601)".to_string(), Some(nf)), ("FRONT OFFLINE".to_string(), None))
            }
            (None, None, None) => {
                (("CAM 1 OFFLINE (VRX/:5600)".to_string(), None), ("CAM 2 OFFLINE".to_string(), None))
            }
        },
        VideoSourceMode::AutoRpiPrimary => match (front_frame, vrx_frame, nadir_frame) {
            (Some(ff), _, Some(nf)) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("NADIR CAM (:5601)".to_string(), Some(nf)))
            }
            (Some(ff), Some(vf), None) => (("RPi FPV (:5600)".to_string(), Some(ff)), (vrx_lbl, Some(vf))),
            (Some(ff), None, None) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("CAM 2 OFFLINE".to_string(), None))
            }
            (None, Some(vf), Some(nf)) => ((vrx_lbl, Some(vf)), ("NADIR CAM (:5601)".to_string(), Some(nf))),
            (None, Some(vf), None) => ((vrx_lbl, Some(vf)), ("RPi OFFLINE".to_string(), None)),
            (None, None, Some(nf)) => {
                (("NADIR CAM (:5601)".to_string(), Some(nf)), ("FRONT OFFLINE".to_string(), None))
            }
            (None, None, None) => {
                (("CAM 1 OFFLINE (:5600/VRX)".to_string(), None), ("CAM 2 OFFLINE".to_string(), None))
            }
        },
        VideoSourceMode::UsbVrxOnly => match (vrx_frame, nadir_frame) {
            (Some(vf), Some(nf)) => ((vrx_lbl, Some(vf)), ("NADIR CAM (:5601)".to_string(), Some(nf))),
            (Some(vf), None) => ((vrx_lbl, Some(vf)), ("CAM 2 OFFLINE".to_string(), None)),
            (None, Some(nf)) => {
                (("USB VRX OFFLINE".to_string(), None), ("NADIR CAM (:5601)".to_string(), Some(nf)))
            }
            (None, None) => (("USB VRX OFFLINE".to_string(), None), ("CAM 2 OFFLINE".to_string(), None)),
        },
        VideoSourceMode::RpiUdpOnly => match (front_frame, nadir_frame) {
            (Some(ff), Some(nf)) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("NADIR CAM (:5601)".to_string(), Some(nf)))
            }
            (Some(ff), None) => {
                (("RPi FPV (:5600)".to_string(), Some(ff)), ("NADIR OFFLINE".to_string(), None))
            }
            (None, Some(nf)) => {
                (("NADIR CAM (:5601)".to_string(), Some(nf)), ("FRONT OFFLINE".to_string(), None))
            }
            (None, None) => {
                (("FRONT OFFLINE (:5600)".to_string(), None), ("NADIR OFFLINE (:5601)".to_string(), None))
            }
        },
    };
    if swapped && secondary.1.is_some() {
        (secondary.0, secondary.1, primary.0, primary.1)
    } else {
        (primary.0, primary.1, secondary.0, secondary.1)
    }
}

pub fn desktop_main() -> eframe::Result<()> {
    tracing_subscriber::fmt().init();
    let cli = Cli::parse();
    if cli.verify_cam {
        std::process::exit(run_headless_verify_cam(&cli));
    }
    if cli.verify_kill {
        std::process::exit(run_headless_verify_kill(&cli));
    }

    let title = format!("ISDC 2027 Tactical GCS v{}", env!("CARGO_PKG_VERSION"));
    let native_options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_inner_size([1240.0, 680.0])
            .with_maximized(true)
            .with_title(&title),
        renderer: eframe::Renderer::Wgpu,
        wgpu_options: eframe::egui_wgpu::WgpuConfiguration {
            present_mode: wgpu::PresentMode::AutoNoVsync,
            desired_maximum_frame_latency: Some(1),
            ..Default::default()
        },
        ..Default::default()
    };

    run_gui_app(cli, native_options)
}

pub fn run_gui_app(cli: Cli, native_options: eframe::NativeOptions) -> eframe::Result<()> {
    let mut mode =
        if cli.bench_mode { OperatingMode::BenchAndPitStop } else { OperatingMode::CompetitionReadOnly };

    let initial_power = match cli.power_profile {
        CliPowerProfile::Auto => PowerProfile::Auto,
        CliPowerProfile::Max => PowerProfile::CompetitionMax,
        CliPowerProfile::Eco => PowerProfile::Eco,
    };

    let local_node_id: u64 = 0x15DC_0001;
    let initial_snapshot = {
        let node = NodeCapabilityBeacon {
            node_id: local_node_id,
            hostname: "ISDC-GCS".to_string(),
            gpu_tier: GpuTier::DirectML,
            gpu_name: "Probing WGPU...".to_string(),
            free_vram_mb: 0,
            gpu_util_pct: 0,
            cpu_util_pct: 0,
            ac_power: true,
            battery_pct: 100,
            battery_saver: false,
            power_profile: initial_power,
            panel_hz: 60,
            has_lora_usb: false,
            has_bench_hid: cli.bench_mode,
            is_pilot_pinned: true,
            active_links: vec![],
        };
        let assignments = compute_assignments(&[node.clone()], local_node_id);
        HudSnapshot {
            telemetry: NormalizedTelemetry::default(),
            detections: DetectionBoxSet { frame_id: 0, inference_ms: 0.0, boxes: Vec::new() },
            lora: LoraInterlockFrame::default(),
            lora_usb_connected: false,
            lora_devices: Vec::new(),
            rf_hits: Vec::new(),
            nodes: vec![node],
            assignments,
            mode,
            local_power_profile: initial_power,
            panel_hz: 144,
            peer_lost_banner: None,
            cam1_label: "SIMULATED MARS".to_string(),
            cam2_label: "OFFLINE".to_string(),
            cam1_frame: None,
            cam2_frame: None,
            rc_channels: [1500; 18],
            mavlink_packets: 0,
            fc_params: Arc::new(std::collections::HashMap::new()),
            fc_statustext: None,
            servo_outputs: [1500; 8],
            vibe_xyz: [0.0; 3],
            vibe_clipping: [0; 3],
            ekf_pos_var: 0.0,
            ekf_vel_var: 0.0,
            ekf_compass_var: 0.0,
            mav_msg_stats: Arc::new(Vec::new()),
            telem_history: Arc::new(Vec::new()),
            edge_mode_b: false,
            wind: WindState::default(),
            baro1_press_temp: None,
            baro2_press_temp: None,
            bme_chip_id: None,
            mavftp_status: MavFtpUploadStatus::default(),
            r_int_ohm: 0.025,
            link_latency_ms: 0.0,
            rangefinder_m: 0.0,
            multi_pos: MultiSourcePositions::default(),
            adsb_targets: Vec::new(),
            mp_param_meta: None,
            cam1_fps: 0.0,
            cam2_fps: 0.0,
            active_link_label: "AUTO".to_string(),
            link_error: None,
            detected_ports: Arc::new(Vec::new()),
            radio_health: RadioLinkHealth::default(),
            rate_profile: StreamRateProfile::AutoRate,
            udp_packets_rx: 0,
            stream_packets_rx: 0,
            active_serial_baud: None,
            param_total_count: 0,
            param_sync_rev: 0,
            param_sync_in_progress: false,
            last_command_ack: None,
            fc_logs: Vec::new(),
            log_dl_status: FcLogDownloadStatus::default(),
            mag_cal: MagCalFeedback::default(),
            pid_history: Arc::new(Vec::new()),
            fc_alerts: Arc::new(Vec::new()),
            rpi_temp_c: None,
            rpi_throttled: None,
            rpi_peer_ip: read_cached_rpi_ip(),
            cam1_caps: None,
            cam2_caps: None,
            vrx_device_name: None,
            lan_candidates: Arc::new(Vec::new()),
            lan_scan_status: None,
        }
    };

    let (mut buf_tx, buf_rx) = TripleBuffer::new(&initial_snapshot).split();
    let (pwr_tx, pwr_rx) = std::sync::mpsc::channel::<PowerProfile>();
    let (swap_tx, swap_rx) = std::sync::mpsc::channel::<bool>();
    let (bench_tx, bench_rx) = std::sync::mpsc::channel::<BenchCommand>();

    let cam1_port = cli.cam1_port;
    let cam2_port = cli.cam2_port;
    let mut edge_front = EdgeRpiLink::spawn(cam1_port, 0);
    let mut edge_nadir = EdgeRpiLink::spawn(cam2_port, 1);
    let usb_vrx = UsbVrxLink::spawn();

    let hud_active = Arc::new(AtomicBool::new(true));
    let gpu_info_slot: Arc<Mutex<(String, GpuTier)>> =
        Arc::new(Mutex::new(("WGPU".to_string(), GpuTier::DirectML)));
    let mav_claimed_ports: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));
    let lora_claimed_ports: Arc<Mutex<Vec<String>>> = Arc::new(Mutex::new(Vec::new()));

    #[derive(Clone, Debug)]
    struct SharedLoraState {
        interlock: LoraInterlockFrame,
        usb_connected: bool,
        devices: Vec<LoraDeviceSummary>,
        rf_hits: Vec<RfEmitterHit>,
    }
    enum LoraThreadCmd {
        Ping,
        Rescan,
        Send(String),
    }

    // Persistent multi-device non-blocking LoRa manager (~16 Hz drain; never steals MAVLink COM ports!)
    let latest_lora: Arc<Mutex<SharedLoraState>> = Arc::new(Mutex::new(SharedLoraState {
        interlock: LoraInterlockFrame::default(),
        usb_connected: false,
        devices: Vec::new(),
        rf_hits: Vec::new(),
    }));
    let (lora_cmd_tx, lora_cmd_rx) = std::sync::mpsc::channel::<LoraThreadCmd>();
    let mp_meta_slot: Arc<Mutex<Option<Arc<Vec<ParamMetaItem>>>>> = Arc::new(Mutex::new(None));
    {
        let meta_slot = Arc::clone(&mp_meta_slot);
        std::thread::Builder::new()
            .name("gcs-mp-xml-loader".to_string())
            .spawn(move || {
                let items = Arc::new(load_installed_mp_metadata());
                if let Ok(mut g) = meta_slot.lock() {
                    *g = Some(items);
                }
            })
            .ok();
    }
    {
        let lora_slot = Arc::clone(&latest_lora);
        let skip_ref = Arc::clone(&mav_claimed_ports);
        let lora_port_ref = Arc::clone(&lora_claimed_ports);
        std::thread::Builder::new()
            .name("gcs-lora-poller".to_string())
            .spawn(move || {
                let mut mgr = gcs_lora_bridge::LoraManager::new(local_node_id);
                loop {
                    while let Ok(cmd) = lora_cmd_rx.try_recv() {
                        match cmd {
                            LoraThreadCmd::Ping => {
                                let _ = mgr.send_command(None, r#"{"cmd":"PING"}"#);
                                let _ = mgr.send_command(None, "AT+BAND?");
                            }
                            LoraThreadCmd::Rescan => mgr.force_rescan(),
                            LoraThreadCmd::Send(s) => {
                                let _ = mgr.send_command(None, &s);
                            }
                        }
                    }
                    let skip = skip_ref.lock().map(|g| g.clone()).unwrap_or_default();
                    mgr.poll(&skip);
                    if let Ok(mut lp) = lora_port_ref.lock() {
                        *lp = mgr.claimed_ports();
                    }
                    let (interlock, usb_connected) = mgr.primary_interlock();
                    if let Ok(mut g) = lora_slot.lock() {
                        *g = SharedLoraState {
                            interlock,
                            usb_connected,
                            devices: mgr.devices(),
                            rf_hits: mgr.rf_hits(),
                        };
                    }
                    std::thread::sleep(Duration::from_millis(60));
                }
            })
            .ok();
    }

    let gpu_slot_worker = Arc::clone(&gpu_info_slot);
    let mav_claims_worker = Arc::clone(&mav_claimed_ports);
    let lora_port_worker = Arc::clone(&lora_claimed_ports);
    let cli_ref = cli.clone();
    let mdns_ip_slot: Arc<Mutex<Option<String>>> = Arc::new(Mutex::new(None));
    let lan_scan_results: Arc<Mutex<(Vec<String>, Option<String>)>> =
        Arc::new(Mutex::new((Vec::new(), None)));
    let lan_scan_active = Arc::new(AtomicBool::new(false));
    spawn_lan_rpi_scan(
        Arc::clone(&mdns_ip_slot),
        Arc::clone(&lan_scan_results),
        Arc::clone(&lan_scan_active),
        cam1_port,
        cam2_port,
    );
    let mdns_ip_worker = Arc::clone(&mdns_ip_slot);
    let lan_results_worker = Arc::clone(&lan_scan_results);
    let lan_active_worker = Arc::clone(&lan_scan_active);
    std::thread::Builder::new()
        .name("gcs-telemetry-loop".to_string())
        .spawn(move || {
            let mut mav_udp = build_cli_mav_reader(&cli_ref);
            let mut rpi_discovery_host = cli_ref.remote_host.clone();
            let mut last_hello_tx = Instant::now() - Duration::from_secs(5);
            let mut last_unicast_sweep = Instant::now() - Duration::from_secs(6);
            let mut last_lan_scan = Instant::now();
            let mut last_mav_udp_peer: Option<String> = None;
            let mut last_persisted_ip = read_cached_rpi_ip();
            let mut auto_pid_requested = false;
            let mut power_profile = initial_power;
            let mut swapped = false;
            let mut edge_mode_b = false;
            let mut telem = NormalizedTelemetry::default();
            let mut frame_id = 0u64;
            let mut cached_mav_pkts = u64::MAX;
            let mut cached_mav_stats = Arc::new(Vec::new());
            let mut cached_telem_hist = Arc::new(Vec::new());
            let mut cached_param_rev = u64::MAX;
            let mut cached_param_len = usize::MAX;
            let mut cached_fc_params = Arc::new(std::collections::HashMap::new());
            let mut cached_alert_len = usize::MAX;
            let mut cached_fc_alerts = Arc::new(Vec::new());
            let mut cached_pid_len = usize::MAX;
            let mut cached_pid_hist = Arc::new(Vec::new());
            let mut cached_ports_len = usize::MAX;
            let mut cached_det_ports = Arc::new(Vec::new());
            let mut cached_lan_len = usize::MAX;
            let mut cached_lan_cands = Arc::new(Vec::new());
            let mut c1_last_seq = 0u64;
            let mut c2_last_seq = 0u64;
            let mut c1_frames_win = 0u32;
            let mut c2_frames_win = 0u32;
            let mut cam_fps_tick = Instant::now();
            let mut cam1_fps = 0.0f32;
            let mut cam2_fps = 0.0f32;
            let mut last_sys_poll = Instant::now() - Duration::from_secs(5);
            let mut prev_lora_kill_triggered = false;
            let mut sys_pwr = query_system_power();
            let mut panel_hz = query_display_refresh_hz();
            let rpi_14555_sock = std::net::UdpSocket::bind("0.0.0.0:0").ok().and_then(|s| {
                s.set_nonblocking(true).ok()?;
                Some(s)
            });
            let mut last_14555_tx = Instant::now() - Duration::from_secs(5);
            let mut last_rpi_14555: Option<(gcs_protocol::KillSwitchState, String, Instant)> = None;
            let mut source_mode = VideoSourceMode::AutoVrxPrimary;

            loop {
                while let Ok(p) = pwr_rx.try_recv() {
                    power_profile = p;
                }
                while let Ok(s) = swap_rx.try_recv() {
                    swapped = s;
                }
                while let Ok(cmd) = bench_rx.try_recv() {
                    let lora = latest_lora.lock().ok().map(|g| g.interlock.clone()).unwrap_or_default();
                    match cmd {
                        BenchCommand::RequestParams => {
                            let _ = mav_udp.send_param_request_list(mode);
                        }
                        BenchCommand::SetParam(name, val) => {
                            let _ = mav_udp.send_param_set(mode, &name, val);
                        }
                        BenchCommand::PreflightCal { gyro, mag, accel, radio } => {
                            let _ = mav_udp.send_preflight_cal(mode, gyro, mag, accel, radio);
                        }
                        BenchCommand::MotorTest { motor_1based, throttle_pct, duration_s } => {
                            let _ =
                                mav_udp.send_motor_test(mode, &lora, motor_1based, throttle_pct, duration_s);
                        }
                        BenchCommand::SetServo { servo_1based, pwm_us } => {
                            let _ = mav_udp.send_servo_set(mode, servo_1based, pwm_us);
                        }
                        BenchCommand::SetEdgeModeB(b) => {
                            edge_mode_b = b;
                            edge_front.set_rf_mode(b);
                            edge_nadir.set_rf_mode(b);
                        }
                        BenchCommand::SetCamConfig { cam_id, width, height, fps, quality } => {
                            if cam_id == 1 {
                                edge_nadir.set_cam_config(width, height, fps, quality);
                            } else {
                                edge_front.set_cam_config(width, height, fps, quality);
                            }
                        }
                        BenchCommand::ScanRpiLan => {
                            spawn_lan_rpi_scan(
                                Arc::clone(&mdns_ip_slot),
                                Arc::clone(&lan_scan_results),
                                Arc::clone(&lan_active_worker),
                                cam1_port,
                                cam2_port,
                            );
                            last_hello_tx = Instant::now() - Duration::from_secs(5);
                            last_unicast_sweep = Instant::now() - Duration::from_secs(10);
                        }
                        BenchCommand::UploadMission(wps) => {
                            let _ = mav_udp.send_mission_upload(mode, &wps);
                        }
                        BenchCommand::RebootFc => {
                            let _ = mav_udp.send_reboot_fc(mode);
                        }
                        BenchCommand::SetLinkMode(lm) => {
                            mav_udp.set_link_mode(lm);
                        }
                        BenchCommand::SetRateProfile(rp) => {
                            mav_udp.set_rate_profile(rp);
                        }
                        BenchCommand::SetUdpRemote(port, rem) => {
                            rpi_discovery_host = rem.clone().unwrap_or_else(|| "auto".to_string());
                            mav_udp.set_udp_config(port, rem);
                            last_hello_tx = Instant::now() - Duration::from_secs(5);
                        }
                        BenchCommand::RefreshSerialPorts => {
                            mav_udp.refresh_ports();
                        }
                        BenchCommand::SetOperatingMode(req_mode) => {
                            if req_mode == OperatingMode::BenchAndPitStop && telem.armed {
                                mode = OperatingMode::CompetitionReadOnly;
                            } else {
                                mode = req_mode;
                            }
                        }
                        BenchCommand::RequestReadonlyParams => {
                            mav_udp.send_readonly_param_sync();
                        }
                        BenchCommand::RequestLogList => {
                            mav_udp.request_log_list();
                        }
                        BenchCommand::DownloadFcLog(id, out_dir) => {
                            mav_udp.start_log_download(id, &out_dir);
                        }
                        BenchCommand::CancelLogDownload => {
                            mav_udp.cancel_log_download();
                        }
                        BenchCommand::EraseFcLogs => {
                            let _ = mav_udp.erase_all_fc_logs(mode);
                        }
                        BenchCommand::StartAccelCal(simple_level) => {
                            let _ = mav_udp.send_accel_cal_start(mode, simple_level);
                        }
                        BenchCommand::ConfirmAccelPose(pos) => {
                            let _ = mav_udp.send_accel_cal_pos(mode, pos);
                        }
                        BenchCommand::MagCalCmd(action) => {
                            let _ = mav_udp.send_mag_cal_cmd(mode, action);
                        }
                        BenchCommand::RequestNamedParams(names) => {
                            let refs: Vec<&str> = names.iter().map(|s| s.as_str()).collect();
                            mav_udp.send_param_request_read(&refs);
                        }
                        BenchCommand::PingLora => {
                            let _ = lora_cmd_tx.send(LoraThreadCmd::Ping);
                        }
                        BenchCommand::RescanLora => {
                            let _ = lora_cmd_tx.send(LoraThreadCmd::Rescan);
                        }
                        BenchCommand::SendLoraCmd(s) => {
                            let _ = lora_cmd_tx.send(LoraThreadCmd::Send(s.clone()));
                        }
                        BenchCommand::SafeKillFc => {
                            mav_udp.trigger_safe_land_kill();
                        }
                        BenchCommand::HardKillFc => {
                            mav_udp.send_hard_kill_fc();
                        }
                        BenchCommand::SetVideoSourceMode(sm) => {
                            source_mode = sm;
                        }
                    }
                }
                if !auto_pid_requested && mav_udp.packets_rx > 0 {
                    auto_pid_requested = true;
                    mav_udp.send_param_request_read(&[
                        "ATC_RAT_RLL_P",
                        "ATC_RAT_RLL_I",
                        "ATC_RAT_RLL_D",
                        "ATC_RAT_RLL_FLTD",
                        "ATC_RAT_PIT_P",
                        "ATC_RAT_PIT_I",
                        "ATC_RAT_PIT_D",
                        "ATC_RAT_PIT_FLTD",
                        "ATC_RAT_YAW_P",
                        "ATC_RAT_YAW_I",
                        "ATC_RAT_YAW_D",
                        "ATC_RAT_YAW_FLTE",
                        "ATC_ANG_RLL_P",
                        "ATC_ANG_PIT_P",
                        "ATC_ANG_YAW_P",
                        "GCS_PID_MASK",
                        "FLTMODE1",
                        "FLTMODE2",
                        "FLTMODE3",
                        "FLTMODE4",
                        "FLTMODE5",
                        "FLTMODE6",
                        "RC5_OPTION",
                        "RC6_OPTION",
                        "RC7_OPTION",
                        "RC8_OPTION",
                        "BARO_PROBE_EXT",
                        "BARO_EXT_BUS",
                        "BARO_PRIMARY",
                        "SCR_ENABLE",
                    ]);
                }
                if telem.armed && mode != OperatingMode::CompetitionReadOnly {
                    mode = OperatingMode::CompetitionReadOnly;
                }
                if last_hello_tx.elapsed() >= Duration::from_secs(2) {
                    last_hello_tx = Instant::now();
                    let cam1_offline =
                        edge_front.latest_frame.lock().ok().map(|g| g.is_none()).unwrap_or(true);
                    let do_sweep = cam1_offline && last_unicast_sweep.elapsed() >= Duration::from_secs(6);
                    if do_sweep {
                        last_unicast_sweep = Instant::now();
                    }
                    let mdns_ip = mdns_ip_slot.lock().ok().and_then(|g| g.clone());
                    dispatch_cam_hellos(
                        &edge_front,
                        &edge_nadir,
                        &mav_udp,
                        cam1_port,
                        cam2_port,
                        &rpi_discovery_host,
                        mdns_ip.as_deref(),
                        do_sweep,
                    );
                }
                if last_lan_scan.elapsed() >= Duration::from_secs(25) {
                    let both_offline =
                        edge_front.latest_frame.lock().ok().map(|g| g.is_none()).unwrap_or(true)
                            && edge_nadir.latest_frame.lock().ok().map(|g| g.is_none()).unwrap_or(true);
                    if both_offline && !lan_active_worker.load(Ordering::Acquire) {
                        last_lan_scan = Instant::now();
                        spawn_lan_rpi_scan(
                            Arc::clone(&mdns_ip_worker),
                            Arc::clone(&lan_results_worker),
                            Arc::clone(&lan_active_worker),
                            cam1_port,
                            cam2_port,
                        );
                    }
                }
                if !matches!(mav_udp.link_mode, LinkMode::Tcp { .. }) {
                    let peer_ip = edge_front
                        .last_peer
                        .lock()
                        .ok()
                        .and_then(|g| *g)
                        .map(|a| a.ip().to_string())
                        .or_else(|| mdns_ip_slot.lock().ok().and_then(|g| g.clone()));
                    if let Some(ref ip) = peer_ip {
                        if last_mav_udp_peer.as_deref() != Some(ip.as_str()) {
                            mav_udp.set_udp_config(0, Some(ip.clone()));
                            last_mav_udp_peer = Some(ip.clone());
                        }
                    }
                }
                if let Ok(lp) = lora_port_worker.lock() {
                    mav_udp.set_excluded_lora_ports(lp.clone());
                }
                {
                    let mut claimed = Vec::new();
                    if let Some(ref p) = mav_udp.active_serial_port {
                        claimed.push(p.clone());
                    }
                    if let Some(ref p) = mav_udp.probing_serial_port {
                        claimed.push(p.clone());
                    }
                    if let Ok(mut cg) = mav_claims_worker.lock() {
                        *cg = claimed;
                    }
                }
                if last_sys_poll.elapsed() >= Duration::from_secs(2) {
                    last_sys_poll = Instant::now();
                    sys_pwr = query_system_power();
                    panel_hz = query_display_refresh_hz();
                }

                // Redundant non-blocking RPi :14555 status poll (~2 Hz) alongside actual FC telemetry
                if let Some(ref rsock) = rpi_14555_sock {
                    let mut rx_buf = [0u8; 1024];
                    while let Ok((n, _peer)) = rsock.recv_from(&mut rx_buf) {
                        if let Ok(txt) = std::str::from_utf8(&rx_buf[..n]) {
                            if let Some((ks, rf_chip)) = parse_rpi_14555_state(txt) {
                                last_rpi_14555 = Some((ks, rf_chip, Instant::now()));
                            }
                        }
                    }
                    if last_14555_tx.elapsed() >= Duration::from_millis(480) {
                        last_14555_tx = Instant::now();
                        let target_ip = edge_front
                            .last_peer
                            .lock()
                            .ok()
                            .and_then(|g| *g)
                            .map(|a| a.ip().to_string())
                            .or_else(|| mdns_ip_slot.lock().ok().and_then(|g| g.clone()))
                            .or_else(|| last_persisted_ip.clone())
                            .or_else(|| {
                                (!cli_ref.remote_host.eq_ignore_ascii_case("auto"))
                                    .then_some(cli_ref.remote_host.clone())
                            })
                            .unwrap_or_else(|| "10.55.0.1".to_string());
                        let _ = rsock.send_to(br#"{"cmd":"STATUS"}"#, format!("{target_ip}:14555"));
                    }
                }

                let (mut lora, mut lora_usb_live, mut lora_devices, rf_hits) =
                    if let Ok(g) = latest_lora.lock() {
                        (g.interlock.clone(), g.usb_connected, g.devices.clone(), g.rf_hits.clone())
                    } else {
                        (LoraInterlockFrame::default(), false, Vec::new(), Vec::new())
                    };
                let mut kill_source_tag = if lora_usb_live { "USB" } else { "NONE" };
                if let Some(bridged) = mav_udp.fresh_mavlink_lora() {
                    let (band_lbl, wpc_ok) = gcs_lora_bridge::classify_band(bridged.freq_mhz);
                    if !lora_usb_live {
                        lora = bridged.clone();
                        lora_usb_live = true;
                        kill_source_tag = "MAVLink Telemetry";
                    } else {
                        if bridged.state == gcs_protocol::KillSwitchState::Triggered {
                            lora.state = gcs_protocol::KillSwitchState::Triggered;
                            lora.link_healthy = false;
                            kill_source_tag = "MAVLink Telemetry";
                        }
                        if (bridged.freq_mhz - 433.2).abs() < 2.0 && (lora.freq_mhz - 2412.0).abs() < 50.0 {
                            lora.freq_mhz = bridged.freq_mhz;
                        }
                    }
                    lora_devices.push(LoraDeviceSummary {
                        port_name: "Drone RX (Telemetry)".to_string(),
                        adapter_label: "MAVLink comp_id=191 (SiK/USB/UDP)".to_string(),
                        vid: None,
                        pid: None,
                        baud: 0,
                        module_type: gcs_protocol::LoraModuleType::IsdcEsp32Kill,
                        freq_mhz: bridged.freq_mhz,
                        band_label: band_lbl.to_string(),
                        wpc_compliant: wpc_ok,
                        rssi_dbm: bridged.rssi_dbm,
                        snr_db: bridged.snr_db,
                        state: bridged.state,
                        rx_frames: 1,
                        tx_frames: 0,
                        connected: true,
                        last_rx_age_ms: 0,
                    });
                }
                if let Some((r_state, ref r_chip, r_at)) = last_rpi_14555 {
                    if r_at.elapsed() < Duration::from_secs(3) {
                        if !lora_usb_live {
                            lora.state = r_state;
                            lora.freq_mhz = 433.2;
                            lora.link_healthy = r_state == gcs_protocol::KillSwitchState::ArmedOk;
                            lora_usb_live = true;
                            kill_source_tag = "RPi :14555 Redundancy";
                        } else if r_state == gcs_protocol::KillSwitchState::Triggered {
                            lora.state = gcs_protocol::KillSwitchState::Triggered;
                            lora.link_healthy = false;
                            kill_source_tag = "RPi :14555 Redundancy";
                        }
                        if !lora_devices.iter().any(|d| d.port_name.contains("RPi")) {
                            let (band_lbl, wpc_ok) = gcs_lora_bridge::classify_band(433.2);
                            lora_devices.push(LoraDeviceSummary {
                                port_name: "RPi :14555 Redundancy".to_string(),
                                adapter_label: r_chip.clone(),
                                vid: None,
                                pid: None,
                                baud: 0,
                                module_type: gcs_protocol::LoraModuleType::IsdcEsp32Kill,
                                freq_mhz: 433.2,
                                band_label: band_lbl.to_string(),
                                wpc_compliant: wpc_ok,
                                rssi_dbm: lora.rssi_dbm,
                                snr_db: lora.snr_db,
                                state: r_state,
                                rx_frames: 1,
                                tx_frames: 0,
                                connected: true,
                                last_rx_age_ms: r_at.elapsed().as_millis() as u64,
                            });
                        }
                    }
                }

                // Trigger safe-kill banner + FC Safe Land fallback from telemetry / RPi redundancy / RF kill (zero laptop Spotter requirement)
                let kill_now = (lora_usb_live && lora.state == gcs_protocol::KillSwitchState::Triggered)
                    || telem.fc_kill_active;
                if kill_now && !prev_lora_kill_triggered {
                    prev_lora_kill_triggered = true;
                    mav_udp.trigger_safe_land_kill();
                } else if !kill_now && prev_lora_kill_triggered {
                    prev_lora_kill_triggered = false;
                    mav_udp.cancel_safe_kill();
                }

                let (gpu_name, gpu_tier) = gpu_slot_worker
                    .lock()
                    .map(|g| g.clone())
                    .unwrap_or_else(|_| ("WGPU".to_string(), GpuTier::DirectML));

                let mut active_links = Vec::new();
                if mav_udp.udp_packets_rx > 0 {
                    active_links.push(format!("MAVLink UDP :{}", mav_udp.udp_bind_port));
                }
                if let Some(ref sp) = mav_udp.active_serial_port {
                    let b = mav_udp.active_serial_baud.unwrap_or(57_600);
                    active_links.push(format!("MAVLink {} @ {}", sp, b));
                } else if matches!(mav_udp.link_mode, LinkMode::Tcp { .. }) && mav_udp.stream_packets_rx > 0 {
                    active_links.push(mav_udp.active_link_label.clone());
                }
                if edge_front.packets_rx.load(std::sync::atomic::Ordering::Relaxed) > 0 {
                    active_links.push("Front Cam :5600".to_string());
                }
                if edge_nadir.packets_rx.load(std::sync::atomic::Ordering::Relaxed) > 0 {
                    active_links.push("Nadir Cam :5601".to_string());
                }
                if lora_usb_live {
                    active_links.push(format!("Kill {:.1}MHz ({})", lora.freq_mhz, kill_source_tag));
                }

                let local_node = NodeCapabilityBeacon {
                    node_id: local_node_id,
                    hostname: "ISDC-PILOT".to_string(),
                    gpu_tier,
                    gpu_name,
                    free_vram_mb: 0,
                    gpu_util_pct: 0,
                    cpu_util_pct: 0,
                    ac_power: sys_pwr.ac_power,
                    battery_pct: sys_pwr.battery_pct,
                    battery_saver: sys_pwr.battery_saver,
                    power_profile,
                    panel_hz,
                    has_lora_usb: lora_usb_live,
                    has_bench_hid: cli.bench_mode,
                    is_pilot_pinned: true,
                    active_links,
                };

                mav_udp.poll_into(&mut telem);

                let fresh_window = Duration::from_millis(2200);
                let vrx_frame = usb_vrx.fresh_frame(fresh_window);
                let vrx_dev_name = usb_vrx.active_device_label();
                let front_frame = edge_front.fresh_frame(fresh_window);
                let nadir_frame = edge_nadir.fresh_frame(fresh_window);

                let (cam1_label, cam1_frame, cam2_label, cam2_frame) = select_cam_feeds(
                    source_mode,
                    swapped,
                    vrx_frame,
                    vrx_dev_name.as_deref(),
                    front_frame,
                    nadir_frame,
                );

                if let Some(ref f) = cam1_frame {
                    if f.seq != c1_last_seq {
                        c1_last_seq = f.seq;
                        c1_frames_win += 1;
                    }
                }
                if let Some(ref f) = cam2_frame {
                    if f.seq != c2_last_seq {
                        c2_last_seq = f.seq;
                        c2_frames_win += 1;
                    }
                }
                let cam_dt = cam_fps_tick.elapsed().as_secs_f32();
                if cam_dt >= 1.0 {
                    cam1_fps = c1_frames_win as f32 / cam_dt;
                    cam2_fps = c2_frames_win as f32 / cam_dt;
                    c1_frames_win = 0;
                    c2_frames_win = 0;
                    cam_fps_tick = Instant::now();
                }

                let mut merged_boxes = Vec::new();
                let mut inf_ms = 0.0f32;
                if let Ok(g) = edge_front.latest_boxes.lock() {
                    if let Some((ref eb, ts)) = *g {
                        if ts.elapsed().as_secs_f32() < 1.2 {
                            merged_boxes.extend(eb.boxes.iter().cloned());
                            inf_ms = eb.inference_ms;
                        }
                    }
                }
                if let Ok(g) = edge_nadir.latest_boxes.lock() {
                    if let Some((ref eb, ts)) = *g {
                        if ts.elapsed().as_secs_f32() < 1.2 {
                            merged_boxes.extend(eb.boxes.iter().cloned());
                            inf_ms = inf_ms.max(eb.inference_ms);
                        }
                    }
                }
                let detections = DetectionBoxSet { frame_id, inference_ms: inf_ms, boxes: merged_boxes };

                let nodes = vec![local_node];
                let assignments = compute_assignments(&nodes, local_node_id);

                if mav_udp.packets_rx != cached_mav_pkts {
                    cached_mav_pkts = mav_udp.packets_rx;
                    let mut stats: Vec<_> = mav_udp.msg_stats.values().cloned().collect();
                    stats.sort_by(|a, b| a.name.cmp(&b.name));
                    cached_mav_stats = Arc::new(stats);
                    cached_telem_hist = Arc::new(mav_udp.history.iter().copied().collect());
                }
                if mav_udp.param_sync_rev != cached_param_rev || mav_udp.params.len() != cached_param_len {
                    cached_param_rev = mav_udp.param_sync_rev;
                    cached_param_len = mav_udp.params.len();
                    cached_fc_params = Arc::new(mav_udp.params.clone());
                }
                if mav_udp.fc_alert_history.len() != cached_alert_len {
                    cached_alert_len = mav_udp.fc_alert_history.len();
                    cached_fc_alerts = Arc::new(mav_udp.fc_alert_history.iter().cloned().collect());
                }
                if mav_udp.pid_history.len() != cached_pid_len {
                    cached_pid_len = mav_udp.pid_history.len();
                    cached_pid_hist = Arc::new(mav_udp.pid_history.iter().copied().collect());
                }
                if mav_udp.detected_ports.len() != cached_ports_len {
                    cached_ports_len = mav_udp.detected_ports.len();
                    cached_det_ports = Arc::new(mav_udp.detected_ports.clone());
                }
                let (lan_cands_vec, lan_scan_status) = lan_scan_results
                    .lock()
                    .map(|g| (g.0.clone(), g.1.clone()))
                    .unwrap_or_else(|_| (Vec::new(), None));
                if lan_cands_vec.len() != cached_lan_len {
                    cached_lan_len = lan_cands_vec.len();
                    cached_lan_cands = Arc::new(lan_cands_vec);
                }
                let mav_msg_stats = Arc::clone(&cached_mav_stats);
                let telem_history = Arc::clone(&cached_telem_hist);
                let fc_params = Arc::clone(&cached_fc_params);
                let fc_alerts = Arc::clone(&cached_fc_alerts);
                let pid_history = Arc::clone(&cached_pid_hist);
                let detected_ports = Arc::clone(&cached_det_ports);
                let lan_candidates = Arc::clone(&cached_lan_cands);

                let any_cam_live = cam1_frame.is_some() || cam2_frame.is_some();
                buf_tx.write(HudSnapshot {
                    telemetry: telem.clone(),
                    detections,
                    lora,
                    lora_usb_connected: lora_usb_live,
                    lora_devices,
                    rf_hits,
                    nodes,
                    assignments,
                    mode,
                    local_power_profile: power_profile,
                    panel_hz,
                    peer_lost_banner: None,
                    cam1_label,
                    cam2_label,
                    cam1_frame,
                    cam2_frame,
                    rc_channels: mav_udp.rc_channels,
                    mavlink_packets: mav_udp.packets_rx,
                    fc_params,
                    fc_statustext: mav_udp.last_statustext.clone(),
                    servo_outputs: mav_udp.servo_outputs,
                    vibe_xyz: mav_udp.vibe_xyz,
                    vibe_clipping: mav_udp.vibe_clipping,
                    ekf_pos_var: mav_udp.ekf_pos_var,
                    ekf_vel_var: mav_udp.ekf_vel_var,
                    ekf_compass_var: mav_udp.ekf_compass_var,
                    mav_msg_stats,
                    telem_history,
                    edge_mode_b,
                    wind: mav_udp.wind,
                    baro1_press_temp: mav_udp.baro1_press_temp,
                    baro2_press_temp: mav_udp.baro2_press_temp,
                    bme_chip_id: mav_udp.bme_chip_id,
                    mavftp_status: mav_udp.ftp_status.clone(),
                    r_int_ohm: mav_udp.r_int_ohm,
                    link_latency_ms: mav_udp.link_latency_ms,
                    rangefinder_m: mav_udp.rangefinder_m,
                    multi_pos: mav_udp.multi_pos.clone(),
                    adsb_targets: mav_udp.adsb_targets.clone(),
                    mp_param_meta: mp_meta_slot.lock().ok().and_then(|g| g.clone()),
                    cam1_fps,
                    cam2_fps,
                    active_link_label: mav_udp.active_link_label.clone(),
                    link_error: mav_udp.link_error.clone(),
                    detected_ports,
                    radio_health: mav_udp.radio_health,
                    rate_profile: mav_udp.rate_profile,
                    udp_packets_rx: mav_udp.udp_packets_rx,
                    stream_packets_rx: mav_udp.stream_packets_rx,
                    active_serial_baud: mav_udp.active_serial_baud,
                    param_total_count: mav_udp.param_total_count,
                    param_sync_rev: mav_udp.param_sync_rev,
                    param_sync_in_progress: mav_udp.param_sync_in_progress,
                    last_command_ack: mav_udp.last_command_ack.clone(),
                    fc_logs: mav_udp.fc_logs.clone(),
                    log_dl_status: mav_udp.log_dl_status.clone(),
                    mag_cal: mav_udp.mag_cal.clone(),
                    pid_history,
                    fc_alerts,
                    rpi_temp_c: mav_udp.rpi_temp_c,
                    rpi_throttled: mav_udp.rpi_throttled,
                    rpi_peer_ip: {
                        let peer_ip = edge_front
                            .last_peer
                            .lock()
                            .ok()
                            .and_then(|g| *g)
                            .map(|a| a.ip().to_string())
                            .or_else(|| mdns_ip_slot.lock().ok().and_then(|g| g.clone()));
                        if let Some(ref ip) = peer_ip {
                            if last_persisted_ip.as_deref() != Some(ip.as_str()) {
                                write_cached_rpi_ip(ip);
                                last_persisted_ip = Some(ip.clone());
                            }
                        }
                        peer_ip
                    },
                    cam1_caps: edge_front.latest_caps.lock().ok().and_then(|g| g.clone()),
                    cam2_caps: edge_nadir.latest_caps.lock().ok().and_then(|g| g.clone()),
                    vrx_device_name: vrx_dev_name,
                    lan_candidates,
                    lan_scan_status,
                });
                frame_id += 1;
                let loop_sleep_ms = if telem.telemetry_live || any_cam_live { 16 } else { 30 };
                std::thread::sleep(Duration::from_millis(loop_sleep_ms));
            }
        })
        .ok();

    let title = format!("ISDC 2027 Tactical GCS v{}", env!("CARGO_PKG_VERSION"));
    let gpu_slot_ui = Arc::clone(&gpu_info_slot);
    eframe::run_native(
        &title,
        native_options,
        Box::new(move |cc| {
            if let Some(rs) = cc.wgpu_render_state.as_ref() {
                let info = rs.adapter.get_info();
                let tier = match info.vendor {
                    0x10de => GpuTier::Cuda,
                    _ => GpuTier::DirectML,
                };
                if let Ok(mut g) = gpu_slot_ui.lock() {
                    *g = (format!("{} ({:?})", info.name, info.backend), tier);
                }
            }
            Ok(Box::new(GcsApp::new(cc, buf_rx, pwr_tx, swap_tx, bench_tx, hud_active)))
        }),
    )
}

#[cfg(test)]
mod tests {
    use super::*;

    fn mk_frame(seq: u64) -> Arc<LiveFrame> {
        Arc::new(LiveFrame { width: 640, height: 480, rgba: vec![0; 640 * 480 * 4], seq })
    }

    #[test]
    fn select_cam_feeds_prefers_usb_vrx_and_falls_back_to_rpi() {
        let vrx = mk_frame(1);
        let rpi = mk_frame(2);
        let (l1, f1, l2, f2) = select_cam_feeds(
            VideoSourceMode::AutoVrxPrimary,
            false,
            Some(Arc::clone(&vrx)),
            Some("USB2.0 PC CAMERA"),
            Some(Arc::clone(&rpi)),
            None,
        );
        assert!(l1.contains("USB2.0 PC CAMERA"));
        assert_eq!(f1.unwrap().seq, 1);
        assert!(l2.contains("RPi CAM"));
        assert_eq!(f2.unwrap().seq, 2);

        let (fl1, ff1, _, ff2) = select_cam_feeds(
            VideoSourceMode::AutoVrxPrimary,
            false,
            None,
            None,
            Some(Arc::clone(&rpi)),
            None,
        );
        assert!(fl1.contains("RPi FPV"));
        assert_eq!(ff1.unwrap().seq, 2);
        assert!(ff2.is_none());
    }
}
