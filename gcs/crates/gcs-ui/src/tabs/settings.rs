use crate::widgets::bento_card;
use crate::{collect_active_errors, default_cam_modes, theme, BenchCommand, GcsApp, HudSnapshot};
use eframe::egui;
use gcs_autopilot::{is_valid_baud, LinkMode, StreamRateProfile, STANDARD_BAUDS};
use gcs_protocol::CameraViewMode;
use gcs_vision::recorder::{AtmoLogMode, CaptureCamTarget, PhotoFormat, VideoFormat};
use std::path::PathBuf;
use std::time::Duration;

impl GcsApp {
    pub(crate) fn render_settings_tab(&mut self, ctx: &egui::Context, snap: &HudSnapshot, tab_t: f32) {
        if self.link_selected_port.is_empty() {
            if let Some(first) = snap.detected_ports.first() {
                self.link_selected_port = first.port_name.clone();
            }
        }
        egui::CentralPanel::default()
                    .frame(egui::Frame::none().fill(theme::BG_CANVAS).inner_margin(14.0))
                    .show(ctx, |ui| {
                        ui.set_opacity(tab_t.clamp(0.15, 1.0));
                        egui::ScrollArea::vertical().show(ui, |ui| {
                        ui.columns(2, |cols| {
                            bento_card().show(&mut cols[0], |ui| {
                                ui.heading("Drone Telemetry & RPi Link");
                                ui.add_space(4.0);
                                let link_col = if snap.mavlink_packets > 0 {
                                    theme::SEMANTIC_SAFE
                                } else {
                                    theme::SEMANTIC_WARN
                                };
                                ui.colored_label(
                                    link_col,
                                    format!(
                                        "{} • {} rx (UDP:{} Stream:{})",
                                        snap.active_link_label,
                                        snap.mavlink_packets,
                                        snap.udp_packets_rx,
                                        snap.stream_packets_rx
                                    ),
                                );
                                if let Some(ref err) = snap.link_error {
                                    ui.colored_label(theme::SEMANTIC_WARN, format!("Diag: {}", err));
                                }
                                if snap.radio_health.rx_count > 0 {
                                    ui.colored_label(
                                        theme::ACCENT_CYAN,
                                        format!(
                                            "SiK RADIO_STATUS: RSSI={} Rem={} Noise={}/{} TxBuf={}% Err={}",
                                            snap.radio_health.rssi,
                                            snap.radio_health.remrssi,
                                            snap.radio_health.noise,
                                            snap.radio_health.remnoise,
                                            snap.radio_health.txbuf_pct,
                                            snap.radio_health.rxerrors
                                        ),
                                    );
                                }
                                ui.add_space(4.0);

                                // One-click quick presets
                                ui.horizontal_wrapped(|ui| {
                                    if ui.button("AUTO (Plug & Play)").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Auto));
                                    }
                                    if ui.button("SiK 57600").clicked() {
                                        if !self.link_selected_port.is_empty() {
                                            let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Serial {
                                                port: self.link_selected_port.clone(),
                                                baud: Some(57_600),
                                            }));
                                        }
                                    }
                                    if ui.button("USB / SiK 115200").clicked() {
                                        if !self.link_selected_port.is_empty() {
                                            let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Serial {
                                                port: self.link_selected_port.clone(),
                                                baud: Some(115_200),
                                            }));
                                        }
                                    }
                                    if ui.button("RPi/TELEM2 921600").clicked() {
                                        if !self.link_selected_port.is_empty() {
                                            let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Serial {
                                                port: self.link_selected_port.clone(),
                                                baud: Some(921_600),
                                            }));
                                        }
                                    }
                                    if ui.button("UDP Only").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::UdpOnly));
                                    }
                                    if ui.button("LAN / Hotspot RPi").clicked() {
                                        self.link_rpi_host_buf = "auto".to_string();
                                        let port = self.link_udp_port_buf.trim().parse::<u16>().unwrap_or(14550);
                                        let _ = self.bench_tx.send(BenchCommand::SetUdpRemote(port, None));
                                        let _ = self.bench_tx.send(BenchCommand::ScanRpiLan);
                                    }
                                    if ui.button("USB-C OTG (10.55.0.1)").clicked() {
                                        self.link_rpi_host_buf = "10.55.0.1".to_string();
                                        let port = self.link_udp_port_buf.trim().parse::<u16>().unwrap_or(14550);
                                        let _ = self.bench_tx.send(BenchCommand::SetUdpRemote(port, Some("10.55.0.1".to_string())));
                                    }
                                    if ui.button("Scan LAN").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::ScanRpiLan);
                                    }
                                });

                                ui.add_space(4.0);
                                // Serial Port & Baud controls
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("COM/USB:");
                                    let selected_lbl = snap
                                        .detected_ports
                                        .iter()
                                        .find(|p| p.port_name == self.link_selected_port)
                                        .map(|p| p.label.as_str())
                                        .unwrap_or(if self.link_selected_port.is_empty() {
                                            "None detected"
                                        } else {
                                            self.link_selected_port.as_str()
                                        });
                                    egui::ComboBox::from_id_salt("serial_port_combo")
                                        .selected_text(selected_lbl)
                                        .width(190.0)
                                        .show_ui(ui, |ui| {
                                            for p in snap.detected_ports.iter() {
                                                ui.selectable_value(
                                                    &mut self.link_selected_port,
                                                    p.port_name.clone(),
                                                    &p.label,
                                                );
                                            }
                                        });
                                    if ui.button("Refresh").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::RefreshSerialPorts);
                                    }
                                });

                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Baud:");
                                    let baud_label = if self.link_baud_idx == 0 {
                                        "Auto Baud".to_string()
                                    } else {
                                        STANDARD_BAUDS
                                            .get(self.link_baud_idx - 1)
                                            .map(|b| b.to_string())
                                            .unwrap_or_else(|| "57600".to_string())
                                    };
                                    egui::ComboBox::from_id_salt("baud_combo")
                                        .selected_text(baud_label)
                                        .width(96.0)
                                        .show_ui(ui, |ui| {
                                            ui.selectable_value(&mut self.link_baud_idx, 0, "Auto Baud");
                                            for (i, &b) in STANDARD_BAUDS.iter().enumerate() {
                                                ui.selectable_value(&mut self.link_baud_idx, i + 1, format!("{}", b));
                                            }
                                        });
                                    ui.add(
                                        egui::TextEdit::singleline(&mut self.link_custom_baud_buf)
                                            .desired_width(68.0)
                                            .hint_text("Custom"),
                                    );
                                    if ui.button("Connect Serial").clicked() && !self.link_selected_port.is_empty() {
                                        let custom_baud = self.link_custom_baud_buf.trim().parse::<u32>().ok().filter(|&b| is_valid_baud(b));
                                        let baud = custom_baud.or_else(|| {
                                            if self.link_baud_idx == 0 {
                                                None
                                            } else {
                                                STANDARD_BAUDS.get(self.link_baud_idx - 1).copied()
                                            }
                                        });
                                        let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Serial {
                                            port: self.link_selected_port.clone(),
                                            baud,
                                        }));
                                    }
                                });

                                // TCP & UDP / RPi discovery controls
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("TCP (Pi/Router):");
                                    ui.add(egui::TextEdit::singleline(&mut self.link_tcp_addr_buf).desired_width(155.0));
                                    if ui.button("Connect TCP").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetLinkMode(LinkMode::Tcp {
                                            addr: self.link_tcp_addr_buf.trim().to_string(),
                                        }));
                                    }
                                });

                                ui.horizontal_wrapped(|ui| {
                                    ui.label("UDP Port:");
                                    ui.add(egui::TextEdit::singleline(&mut self.link_udp_port_buf).desired_width(54.0));
                                    ui.label("RPi Host:");
                                    ui.add(egui::TextEdit::singleline(&mut self.link_rpi_host_buf).desired_width(110.0).hint_text("auto or IP"));
                                    if ui.button("Apply Net").clicked() {
                                        let port = self.link_udp_port_buf.trim().parse::<u16>().unwrap_or(14550);
                                        self.mavlink_port = port;
                                        let rem = self.link_rpi_host_buf.trim().to_string();
                                        let rem_opt = if rem.is_empty() || rem.eq_ignore_ascii_case("auto") {
                                            None
                                        } else {
                                            Some(rem)
                                        };
                                        let _ = self.bench_tx.send(BenchCommand::SetUdpRemote(port, rem_opt));
                                    }
                                });
                                if let Some(ref peer) = snap.rpi_peer_ip {
                                    ui.colored_label(theme::ACCENT_CYAN, format!("Active RPi Peer: {peer}"));
                                }
                                if snap.rpi_temp_c.is_some() || snap.rpi_throttled.is_some() {
                                    let t_str = snap.rpi_temp_c.map(|t| format!("{t:.1}°C")).unwrap_or_else(|| "--".to_string());
                                    let th = snap.rpi_throttled.unwrap_or(0);
                                    let col = if (th & 0xF) != 0 { theme::SEMANTIC_CRIT } else if th != 0 { theme::SEMANTIC_WARN } else { theme::ACCENT_LIME };
                                    ui.colored_label(col, format!("RPi 5 Health: CPU {t_str} | throttled=0x{th:X}"));
                                }
                                if let Some(ref ls) = snap.lan_scan_status {
                                    ui.small(ls);
                                }
                                if !snap.lan_candidates.is_empty() {
                                    ui.horizontal_wrapped(|ui| {
                                        ui.label("LAN Hosts:");
                                        for ip in snap.lan_candidates.iter() {
                                            let clean_ip = ip.split_whitespace().next().unwrap_or(ip.as_str()).to_string();
                                            if ui.button(format!("Use {ip}")).clicked() {
                                                self.link_rpi_host_buf = clean_ip.clone();
                                                let port = self.link_udp_port_buf.trim().parse::<u16>().unwrap_or(14550);
                                                let _ = self.bench_tx.send(BenchCommand::SetUdpRemote(port, Some(clean_ip)));
                                            }
                                        }
                                    });
                                }

                                // Telemetry stream rate profile
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Stream Rate:");
                                    for (prof, lbl) in [
                                        (StreamRateProfile::AutoRate, "Auto"),
                                        (StreamRateProfile::SikSafe, "SiK 5Hz"),
                                        (StreamRateProfile::FullRate, "Full 15Hz"),
                                        (StreamRateProfile::LowBw, "Low 2Hz"),
                                        (StreamRateProfile::SilentRxOnly, "Silent RX"),
                                    ] {
                                        if ui.selectable_label(snap.rate_profile == prof, lbl).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SetRateProfile(prof));
                                        }
                                    }
                                });

                                ui.separator();
                                ui.heading("Vision, VRX & Edge RPi Link");
                                ui.add_space(4.0);
                                let (src_w, src_h) = snap.cam1_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((640, 480));
                                let vrx_txt = snap
                                    .vrx_device_name
                                    .as_deref()
                                    .map(|d| format!(" • VRX: {d}"))
                                    .unwrap_or_default();
                                ui.colored_label(
                                    theme::ACCENT_LIME,
                                    format!(
                                        "{}: {}×{} @ {:.0}fps{}{}",
                                        snap.cam1_label,
                                        src_w,
                                        src_h,
                                        snap.cam1_fps,
                                        vrx_txt,
                                        snap.cam1_caps.as_ref().map(|c| format!(" ({})", c.name)).unwrap_or_default()
                                    ),
                                );
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Feed Source:");
                                    for sm in [
                                        gcs_vision::VideoSourceMode::AutoVrxPrimary,
                                        gcs_vision::VideoSourceMode::AutoRpiPrimary,
                                        gcs_vision::VideoSourceMode::UsbVrxOnly,
                                        gcs_vision::VideoSourceMode::RpiUdpOnly,
                                    ] {
                                        if ui.selectable_value(&mut self.video_source_mode, sm, sm.label()).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SetVideoSourceMode(sm));
                                        }
                                    }
                                });
                                ui.horizontal_wrapped(|ui| {
                                    ui.checkbox(&mut self.fit_to_screen, "Fit to Screen (Fill Viewport)");
                                    ui.checkbox(&mut self.cam1_rot180, "Flip Cam 1 (180°)");
                                    ui.checkbox(&mut self.cam2_rot180, "Flip Cam 2 (180°)");
                                });
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("Cam Layout:");
                                    for (vm, lbl) in [
                                        (CameraViewMode::AutoHideAbsent, "Auto (Hide CAM 2 if offline)"),
                                        (CameraViewMode::SingleCam1Focus, "1-Cam Focus"),
                                        (CameraViewMode::DualAlways, "Dual"),
                                    ] {
                                        ui.selectable_value(&mut self.cam_view_mode, vm, lbl);
                                    }
                                });
                                let modes = snap
                                    .cam1_caps
                                    .as_ref()
                                    .filter(|c| !c.modes.is_empty())
                                    .map(|c| c.modes.clone())
                                    .unwrap_or_else(default_cam_modes);
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("RPi Res:");
                                    egui::ComboBox::from_id_salt("rpi_res_combo")
                                        .selected_text(format!("{}×{}", self.cam_req_width, self.cam_req_height))
                                        .width(120.0)
                                        .show_ui(ui, |ui| {
                                            for m in &modes {
                                                let lbl = format!("{}×{} (max {:.0}fps)", m.width, m.height, m.max_fps);
                                                if ui
                                                    .selectable_label(
                                                        self.cam_req_width == m.width && self.cam_req_height == m.height,
                                                        lbl,
                                                    )
                                                    .clicked()
                                                {
                                                    self.cam_req_width = m.width;
                                                    self.cam_req_height = m.height;
                                                    self.cam_req_fps = self.cam_req_fps.min(m.max_fps);
                                                }
                                            }
                                        });
                                    ui.add(egui::Slider::new(&mut self.cam_req_fps, 2.0..=30.0).text("FPS"));
                                    ui.add(egui::Slider::new(&mut self.cam_req_quality, 25..=90).text("Qual"));
                                    if ui.button("Apply Live").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetCamConfig {
                                            cam_id: 0,
                                            width: self.cam_req_width,
                                            height: self.cam_req_height,
                                            fps: self.cam_req_fps,
                                            quality: self.cam_req_quality,
                                        });
                                    }
                                });
                                ui.horizontal_wrapped(|ui| {
                                    for (lbl, pw, ph, pfps, pq) in [
                                        ("Low BW 640×480@10", 640u32, 480u32, 10.0f32, 45u8),
                                        ("Balanced 640×480@15", 640, 480, 15.0, 55),
                                        ("HD 1280×720@15", 1280, 720, 15.0, 60),
                                        ("Full HD 1920×1080@10", 1920, 1080, 10.0, 60),
                                    ] {
                                        if ui.button(lbl).clicked() {
                                            self.cam_req_width = pw;
                                            self.cam_req_height = ph;
                                            self.cam_req_fps = pfps;
                                            self.cam_req_quality = pq;
                                            let _ = self.bench_tx.send(BenchCommand::SetCamConfig {
                                                cam_id: 0,
                                                width: pw,
                                                height: ph,
                                                fps: pfps,
                                                quality: pq,
                                            });
                                        }
                                    }
                                });
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut self.auto_wb_enabled, "Neutral Auto WB");
                                    ui.checkbox(&mut self.reflex_enabled, "Immediate Pacing (0ms)");
                                    ui.checkbox(&mut self.auto_record_video, "Auto-Record Video (H.264 MP4)");
                                });
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut self.invert_hud_roll, "Invert HUD Roll");
                                    ui.checkbox(&mut self.invert_hud_pitch, "Invert HUD Pitch");
                                });
                                ui.add(egui::Slider::new(&mut self.vision_cfg.loupe_zoom, 2.0..=6.0).text("Target Loupe Zoom (x)"));
                                ui.horizontal(|ui| {
                                    if ui.selectable_value(&mut self.edge_mode_b, false, "Mode A: Full Video").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetEdgeModeB(false));
                                    }
                                    if ui.selectable_value(&mut self.edge_mode_b, true, "Mode B: Onboard INT8 AI (<5 KB/s)").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SetEdgeModeB(true));
                                    }
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Recording Output:");
                                    ui.text_edit_singleline(&mut self.output_dir);
                                    if ui.button("Open Folder").clicked() {
                                        let dir = PathBuf::from(&self.output_dir);
                                        let _ = std::fs::create_dir_all(&dir);
                                        let abs = std::fs::canonicalize(&dir)
                                            .map(|p| {
                                                let s = p.to_string_lossy();
                                                PathBuf::from(s.strip_prefix(r"\\?\").unwrap_or(&s))
                                            })
                                            .unwrap_or(dir);
                                        #[cfg(windows)]
                                        let _ = std::process::Command::new("explorer")
                                            .arg(&abs)
                                            .spawn();
                                        #[cfg(not(windows))]
                                        let _ = std::process::Command::new("xdg-open")
                                            .arg(&abs)
                                            .spawn();
                                    }
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Capture Cams:");
                                    for tgt in [
                                        CaptureCamTarget::Both,
                                        CaptureCamTarget::Cam1Only,
                                        CaptureCamTarget::Cam2Only,
                                    ] {
                                        ui.selectable_value(
                                            &mut self.capture_cam_target,
                                            tgt,
                                            tgt.label(),
                                        );
                                    }
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Photo Format (SNAP):");
                                    for fmt in [PhotoFormat::Jpg, PhotoFormat::Png] {
                                        ui.selectable_value(
                                            &mut self.photo_format,
                                            fmt,
                                            fmt.label(),
                                        );
                                    }
                                });
                                ui.horizontal(|ui| {
                                    ui.label("Video Format (REC):");
                                    for fmt in [
                                        VideoFormat::AviMjpeg,
                                        VideoFormat::Mp4Ffmpeg,
                                        VideoFormat::TelemetryOnly,
                                    ] {
                                        ui.selectable_value(
                                            &mut self.video_format,
                                            fmt,
                                            fmt.label(),
                                        );
                                    }
                                });
                                let resolved = std::fs::canonicalize(&self.output_dir)
                                    .map(|p| {
                                        let s = p.to_string_lossy();
                                        s.strip_prefix(r"\\?\").unwrap_or(&s).to_string()
                                    })
                                    .unwrap_or_else(|_| self.output_dir.clone());
                                ui.colored_label(
                                    theme::TEXT_MUTED,
                                    format!(
                                        "Photos: {resolved}{}snaps | Video: {resolved}{}videos",
                                        std::path::MAIN_SEPARATOR,
                                        std::path::MAIN_SEPARATOR,
                                    ),
                                );
                                ui.separator();
                                ui.horizontal_wrapped(|ui| {
                                    ui.label("BME280 CSV Log (2 Hz):");
                                    for lm in [
                                        AtmoLogMode::RcCh5,
                                        AtmoLogMode::RcCh7,
                                        AtmoLogMode::RcCh6,
                                        AtmoLogMode::RcCh8,
                                        AtmoLogMode::RcCh9,
                                        AtmoLogMode::AlwaysOn,
                                        AtmoLogMode::Off,
                                    ] {
                                        ui.selectable_value(&mut self.atmo_log_mode, lm, lm.label());
                                    }
                                });
                                if let Some(ch) = self.atmo_log_mode.rc_channel_1based() {
                                    let opt_key = format!("RC{ch}_OPTION");
                                    let opt_val = snap.fc_params.get(&opt_key).copied().unwrap_or(0.0).round() as i32;
                                    if matches!(opt_val, 31 | 154) {
                                        ui.colored_label(
                                            theme::SEMANTIC_CRIT,
                                            format!("WARNING: FC {opt_key}={opt_val} (E-Stop/Term)! Set {opt_key}=0 before using CH{ch} for logging."),
                                        );
                                    }
                                }
                                let (log_lbl, log_col) = if self.atmo_logger.active {
                                    (
                                        format!(
                                            "LOGGING ON (S{} • {} rows @ 2Hz)",
                                            self.atmo_logger.session_id,
                                            self.atmo_logger.rows_written
                                        ),
                                        theme::SEMANTIC_SAFE,
                                    )
                                } else if let Some(ch) = self.atmo_log_mode.rc_channel_1based() {
                                    let rule = if ch == 5 {
                                        ">1700 log • <1625 stop • 1500 rest"
                                    } else {
                                        ">1500 to log"
                                    };
                                    (
                                        format!(
                                            "STANDBY (CH{}={}us • {} • {} rows)",
                                            ch,
                                            snap.rc_channels[ch - 1],
                                            rule,
                                            self.atmo_logger.rows_written
                                        ),
                                        theme::TEXT_MUTED,
                                    )
                                } else {
                                    (
                                        format!("IDLE ({} rows)", self.atmo_logger.rows_written),
                                        theme::TEXT_MUTED,
                                    )
                                };
                                ui.colored_label(log_col, log_lbl);
                                if let Some(ref csvp) = self.atmo_logger.current_csv_path {
                                    ui.colored_label(
                                        theme::ACCENT_CYAN,
                                        format!("CSV: {}", csvp.display()),
                                    );
                                }
                            });
                            bento_card().show(&mut cols[1], |ui| {
                                ui.heading(format!("Elastic Mesh (N={}) & Co-Pilot Split", snap.nodes.len()));
                                ui.colored_label(theme::TEXT_MUTED, "Deterministic 500ms GPU workload auction across all connected laptops.");
                                ui.add_space(6.0);
                                for n in &snap.nodes {
                                    ui.monospace(format!(
                                        "• {} | {:?} | {:?} | {}Hz | Bat:{}%",
                                        n.hostname, n.gpu_tier, n.power_profile, n.panel_hz, n.battery_pct
                                    ));
                                }
                                ui.add_space(8.0);
                                ui.strong(format!("Live Workload Auction (Role: {:?}):", snap.assignments.local_role));
                                for (task, owner) in &snap.assignments.task_owners {
                                    ui.monospace(format!("  {:?} -> Node {}", task, owner));
                                }
                                ui.separator();
                                ui.heading("LoRa Modules & Sub-GHz RF Catcher");
                                ui.horizontal_wrapped(|ui| {
                                    if ui.button("Rescan LoRa Ports").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::RescanLora);
                                    }
                                    if ui.button("Ping / Query Band").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::PingLora);
                                    }
                                    if ui.button("Spotter KILL").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SendLoraCmd("KILL".to_string()));
                                    }
                                    if ui.button("Spotter ARM").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SendLoraCmd("ARM".to_string()));
                                    }
                                    if ui.button("SAFE LAND + DISARM FC").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::SafeKillFc);
                                    }
                                    if ui.button("FORCE CUT (21196)").clicked() {
                                        let _ = self.bench_tx.send(BenchCommand::HardKillFc);
                                    }
                                    for (band, lbl) in [("ALL", "Scan ALL"), ("IN865", "IN865"), ("433", "433 MHz")] {
                                        if ui.button(lbl).clicked() {
                                            let _ = self.bench_tx.send(BenchCommand::SendLoraCmd(
                                                format!(r#"{{"cmd":"SCAN_BAND","band":"{band}"}}"#),
                                            ));
                                        }
                                    }
                                });
                                if snap.telemetry.fc_kill_active {
                                    ui.colored_label(
                                        theme::SEMANTIC_CRIT,
                                        format!(
                                            "FC KILL ACTIVE: {}",
                                            snap.telemetry.fc_kill_reason.as_deref().unwrap_or("Emergency Stop")
                                        ),
                                    );
                                }
                                if snap.lora_devices.is_empty() {
                                    ui.colored_label(
                                        theme::TEXT_MUTED,
                                        "No separate LoRa USB dongle detected (auto-scanning ESP32/CP210x/CH340/FTDI across 9.6k-921.6k baud).",
                                    );
                                    if !snap.detected_ports.is_empty() {
                                        let port_diag: Vec<String> = snap
                                            .detected_ports
                                            .iter()
                                            .map(|p| {
                                                let owned = snap.active_link_label.contains(&p.port_name);
                                                if owned {
                                                    format!("{} ({}) -> Claimed by MAVLink Telemetry (skipped by LoRa)", p.port_name, p.label)
                                                } else {
                                                    format!("{} ({}) -> Idle / Non-LoRa", p.port_name, p.label)
                                                }
                                            })
                                            .collect();
                                        ui.small(format!("OS Serial Ports: {}", port_diag.join(" | ")));
                                    } else {
                                        ui.small("OS Serial Ports: None attached.");
                                    }
                                } else {
                                    for d in &snap.lora_devices {
                                        let col = match d.state {
                                            gcs_protocol::KillSwitchState::Triggered => theme::SEMANTIC_CRIT,
                                            gcs_protocol::KillSwitchState::ArmedOk if d.wpc_compliant => theme::SEMANTIC_SAFE,
                                            _ => theme::SEMANTIC_WARN,
                                        };
                                        ui.colored_label(
                                            col,
                                            format!(
                                                "{} @ {} | {} | {:.2}MHz [{}] | RSSI {}dBm SNR {:.1} | {:?} | RX:{}",
                                                d.port_name,
                                                d.baud,
                                                d.module_type.label(),
                                                d.freq_mhz,
                                                d.band_label,
                                                d.rssi_dbm,
                                                d.snr_db,
                                                d.state,
                                                d.rx_frames
                                            ),
                                        );
                                    }
                                }
                                if !snap.rf_hits.is_empty() {
                                    ui.add_space(4.0);
                                    ui.strong(format!("Caught Air Emitters ({}):", snap.rf_hits.len()));
                                    for h in &snap.rf_hits {
                                        let col = if h.wpc_compliant { theme::ACCENT_CYAN } else { theme::SEMANTIC_CRIT };
                                        ui.colored_label(
                                            col,
                                            format!(
                                                "  {:.2} MHz [{}] | {} | SF{} BW{}k | RSSI {}dBm SNR {:.1} | len={}",
                                                h.freq_mhz,
                                                h.band_label,
                                                h.emitter_class,
                                                h.sf,
                                                h.bw_khz,
                                                h.rssi_dbm,
                                                h.snr_db,
                                                h.pkt_len
                                            ),
                                        );
                                    }
                                }

                                ui.separator();
                                let all_errs = collect_active_errors(snap, self.cam_view_mode);
                                ui.heading(format!("All Active Errors & Alerts ({})", all_errs.len()));
                                if all_errs.is_empty() {
                                    ui.colored_label(theme::SEMANTIC_SAFE, "All systems nominal — 0 active errors.");
                                } else {
                                    for (is_crit, msg) in &all_errs {
                                        ui.colored_label(
                                            if *is_crit { theme::SEMANTIC_CRIT } else { theme::SEMANTIC_WARN },
                                            format!("• {msg}"),
                                        );
                                    }
                                }

                                ui.separator();
                                ui.heading("Voice Callouts (Windows SAPI)");
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut self.voice.enabled, "Enable Voice Alerts");
                                    if ui.button("Test Voice Callout").clicked() {
                                        let was = self.voice.enabled;
                                        self.voice.enabled = true;
                                        self.voice.speak_debounced("test_voice", "ISDC ground control voice callouts active", Duration::from_secs(1));
                                        self.voice.enabled = was;
                                    }
                                });
                            });
                        });
                        });
                    });
    }
}
