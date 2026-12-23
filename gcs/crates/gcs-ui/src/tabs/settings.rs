use crate::widgets::bento_card;
use crate::{theme, BenchCommand, GcsApp, HudSnapshot};
use eframe::egui;
use gcs_autopilot::{is_valid_baud, LinkMode, StreamRateProfile, STANDARD_BAUDS};
use std::time::Duration;

impl GcsApp {
    pub(crate) fn render_settings_tab(
        &mut self,
        ctx: &egui::Context,
        snap: &HudSnapshot,
        tab_t: f32,
    ) {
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
                                            for p in &snap.detected_ports {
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
                                ui.heading("Vision & Edge RPi Link");
                                ui.add_space(4.0);
                                let (src_w, src_h) = snap.cam1_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((1280, 720));
                                ui.colored_label(
                                    theme::ACCENT_LIME,
                                    format!(
                                        "LIVE 1:1: {}×{} @ {:.0}fps (Direct Raw WGPU Texture)",
                                        src_w, src_h, snap.cam1_fps
                                    ),
                                );
                                ui.add_space(4.0);
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut self.auto_wb_enabled, "Neutral Auto WB");
                                    ui.checkbox(&mut self.reflex_enabled, "Immediate Pacing (0ms)");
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
                                });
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
