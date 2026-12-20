use crate::widgets::bento_card;
use crate::{
    theme, BenchCommand, GcsApp, HudSnapshot,
};
use eframe::egui;
use std::time::Duration;

impl GcsApp {
    pub(crate) fn render_settings_tab(&mut self, ctx: &egui::Context, snap: &HudSnapshot, tab_t: f32) {
                egui::CentralPanel::default()
                    .frame(egui::Frame::none().fill(theme::BG_CANVAS).inner_margin(14.0))
                    .show(ctx, |ui| {
                        ui.set_opacity(tab_t.clamp(0.15, 1.0));
                        ui.columns(2, |cols| {
                            bento_card().show(&mut cols[0], |ui| {
                                ui.heading("Vision & Edge RPi Link");
                                ui.add_space(6.0);
                                let (src_w, src_h) = snap.cam1_frame.as_ref().map(|f| (f.width, f.height)).unwrap_or((1280, 720));
                                ui.colored_label(
                                    theme::ACCENT_LIME,
                                    format!(
                                        "LIVE 1:1: {}×{} @ {:.0}fps (Direct Raw WGPU Texture)",
                                        src_w, src_h, snap.cam1_fps
                                    ),
                                );
                                ui.colored_label(
                                    theme::TEXT_MUTED,
                                    "Pipeline: 1-Pass Direct Video Render (zero upscaling, zero frame gen, zero compute passes)",
                                );
                                ui.add_space(6.0);
                                ui.horizontal(|ui| {
                                    ui.checkbox(&mut self.auto_wb_enabled, "Neutral Auto WB");
                                    ui.checkbox(&mut self.reflex_enabled, "Low-Latency Immediate Pacing (0ms)");
                                    ui.monospace(if self.reflex_enabled { "PACING: 0ms AutoNoVsync" } else { "PACING: Panel Interval" });
                                });
                                ui.add(egui::Slider::new(&mut self.vision_cfg.loupe_zoom, 2.0..=6.0).text("Target Loupe Zoom (x)"));
                                ui.separator();
                                ui.heading("Edge Raspberry Pi 4B / 5 (UDP:5600)");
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
                                ui.monospace(format!("MAVLink v2 UDP: 0.0.0.0:{} ({} rx)", self.mavlink_port, snap.mavlink_packets));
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
    }
}
