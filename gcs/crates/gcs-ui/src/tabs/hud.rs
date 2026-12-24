use crate::hud_shader::{estimate_wb_gains, HudPaintCallback, HudShaderUniforms};
use crate::map_tiles::{draw_slippy_map_ex, meters_per_pixel};
use crate::mission_geo::haversine_m;
use crate::widgets::{
    draw_arc, draw_chevron, draw_floating_capsule_dock, draw_micro_icon, draw_pill_label,
    draw_quadrotor_icon, wind_cardinal, MicroIcon,
};
use crate::{
    collect_active_errors, default_cam_modes, theme, BenchCommand, CameraLayoutMode, GcsApp,
    HudFrameInputs, HudSnapshot,
};
use eframe::egui;
use gcs_autopilot::{distance_to_fence_m, is_valid_gps_coord, predict_hover_seconds_remaining};
use gcs_protocol::{CameraViewMode, KillSwitchState};
use gcs_vision::compute_loupe_roi;

impl GcsApp {
    pub(crate) fn render_hud_tab(
        &mut self,
        ctx: &egui::Context,
        snap: &HudSnapshot,
        _tab_t: f32,
        hud: &mut HudFrameInputs,
    ) {
        let roll = hud.roll;
        let pitch = hud.pitch;
        let rx_norm = hud.rx_norm;
        let ry_norm = hud.ry_norm;
        let bat_smooth = hud.bat_smooth;
        let agl_smooth = hud.agl_smooth;
        let speed_smooth = hud.speed_smooth;
        let dock_pill_x_unused = hud.dock_pill_x;
        let dt = hud.dt;
        let reduced_motion = hud.reduced_motion;
        let trigger_poi = &mut hud.trigger_poi;
        let trigger_snap = &mut hud.trigger_snap;
        let trigger_rec = &mut hud.trigger_rec;
        // Concept 3: DJI Pilot 2 Pro Studio x Auterion Ergonomic Cockpit (Zero-Overlap Dual-Dock + Frosted Capsules)
        egui::CentralPanel::default()
            .frame(
                egui::Frame::none()
                    .fill(theme::BG_DOCK)
                    .inner_margin(egui::Margin::ZERO),
            )
            .show(ctx, |ui| {
                let vid_rect = ui.available_rect_before_wrap();
                ui.allocate_rect(vid_rect, egui::Sense::hover());

                let mut loupe_roi = if let Some(pid) = self.pinned_target_id {
                    snap.detections
                        .boxes
                        .iter()
                        .find(|b| b.id == pid)
                        .map(|b| {
                            let cx = 0.5 * (b.bbox_norm[0] + b.bbox_norm[2]);
                            let cy = 0.5 * (b.bbox_norm[1] + b.bbox_norm[3]);
                            let half =
                                (0.5 / self.vision_cfg.loupe_zoom.max(1.5)).clamp(0.05, 0.45);
                            let x0 = (cx - half).clamp(0.0, 1.0 - 2.0 * half);
                            let y0 = (cy - half).clamp(0.0, 1.0 - 2.0 * half);
                            [x0, y0, x0 + 2.0 * half, y0 + 2.0 * half]
                        })
                        .or_else(|| compute_loupe_roi(&snap.detections, self.vision_cfg.loupe_zoom))
                } else {
                    compute_loupe_roi(&snap.detections, self.vision_cfg.loupe_zoom)
                }
                .unwrap_or([0.375, 0.375, 0.625, 0.625]);

                if let Some(ref f) = snap.cam1_frame {
                    let cam_aspect = f.width.max(1) as f32 / f.height.max(1) as f32;
                    let loupe_box_aspect =
                        (0.177 * vid_rect.width()) / (0.220 * vid_rect.height()).max(1.0);
                    let cx = 0.5 * (loupe_roi[0] + loupe_roi[2]);
                    let cy = 0.5 * (loupe_roi[1] + loupe_roi[3]);
                    let half_w = 0.5 * (loupe_roi[2] - loupe_roi[0]);
                    let half_h = (half_w * cam_aspect / loupe_box_aspect).clamp(0.04, 0.45);
                    let x0 = (cx - half_w).clamp(0.0, 1.0 - 2.0 * half_w);
                    let y0 = (cy - half_h).clamp(0.0, 1.0 - 2.0 * half_h);
                    loupe_roi = [x0, y0, x0 + 2.0 * half_w, y0 + 2.0 * half_h];
                }

                let kill_activated =
                    snap.lora.state == KillSwitchState::Triggered || snap.telemetry.fc_kill_active;
                let alert_level = if snap.telemetry.agl_ft >= 25.0 || kill_activated {
                    2.0
                } else if snap.telemetry.agl_ft >= 22.0 {
                    1.0
                } else {
                    0.0
                };

                let compact_hud = vid_rect.width() < 1180.0;
                let show_cam2_dock = match self.cam_view_mode {
                    CameraViewMode::AutoHideAbsent => snap.cam2_frame.is_some(),
                    CameraViewMode::SingleCam1Focus => false,
                    CameraViewMode::DualAlways => true,
                };
                let effective_layout = if show_cam2_dock {
                    self.layout_mode
                } else {
                    CameraLayoutMode::Cam1Only
                };

                // Bottom-Left Unified Dock Geometry (Minimap only in 1-Cam Focus, or Minimap | Cam2 PiP)
                let dock_w = if show_cam2_dock {
                    if compact_hud {
                        292.0_f32
                    } else {
                        418.0_f32
                    }
                } else if compact_hud {
                    158.0_f32
                } else {
                    212.0_f32
                };
                let dock_h = if compact_hud { 114.0_f32 } else { 130.0_f32 };
                let pane_w = if show_cam2_dock {
                    (dock_w - 16.0) * 0.5
                } else {
                    dock_w - 12.0
                };
                let pane_h = dock_h - 12.0;
                let dials_left_x = vid_rect.right() - 242.0;
                let cap_w = if compact_hud { 276.0_f32 } else { 316.0_f32 };
                let dock_y =
                    if (vid_rect.left() + 16.0 + dock_w + 12.0 + cap_w + 12.0) > dials_left_x {
                        vid_rect.bottom() - dock_h - 64.0
                    } else {
                        vid_rect.bottom() - dock_h - 16.0
                    };
                let dual_dock = egui::Rect::from_min_size(
                    egui::pos2(vid_rect.left() + 16.0, dock_y),
                    egui::vec2(dock_w, dock_h),
                );
                let map_rect = egui::Rect::from_min_size(
                    dual_dock.min + egui::vec2(6.0, 6.0),
                    egui::vec2(pane_w, pane_h),
                );
                let pip_dock_rect = egui::Rect::from_min_size(
                    egui::pos2(map_rect.right() + 4.0, map_rect.top()),
                    egui::vec2(pane_w, pane_h),
                );

                let pip_rect_norm = if !self.pip_custom_pos {
                    [
                        ((pip_dock_rect.left() - vid_rect.left()) / vid_rect.width().max(1.0))
                            .clamp(0.01, 0.95),
                        ((pip_dock_rect.top() - vid_rect.top()) / vid_rect.height().max(1.0))
                            .clamp(0.01, 0.95),
                        ((pip_dock_rect.right() - vid_rect.left()) / vid_rect.width().max(1.0))
                            .clamp(0.05, 0.99),
                        ((pip_dock_rect.bottom() - vid_rect.top()) / vid_rect.height().max(1.0))
                            .clamp(0.05, 0.99),
                    ]
                } else {
                    [
                        self.pip_pos_norm[0],
                        self.pip_pos_norm[1],
                        (self.pip_pos_norm[0] + self.pip_size_norm[0]).min(0.98),
                        (self.pip_pos_norm[1] + self.pip_size_norm[1]).min(0.96),
                    ]
                };

                if show_cam2_dock
                    && self.layout_mode == CameraLayoutMode::Pip
                    && snap.cam2_frame.is_some()
                {
                    let pip_screen = egui::Rect::from_min_max(
                        egui::pos2(
                            vid_rect.left() + pip_rect_norm[0] * vid_rect.width(),
                            vid_rect.top() + pip_rect_norm[1] * vid_rect.height(),
                        ),
                        egui::pos2(
                            vid_rect.left() + pip_rect_norm[2] * vid_rect.width(),
                            vid_rect.top() + pip_rect_norm[3] * vid_rect.height(),
                        ),
                    );
                    let resp = ui.interact(
                        pip_screen,
                        ui.id().with("pip_drag"),
                        egui::Sense::click_and_drag(),
                    );
                    if resp.dragged() {
                        if !self.pip_custom_pos {
                            self.pip_pos_norm = [pip_rect_norm[0], pip_rect_norm[1]];
                            self.pip_size_norm = [
                                pip_rect_norm[2] - pip_rect_norm[0],
                                pip_rect_norm[3] - pip_rect_norm[1],
                            ];
                            self.pip_custom_pos = true;
                        }
                        let d = resp.drag_delta();
                        self.pip_pos_norm[0] = (self.pip_pos_norm[0]
                            + d.x / vid_rect.width().max(1.0))
                        .clamp(0.02, 0.98 - self.pip_size_norm[0]);
                        self.pip_pos_norm[1] = (self.pip_pos_norm[1]
                            + d.y / vid_rect.height().max(1.0))
                        .clamp(0.03, 0.96 - self.pip_size_norm[1]);
                    }
                    if resp.double_clicked() {
                        self.swapped_cams = !self.swapped_cams;
                        let _ = self.cam_swap_tx.send(self.swapped_cams);
                    }
                    if resp.secondary_clicked() {
                        self.pip_custom_pos = false;
                    }
                    if resp.hovered() && self.pip_custom_pos {
                        ctx.set_cursor_icon(egui::CursorIcon::Grab);
                        let scroll_y = ctx.input(|i| i.raw_scroll_delta.y);
                        if scroll_y.abs() > 0.1 {
                            self.pip_size_norm[0] =
                                (self.pip_size_norm[0] + scroll_y * 0.0004).clamp(0.14, 0.40);
                            self.pip_size_norm[1] =
                                (self.pip_size_norm[0] * 0.65).clamp(0.12, 0.36);
                        }
                    }
                }

                if let Some(ref f) = snap.cam1_frame {
                    if f.seq != self.last_cam1_seq {
                        if self.auto_wb_enabled {
                            let (rg, bg) = estimate_wb_gains(f);
                            self.wb_gains.0 = self.wb_gains.0 * 0.75 + rg * 0.25;
                            self.wb_gains.1 = self.wb_gains.1 * 0.75 + bg * 0.25;
                        } else {
                            self.wb_gains = (1.0, 1.0);
                        }
                        self.last_cam1_seq = f.seq;
                    }
                }

                let uniforms = HudShaderUniforms {
                    time_sec: self.start_time.elapsed().as_secs_f32(),
                    width: vid_rect.width(),
                    height: vid_rect.height(),
                    roll_rad: roll,
                    pitch_rad: pitch,
                    reticle_dx_norm: rx_norm,
                    reticle_dy_norm: ry_norm,
                    _pad0: 0.0,
                    loupe_roi,
                    pip_rect: pip_rect_norm,
                    show_loupe: if self.show_loupe && snap.cam1_frame.is_some() {
                        1.0
                    } else {
                        0.0
                    },
                    alert_level,
                    has_cam1: if snap.cam1_frame.is_some() { 1.0 } else { 0.0 },
                    has_cam2: if show_cam2_dock && snap.cam2_frame.is_some() {
                        1.0
                    } else {
                        0.0
                    },
                    layout_mode: effective_layout.as_f32(),
                    vision_lut_mode: self.vision_lut.as_f32(),
                    wb_r_gain: if self.auto_wb_enabled {
                        self.wb_gains.0
                    } else {
                        1.0
                    },
                    wb_b_gain: if self.auto_wb_enabled {
                        self.wb_gains.1
                    } else {
                        1.0
                    },
                };
                let p = ui.painter();
                p.add(egui_wgpu::Callback::new_paint_callback(
                    vid_rect,
                    HudPaintCallback {
                        uniforms,
                        cam1_frame: snap.cam1_frame.clone(),
                        cam2_frame: if show_cam2_dock {
                            snap.cam2_frame.clone()
                        } else {
                            None
                        },
                    },
                ));

                // 1. TOP 3-CAPSULE FLOATING BAR (Left: GPS & Preflight | Center: Compass Tape | Right: Bat, HOV, LoRa, Mesh)
                let bat_pct = snap.telemetry.battery_remaining_pct.min(100);
                let ekf_ok = snap.ekf_vel_var < 1.0 && snap.ekf_pos_var < 1.0;
                let vibe_ok = snap.vibe_xyz.iter().all(|&v| v < 15.0);
                let gps_ok = snap.telemetry.telemetry_live && snap.telemetry.gps_sats >= 6;
                let usb_only_pwr = snap.telemetry.telemetry_live && snap.telemetry.battery_v < 3.0;
                let batt_ok = snap.telemetry.telemetry_live
                    && snap.telemetry.battery_v >= 3.0
                    && bat_pct > 20;
                let lora_ok = snap.lora.link_healthy;
                let all_ready = snap.telemetry.telemetry_live
                    && ekf_ok
                    && vibe_ok
                    && batt_ok
                    && !kill_activated
                    && (!snap.lora_usb_connected || lora_ok);
                let active_errs = collect_active_errors(snap, self.cam_view_mode);
                let has_crit_err = active_errs.iter().any(|(c, _)| *c);
                let pf_col = if has_crit_err {
                    theme::SEMANTIC_CRIT
                } else if all_ready && gps_ok && active_errs.is_empty() {
                    theme::SEMANTIC_SAFE
                } else {
                    theme::SEMANTIC_WARN
                };

                let tl_w = if compact_hud { 226.0_f32 } else { 324.0_f32 };
                let top_left = egui::Rect::from_min_size(
                    egui::pos2(vid_rect.left() + 16.0, vid_rect.top() + 14.0),
                    egui::vec2(tl_w, 34.0),
                );
                theme::paint_glass_card(p, top_left, 17.0);
                p.circle_filled(
                    egui::pos2(top_left.left() + 16.0, top_left.center().y),
                    8.0,
                    egui::Color32::from_rgba_unmultiplied(pf_col.r(), pf_col.g(), pf_col.b(), 36),
                );
                p.circle_filled(
                    egui::pos2(top_left.left() + 16.0, top_left.center().y),
                    4.5,
                    pf_col,
                );
                let pf_lbl = if !active_errs.is_empty() {
                    let kind_word = if has_crit_err { "FAULT" } else { "WARN" };
                    if compact_hud {
                        format!(
                            "GPS {} • {} {}",
                            snap.telemetry.gps_sats,
                            active_errs.len(),
                            kind_word
                        )
                    } else {
                        format!(
                            "GPS {} SATS • {} {}{} / CHECK",
                            snap.telemetry.gps_sats,
                            active_errs.len(),
                            kind_word,
                            if active_errs.len() == 1 { "" } else { "S" }
                        )
                    }
                } else if compact_hud {
                    format!("GPS {} • READY", snap.telemetry.gps_sats)
                } else {
                    format!(
                        "GPS 3D  •  {} SATS  •  PREFLIGHT READY",
                        snap.telemetry.gps_sats
                    )
                };
                p.with_clip_rect(egui::Rect::from_min_max(
                    top_left.min,
                    egui::pos2(top_left.right() - 26.0, top_left.bottom()),
                ))
                .text(
                    egui::pos2(top_left.left() + 30.0, top_left.center().y),
                    egui::Align2::LEFT_CENTER,
                    pf_lbl,
                    egui::FontId::proportional(if compact_hud { 10.5 } else { 11.5 }),
                    egui::Color32::WHITE,
                );
                draw_chevron(
                    p,
                    egui::pos2(top_left.right() - 15.0, top_left.center().y),
                    self.preflight_open,
                    theme::TEXT_MUTED,
                );
                if ui
                    .interact(
                        top_left,
                        ui.id().with("preflight_pill"),
                        egui::Sense::click(),
                    )
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .clicked()
                {
                    self.preflight_open = !self.preflight_open;
                }
                if self.preflight_open {
                    let err_rows = active_errs.len().min(7);
                    let card_h = 132.0
                        + if err_rows > 0 {
                            20.0 + err_rows as f32 * 17.0
                        } else {
                            0.0
                        };
                    let card = egui::Rect::from_min_size(
                        egui::pos2(top_left.left(), top_left.bottom() + 6.0),
                        egui::vec2(316.0, card_h),
                    );
                    theme::paint_glass_card(p, card, 10.0);
                    let kill_pf_ok = !kill_activated && (!snap.lora_usb_connected || lora_ok);
                    let rc_lbl = if snap.radio_health.rx_count > 0 {
                        format!("RC / SiK (RSSI {})", snap.radio_health.rssi)
                    } else {
                        "RC / MAVLink".to_string()
                    };
                    let batt_pf_lbl = if usb_only_pwr {
                        format!("USB {:.1}V (NO BATT)", snap.telemetry.battery_v)
                    } else {
                        "Battery >20%".to_string()
                    };
                    let items = [
                        ("EKF3 / IMU", ekf_ok && vibe_ok),
                        ("GPS 3D Fix", gps_ok),
                        (batt_pf_lbl.as_str(), batt_ok),
                        (rc_lbl.as_str(), snap.mavlink_packets > 0),
                        (
                            if snap.lora_usb_connected {
                                "LoRa Kill Loop"
                            } else {
                                "Kill Interlock (N/C)"
                            },
                            kill_pf_ok,
                        ),
                        ("Storage / Rec", true),
                    ];
                    for (idx, (lbl, ok)) in items.iter().enumerate() {
                        let y = card.top() + 16.0 + idx as f32 * 18.5;
                        let c = if *ok {
                            theme::ACCENT_LIME
                        } else {
                            theme::SEMANTIC_WARN
                        };
                        p.circle_filled(egui::pos2(card.left() + 14.0, y), 4.0, c);
                        p.text(
                            egui::pos2(card.left() + 24.0, y),
                            egui::Align2::LEFT_CENTER,
                            *lbl,
                            egui::FontId::proportional(11.0),
                            egui::Color32::WHITE,
                        );
                        p.text(
                            egui::pos2(card.right() - 12.0, y),
                            egui::Align2::RIGHT_CENTER,
                            if *ok { "OK" } else { "WAIT" },
                            egui::FontId::proportional(10.0),
                            c,
                        );
                    }
                    if err_rows > 0 {
                        let div_y = card.top() + 128.0;
                        p.line_segment(
                            [
                                egui::pos2(card.left() + 10.0, div_y),
                                egui::pos2(card.right() - 10.0, div_y),
                            ],
                            egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
                        );
                        p.text(
                            egui::pos2(card.left() + 12.0, div_y + 11.0),
                            egui::Align2::LEFT_CENTER,
                            format!("ACTIVE ERRORS ({})", active_errs.len()),
                            egui::FontId::proportional(9.5),
                            theme::SEMANTIC_WARN,
                        );
                        let ec = p.with_clip_rect(card.shrink2(egui::vec2(10.0, 4.0)));
                        for (ei, (is_crit, emsg)) in active_errs.iter().take(7).enumerate() {
                            let ey = div_y + 27.0 + ei as f32 * 17.0;
                            let ecol = if *is_crit {
                                theme::SEMANTIC_CRIT
                            } else {
                                theme::SEMANTIC_WARN
                            };
                            ec.text(
                                egui::pos2(card.left() + 12.0, ey),
                                egui::Align2::LEFT_CENTER,
                                format!("• {emsg}"),
                                egui::FontId::proportional(10.0),
                                ecol,
                            );
                        }
                    }
                }

                // Top-Right System Health Capsule (responsive width so compass never overlaps)
                let cap_mah = snap
                    .fc_params
                    .get("BATT_CAPACITY")
                    .copied()
                    .unwrap_or(5200.0);
                let hover_s =
                    predict_hover_seconds_remaining(&snap.telemetry, snap.r_int_ohm, cap_mah)
                        as u64;
                let (lora_txt, lora_col, lora_short) = if kill_activated {
                    (
                        "KILL ACTIVATED".to_string(),
                        theme::SEMANTIC_CRIT,
                        "KILL!".to_string(),
                    )
                } else if snap.lora_usb_connected && snap.lora.link_healthy {
                    (
                        format!("{:.1}MHz SAFE", snap.lora.freq_mhz),
                        egui::Color32::WHITE,
                        "SAFE".to_string(),
                    )
                } else if snap.lora_usb_connected {
                    (
                        format!("{:.1}MHz RF LOST", snap.lora.freq_mhz),
                        theme::SEMANTIC_CRIT,
                        "RF LOST".to_string(),
                    )
                } else {
                    ("LORA N/C".to_string(), theme::TEXT_MUTED, "N/C".to_string())
                };
                let tr_w = if compact_hud { 268.0_f32 } else { 368.0_f32 };
                let top_right = egui::Rect::from_min_size(
                    egui::pos2(vid_rect.right() - tr_w - 16.0, vid_rect.top() + 14.0),
                    egui::vec2(tr_w, 34.0),
                );
                theme::paint_glass_card(p, top_right, 17.0);
                let bat_col = if usb_only_pwr {
                    theme::ACCENT_CYAN
                } else if bat_pct <= 20 {
                    theme::SEMANTIC_CRIT
                } else {
                    theme::SEMANTIC_SAFE
                };
                draw_micro_icon(
                    p,
                    egui::pos2(top_right.left() + 20.0, top_right.center().y),
                    MicroIcon::Battery(if usb_only_pwr {
                        0.0
                    } else {
                        bat_smooth / 100.0
                    }),
                    bat_col,
                );
                let health_str = if compact_hud {
                    if usb_only_pwr {
                        format!(
                            "USB {:.1}V • {} • N={}",
                            snap.telemetry.battery_v,
                            lora_short,
                            snap.nodes.len()
                        )
                    } else {
                        format!(
                            "{}% • {:02}:{:02} • {} • N={}",
                            bat_pct,
                            hover_s / 60,
                            hover_s % 60,
                            lora_short,
                            snap.nodes.len()
                        )
                    }
                } else if usb_only_pwr {
                    format!(
                        "USB {:.1}V (NO BATT)  •  {}  •  N={}",
                        snap.telemetry.battery_v,
                        lora_txt,
                        snap.nodes.len()
                    )
                } else {
                    format!(
                        "BAT {}%   •   {:02}:{:02} HOV   •   {}   •   N={}",
                        bat_pct,
                        hover_s / 60,
                        hover_s % 60,
                        lora_txt,
                        snap.nodes.len()
                    )
                };
                p.with_clip_rect(egui::Rect::from_min_max(
                    top_right.min,
                    egui::pos2(top_right.right() - 34.0, top_right.bottom()),
                ))
                .text(
                    egui::pos2(top_right.left() + 34.0, top_right.center().y),
                    egui::Align2::LEFT_CENTER,
                    health_str,
                    egui::FontId::proportional(if compact_hud { 10.5 } else { 11.5 }),
                    lora_col,
                );
                let fs_btn = egui::Rect::from_center_size(
                    egui::pos2(top_right.right() - 19.0, top_right.center().y),
                    egui::vec2(24.0, 22.0),
                );
                p.rect_filled(fs_btn, 6.0, theme::BG_ELEVATED);
                p.text(
                    fs_btn.center(),
                    egui::Align2::CENTER_CENTER,
                    "FS",
                    egui::FontId::proportional(9.5),
                    theme::ACCENT_CYAN,
                );
                if ui
                    .interact(fs_btn, ui.id().with("top_fs_btn"), egui::Sense::click())
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .clicked()
                {
                    self.is_fullscreen = !self.is_fullscreen;
                    ctx.send_viewport_cmd(egui::ViewportCommand::Fullscreen(self.is_fullscreen));
                }

                // Top-Center Compass Heading Tape + Clickable N-MODE/HDG badge (fitted inside gap)
                let hdg_deg = snap.telemetry.yaw_rad.to_degrees().rem_euclid(360.0);
                let top_gap_left = top_left.right() + 10.0;
                let top_gap_right = top_right.left() - 10.0;
                let nmode_w = 72.0_f32;
                let tape_w = ((top_gap_right - top_gap_left) - nmode_w - 7.0).clamp(150.0, 264.0);
                let group_left = (top_gap_left + top_gap_right - (tape_w + 7.0 + nmode_w)) * 0.5;
                let tape_rect = egui::Rect::from_min_size(
                    egui::pos2(group_left, vid_rect.top() + 14.0),
                    egui::vec2(tape_w, 30.0),
                );
                theme::paint_glass_card(p, tape_rect, 11.0);
                let tp = p.with_clip_rect(tape_rect.shrink2(egui::vec2(8.0, 2.0)));
                let px_per_deg = tape_w / 84.0;
                let start_deg = ((hdg_deg - 45.0) / 5.0).floor() as i32 * 5;
                let end_deg = ((hdg_deg + 45.0) / 5.0).ceil() as i32 * 5;
                let mut d_tick = start_deg;
                while d_tick <= end_deg {
                    let dx = (d_tick as f32 - hdg_deg) * px_per_deg;
                    let tx = tape_rect.center().x + dx;
                    let norm_deg = d_tick.rem_euclid(360);
                    let major = norm_deg % 15 == 0;
                    tp.line_segment(
                        [
                            egui::pos2(tx, tape_rect.bottom() - 3.0),
                            egui::pos2(tx, tape_rect.bottom() - if major { 9.5 } else { 5.0 }),
                        ],
                        egui::Stroke::new(
                            1.1_f32,
                            egui::Color32::from_rgba_unmultiplied(
                                230,
                                238,
                                248,
                                if major { 225 } else { 115 },
                            ),
                        ),
                    );
                    if major {
                        let lbl = match norm_deg {
                            0 => "N".to_string(),
                            45 => "NE".to_string(),
                            90 => "E".to_string(),
                            135 => "SE".to_string(),
                            180 => "S".to_string(),
                            225 => "SW".to_string(),
                            270 => "W".to_string(),
                            315 => "NW".to_string(),
                            _ => format!("{norm_deg:03}"),
                        };
                        let col = if norm_deg % 90 == 0 {
                            theme::ACCENT_CYAN
                        } else {
                            egui::Color32::from_rgb(220, 228, 240)
                        };
                        tp.text(
                            egui::pos2(tx, tape_rect.top() + 10.0),
                            egui::Align2::CENTER_CENTER,
                            lbl,
                            egui::FontId::proportional(10.5),
                            col,
                        );
                    }
                    d_tick += 5;
                }
                let has_gps_fix =
                    is_valid_gps_coord(snap.telemetry.gps_lat, snap.telemetry.gps_lon);
                let map_lat = if has_gps_fix {
                    snap.telemetry.gps_lat
                } else {
                    self.map_center_lat
                };
                let map_lon = if has_gps_fix {
                    snap.telemetry.gps_lon
                } else {
                    self.map_center_lon
                };
                let home_bearing =
                    ((self.map_center_lon - map_lon).atan2(self.map_center_lat - map_lat) as f32)
                        .to_degrees()
                        .rem_euclid(360.0);
                let h_rel =
                    ((home_bearing - hdg_deg + 180.0).rem_euclid(360.0) - 180.0).clamp(-32.0, 32.0);
                tp.text(
                    egui::pos2(
                        tape_rect.center().x + h_rel * px_per_deg,
                        tape_rect.bottom() - 3.5,
                    ),
                    egui::Align2::CENTER_BOTTOM,
                    "H",
                    egui::FontId::proportional(9.0),
                    theme::ACCENT_LIME,
                );
                let nmode_rect = egui::Rect::from_min_size(
                    egui::pos2(tape_rect.right() + 7.0, tape_rect.top()),
                    egui::vec2(nmode_w, 30.0),
                );
                theme::paint_glass_card(p, nmode_rect, 11.0);
                if ui
                    .interact(nmode_rect, ui.id().with("top_n_mode"), egui::Sense::click())
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .clicked()
                {
                    self.map_nose_up = !self.map_nose_up;
                }
                p.text(
                    nmode_rect.center(),
                    egui::Align2::CENTER_CENTER,
                    if self.map_nose_up {
                        "HDG-LOCK"
                    } else {
                        "N-MODE"
                    },
                    egui::FontId::proportional(10.5),
                    if self.map_nose_up {
                        theme::ACCENT_LIME
                    } else {
                        egui::Color32::WHITE
                    },
                );
                let hdg_box = egui::Rect::from_center_size(
                    egui::pos2(tape_rect.center().x, tape_rect.bottom() + 12.0),
                    egui::vec2(78.0, 19.0),
                );
                theme::paint_glass_card(p, hdg_box, 6.0);
                p.add(egui::Shape::convex_polygon(
                    vec![
                        egui::pos2(tape_rect.center().x, tape_rect.bottom() + 1.0),
                        egui::pos2(tape_rect.center().x - 4.0, tape_rect.bottom() + 4.5),
                        egui::pos2(tape_rect.center().x + 4.0, tape_rect.bottom() + 4.5),
                    ],
                    theme::ACCENT_CYAN,
                    egui::Stroke::NONE,
                ));
                p.text(
                    hdg_box.center(),
                    egui::Align2::CENTER_CENTER,
                    format!("HDG {:03.0}°", hdg_deg),
                    egui::FontId::proportional(10.5),
                    theme::ACCENT_CYAN,
                );

                // 2. LEFT VERTICAL 0..25 FT FROSTED ALTITUDE CAPSULE (Vertically centered per Concept 3)
                let alt_h = (vid_rect.height() * 0.44).clamp(240.0, 324.0);
                let alt_cy = vid_rect.center().y - 16.0;
                let alt_card = egui::Rect::from_center_size(
                    egui::pos2(vid_rect.left() + 42.0, alt_cy),
                    egui::vec2(52.0, alt_h),
                );
                theme::paint_glass_card(p, alt_card, 12.0);
                p.text(
                    egui::pos2(alt_card.center().x, alt_card.top() + 14.0),
                    egui::Align2::CENTER_CENTER,
                    "25 FT",
                    egui::FontId::proportional(10.5),
                    theme::TEXT_MUTED,
                );
                let ruler_top = alt_card.top() + 30.0;
                let ruler_bot = alt_card.bottom() - 16.0;
                let agl_clamped = agl_smooth.clamp(0.0, 25.0);
                let agl_y = ruler_bot - (agl_clamped / 25.0) * (ruler_bot - ruler_top);
                for (a0, a1, col) in [
                    (0.0f32, 21.5f32, theme::SEMANTIC_SAFE),
                    (21.5, 24.5, theme::SEMANTIC_WARN),
                    (24.5, 25.0, theme::SEMANTIC_CRIT),
                ] {
                    let y_b = ruler_bot - (a0 / 25.0) * (ruler_bot - ruler_top);
                    let y_t = ruler_bot - (a1 / 25.0) * (ruler_bot - ruler_top);
                    p.line_segment(
                        [
                            egui::pos2(alt_card.right() - 8.0, y_b),
                            egui::pos2(alt_card.right() - 8.0, y_t),
                        ],
                        egui::Stroke::new(3.5_f32, col),
                    );
                }
                for ft in 0..=25 {
                    let y = ruler_bot - (ft as f32 / 25.0) * (ruler_bot - ruler_top);
                    let major = ft % 5 == 0;
                    let tw = if major { 9.5 } else { 4.5 };
                    p.line_segment(
                        [
                            egui::pos2(alt_card.right() - 12.5 - tw, y),
                            egui::pos2(alt_card.right() - 12.5, y),
                        ],
                        egui::Stroke::new(
                            1.0_f32,
                            egui::Color32::from_rgba_unmultiplied(
                                230,
                                238,
                                248,
                                if major { 220 } else { 110 },
                            ),
                        ),
                    );
                    if major && (y - agl_y).abs() > 14.0 {
                        p.text(
                            egui::pos2(alt_card.left() + 14.0, y),
                            egui::Align2::CENTER_CENTER,
                            format!("{ft}"),
                            egui::FontId::proportional(10.5),
                            theme::TEXT_PRIMARY,
                        );
                    }
                }
                let agl_pill_col = if snap.telemetry.agl_ft >= 25.0 {
                    theme::SEMANTIC_CRIT
                } else if snap.telemetry.agl_ft >= 22.0 {
                    theme::SEMANTIC_WARN
                } else {
                    theme::TEXT_PRIMARY
                };
                p.add(egui::Shape::convex_polygon(
                    vec![
                        egui::pos2(alt_card.right() + 2.0, agl_y),
                        egui::pos2(alt_card.right() + 9.0, agl_y - 5.0),
                        egui::pos2(alt_card.right() + 9.0, agl_y + 5.0),
                    ],
                    agl_pill_col,
                    egui::Stroke::NONE,
                ));
                let agl_tag = egui::Rect::from_min_size(
                    egui::pos2(alt_card.right() + 9.0, agl_y - 13.0),
                    egui::vec2(72.0, 26.0),
                );
                theme::paint_glass_card(p, agl_tag, 7.0);
                p.rect_stroke(agl_tag, 7.0, egui::Stroke::new(1.3_f32, agl_pill_col));
                p.text(
                    agl_tag.center(),
                    egui::Align2::CENTER_CENTER,
                    format!("{:.1} FT", agl_smooth),
                    egui::FontId::proportional(12.0),
                    egui::Color32::WHITE,
                );

                // 3. TOP-RIGHT 4x OPTICAL TARGET LOUPE CARD + TELEMETRY + ACTION CAPSULE (Pixel-synced to WGSL 0.805..0.982, 0.155..0.375)
                let loupe_rect = egui::Rect::from_min_max(
                    egui::pos2(
                        vid_rect.left() + 0.805 * vid_rect.width(),
                        vid_rect.top() + 0.155 * vid_rect.height(),
                    ),
                    egui::pos2(
                        vid_rect.left() + 0.982 * vid_rect.width(),
                        vid_rect.top() + 0.375 * vid_rect.height(),
                    ),
                );
                let outer_left = (loupe_rect.left() - 8.0).max(vid_rect.left() + 10.0);
                let outer_right = (loupe_rect.right() + 8.0).min(vid_rect.right() - 10.0);
                let l_head = egui::Rect::from_min_max(
                    egui::pos2(outer_left, loupe_rect.top() - 28.0),
                    egui::pos2(outer_right, loupe_rect.top()),
                );
                let loupe_expanded = self.show_loupe
                    && snap.cam1_frame.is_some()
                    && matches!(
                        self.layout_mode,
                        CameraLayoutMode::Pip | CameraLayoutMode::Cam1Only
                    );
                let loupe_outer = if loupe_expanded {
                    egui::Rect::from_min_max(
                        l_head.min,
                        egui::pos2(outer_right, loupe_rect.bottom() + 8.0),
                    )
                } else {
                    l_head
                };
                // Note: paint top strip & outer frame without occluding the live WGSL loupe pixels inside loupe_rect!
                p.rect_filled(l_head, 10.0, theme::GLASS_CAPSULE);
                if loupe_expanded {
                    let bot_strip = egui::Rect::from_min_max(
                        egui::pos2(outer_left, loupe_rect.bottom()),
                        egui::pos2(outer_right, loupe_outer.bottom()),
                    );
                    let left_strip = egui::Rect::from_min_max(
                        egui::pos2(outer_left, loupe_rect.top()),
                        egui::pos2(loupe_rect.left(), loupe_rect.bottom()),
                    );
                    let right_strip = egui::Rect::from_min_max(
                        egui::pos2(loupe_rect.right(), loupe_rect.top()),
                        egui::pos2(outer_right, loupe_rect.bottom()),
                    );
                    p.rect_filled(bot_strip, 0.0, theme::GLASS_CAPSULE);
                    p.rect_filled(left_strip, 0.0, theme::GLASS_CAPSULE);
                    p.rect_filled(right_strip, 0.0, theme::GLASS_CAPSULE);
                }
                p.rect_stroke(
                    loupe_outer,
                    11.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                p.text(
                    egui::pos2(l_head.left() + 10.0, l_head.center().y),
                    egui::Align2::LEFT_CENTER,
                    format!("{:.0}x OPTICAL LOUPE", self.vision_cfg.loupe_zoom),
                    egui::FontId::proportional(if compact_hud { 10.0 } else { 11.0 }),
                    theme::TEXT_PRIMARY,
                );
                draw_chevron(
                    p,
                    egui::pos2(l_head.right() - 14.0, l_head.center().y),
                    loupe_expanded,
                    theme::TEXT_MUTED,
                );
                if ui
                    .interact(l_head, ui.id().with("loupe_hdr_btn"), egui::Sense::click())
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text("Toggle Target Loupe [Z]")
                    .clicked()
                {
                    self.show_loupe = !self.show_loupe;
                }
                let stack_y0 = if loupe_expanded {
                    p.rect_stroke(
                        loupe_rect,
                        6.0,
                        egui::Stroke::new(1.2_f32, theme::GLASS_STROKE),
                    );
                    if let Some(top_b) = self
                        .pinned_target_id
                        .and_then(|id| snap.detections.boxes.iter().find(|b| b.id == id))
                        .or_else(|| snap.detections.boxes.first())
                    {
                        draw_pill_label(
                            p,
                            egui::pos2(loupe_rect.left() + 8.0, loupe_rect.bottom() - 24.0),
                            &format!(
                                "#{} {} {:.0}%",
                                top_b.id,
                                top_b.label,
                                top_b.confidence * 100.0
                            ),
                            egui::Color32::WHITE,
                        );
                    }
                    loupe_outer.bottom() + 8.0
                } else {
                    l_head.bottom() + 8.0
                };

                // Telemetry Readout Card below Loupe (clipped & responsive so nothing overflows)
                let outer_w = outer_right - outer_left;
                let telem_card = egui::Rect::from_min_size(
                    egui::pos2(outer_left, stack_y0),
                    egui::vec2(outer_w, 84.0),
                );
                theme::paint_glass_card(p, telem_card, 10.0);
                let tp_card = p.with_clip_rect(telem_card.shrink2(egui::vec2(6.0, 2.0)));
                let (src_w, src_h) = snap
                    .cam1_frame
                    .as_ref()
                    .map(|f| (f.width, f.height))
                    .unwrap_or((1280, 720));
                let mode_tag = if snap.telemetry.telemetry_live {
                    snap.telemetry.flight_mode.as_str()
                } else {
                    "NO LINK"
                };
                let rng_txt = if snap.rangefinder_m > 0.05 {
                    format!("RNG {:.1}m", snap.rangefinder_m)
                } else {
                    "RNG N/A".to_string()
                };
                let mono_sz = if compact_hud { 8.5 } else { 9.5 };
                let gps_line = if has_gps_fix {
                    format!(
                        "{:.4}°, {:.4}°",
                        snap.telemetry.gps_lat, snap.telemetry.gps_lon
                    )
                } else {
                    format!("{:.4}°, {:.4}° (NO FIX)", map_lat, map_lon)
                };
                tp_card.text(
                    telem_card.min + egui::vec2(10.0, 15.0),
                    egui::Align2::LEFT_CENTER,
                    gps_line,
                    egui::FontId::monospace(mono_sz),
                    egui::Color32::WHITE,
                );
                tp_card.text(
                    telem_card.min + egui::vec2(10.0, 34.0),
                    egui::Align2::LEFT_CENTER,
                    format!("{} • {} • {:03.0}°", mode_tag, rng_txt, hdg_deg),
                    egui::FontId::monospace(mono_sz),
                    theme::TEXT_PRIMARY,
                );
                let cam_row_txt = if show_cam2_dock {
                    format!(
                        "{}×{} • C1:{:.0} • C2:{:.0} fps",
                        src_w, src_h, snap.cam1_fps, snap.cam2_fps
                    )
                } else {
                    format!("{}×{} • {:.0} fps  [SET]", src_w, src_h, snap.cam1_fps)
                };
                let cam_row_rect = egui::Rect::from_min_size(
                    telem_card.min + egui::vec2(6.0, 42.0),
                    egui::vec2(telem_card.width() - 12.0, 19.0),
                );
                tp_card.text(
                    telem_card.min + egui::vec2(10.0, 52.0),
                    egui::Align2::LEFT_CENTER,
                    cam_row_txt,
                    egui::FontId::proportional(if compact_hud { 9.5 } else { 10.5 }),
                    theme::ACCENT_CYAN,
                );
                if ui
                    .interact(
                        cam_row_rect,
                        ui.id().with("hud_cam_res_btn"),
                        egui::Sense::click(),
                    )
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text("Click to change RPi camera resolution / FPS / quality live")
                    .clicked()
                {
                    if let Some(ref c) = snap.cam1_caps {
                        self.cam_req_width = c.active_width;
                        self.cam_req_height = c.active_height;
                        self.cam_req_fps = c.active_fps;
                        self.cam_req_quality = c.active_quality;
                    }
                    self.cam_ctrl_open = !self.cam_ctrl_open;
                }
                if self.cam_ctrl_open {
                    let modes = snap
                        .cam1_caps
                        .as_ref()
                        .filter(|c| !c.modes.is_empty())
                        .map(|c| c.modes.clone())
                        .unwrap_or_else(default_cam_modes);
                    egui::Area::new(ui.id().with("hud_cam_ctrl_pop"))
                        .order(egui::Order::Foreground)
                        .fixed_pos(egui::pos2(telem_card.left() - 244.0, telem_card.top()))
                        .show(ctx, |ui| {
                            egui::Frame::none()
                                .fill(theme::GLASS_CAPSULE)
                                .stroke(egui::Stroke::new(1.0_f32, theme::GLASS_STROKE))
                                .rounding(10.0)
                                .inner_margin(8.0)
                                .show(ui, |ui| {
                                    ui.set_width(224.0);
                                    ui.spacing_mut().slider_width = 132.0;
                                    ui.strong("Live Cam Stream Config");
                                    ui.horizontal_wrapped(|ui| {
                                        for m in modes.iter().take(6) {
                                            let sel = self.cam_req_width == m.width
                                                && self.cam_req_height == m.height;
                                            if ui
                                                .selectable_label(
                                                    sel,
                                                    format!("{}x{}", m.width, m.height),
                                                )
                                                .clicked()
                                            {
                                                self.cam_req_width = m.width;
                                                self.cam_req_height = m.height;
                                                self.cam_req_fps = self.cam_req_fps.min(m.max_fps);
                                            }
                                        }
                                    });
                                    ui.add(
                                        egui::Slider::new(&mut self.cam_req_fps, 2.0..=30.0)
                                            .text("FPS"),
                                    );
                                    ui.add(
                                        egui::Slider::new(&mut self.cam_req_quality, 25..=90)
                                            .text("Qual"),
                                    );
                                    ui.horizontal(|ui| {
                                        if ui.button("Apply Live").clicked() {
                                            let _ =
                                                self.bench_tx.send(BenchCommand::SetCamConfig {
                                                    cam_id: if self.swapped_cams { 1 } else { 0 },
                                                    width: self.cam_req_width,
                                                    height: self.cam_req_height,
                                                    fps: self.cam_req_fps,
                                                    quality: self.cam_req_quality,
                                                });
                                        }
                                        if ui.button("Close").clicked() {
                                            self.cam_ctrl_open = false;
                                        }
                                    });
                                });
                        });
                }
                let has_ext_hygro_src = snap.mav_msg_stats.iter().any(|s| {
                    s.count > 0
                        && (s.name == "HYGROMETER_SENSOR"
                            || (s.name == "NAMED_VALUE_FLOAT"
                                && s.last_fields.starts_with("hum_pct=")))
                });
                let is_no_rh_sentinel = snap.bme_chip_id == Some(0x58)
                    || (snap
                        .telemetry
                        .esp_humidity_pct
                        .map(|h| (h - 100.0).abs() < 0.05)
                        .unwrap_or(false)
                        && snap.bme_chip_id != Some(0x60)
                        && !has_ext_hygro_src);
                let atmo_src = if snap.bme_chip_id == Some(0x60) {
                    "BME"
                } else if snap.bme_chip_id == Some(0x58) {
                    "BMP"
                } else if snap.baro2_press_temp.is_some() {
                    "BARO2"
                } else if snap.baro1_press_temp.is_some() {
                    "FC"
                } else {
                    "ATMO"
                };
                let (atmo_line, atmo_col) = match (
                    snap.telemetry.esp_temp_c,
                    snap.telemetry.esp_pressure_hpa,
                    snap.telemetry.esp_humidity_pct,
                ) {
                    (Some(t), Some(pr), Some(rh)) if is_no_rh_sentinel => (
                        format!("{atmo_src} {t:.1}°C • {pr:.1}hPa • {rh:.0}%"),
                        theme::SEMANTIC_WARN,
                    ),
                    (Some(t), Some(pr), Some(rh)) => (
                        format!("{atmo_src} {t:.1}°C • {pr:.1}hPa • {rh:.0}%"),
                        theme::ACCENT_LIME,
                    ),
                    (Some(t), Some(pr), None) => (
                        format!("{atmo_src} {t:.1}°C • {pr:.1}hPa"),
                        theme::ACCENT_CYAN,
                    ),
                    (None, Some(pr), Some(rh)) => (
                        format!("{atmo_src} {pr:.1}hPa • {rh:.0}% RH"),
                        theme::ACCENT_CYAN,
                    ),
                    (Some(t), None, Some(rh)) => (
                        format!("{atmo_src} {t:.1}°C • {rh:.0}% RH"),
                        theme::ACCENT_LIME,
                    ),
                    (None, Some(pr), None) => {
                        (format!("{atmo_src} {pr:.1}hPa"), theme::TEXT_PRIMARY)
                    }
                    _ => ("ATMO NO DATA (I2C/PARAM)".to_string(), theme::TEXT_MUTED),
                };
                let atmo_dot_col = if snap.bme_chip_id == Some(0x60) {
                    theme::SEMANTIC_SAFE
                } else if is_no_rh_sentinel {
                    theme::SEMANTIC_WARN
                } else {
                    atmo_col
                };
                tp_card.circle_filled(telem_card.min + egui::vec2(13.0, 70.0), 3.0, atmo_dot_col);
                tp_card.text(
                    telem_card.min + egui::vec2(21.0, 70.0),
                    egui::Align2::LEFT_CENTER,
                    atmo_line,
                    egui::FontId::monospace(if compact_hud { 8.0 } else { 9.0 }),
                    atmo_col,
                );

                // Interactive POI | SNAP | REC Tactile Capsule Row with Vector Icons
                let act_bar = egui::Rect::from_min_size(
                    egui::pos2(outer_left, telem_card.bottom() + 8.0),
                    egui::vec2(outer_w, 36.0),
                );
                theme::paint_glass_card(p, act_bar, 10.0);
                let bw = (act_bar.width() - 8.0) / 3.0;
                for idx in 0..3 {
                    let r = egui::Rect::from_min_size(
                        egui::pos2(
                            act_bar.left() + 4.0 + idx as f32 * bw + 2.0,
                            act_bar.top() + 4.0,
                        ),
                        egui::vec2(bw - 4.0, act_bar.height() - 8.0),
                    );
                    let resp = ui
                        .interact(r, ui.id().with(("hud_act", idx)), egui::Sense::click())
                        .on_hover_cursor(egui::CursorIcon::PointingHand);
                    let rec_active = idx == 2 && self.recording;
                    p.rect_filled(
                        r,
                        7.0,
                        if rec_active {
                            egui::Color32::from_rgba_unmultiplied(127, 29, 29, 145)
                        } else if resp.hovered() {
                            egui::Color32::from_rgb(44, 52, 66)
                        } else {
                            theme::BG_ELEVATED
                        },
                    );
                    p.rect_stroke(
                        r,
                        7.0,
                        egui::Stroke::new(
                            1.0_f32,
                            if rec_active {
                                theme::SEMANTIC_CRIT
                            } else {
                                theme::GLASS_STROKE
                            },
                        ),
                    );
                    match idx {
                        0 => {
                            draw_micro_icon(
                                p,
                                egui::pos2(r.center().x - 16.0, r.center().y),
                                MicroIcon::Pin,
                                theme::TEXT_PRIMARY,
                            );
                            p.text(
                                egui::pos2(r.center().x + 6.0, r.center().y),
                                egui::Align2::CENTER_CENTER,
                                "POI",
                                egui::FontId::proportional(11.0),
                                egui::Color32::WHITE,
                            );
                        }
                        1 => {
                            draw_micro_icon(
                                p,
                                egui::pos2(r.center().x - 19.0, r.center().y),
                                MicroIcon::Camera,
                                theme::TEXT_PRIMARY,
                            );
                            p.text(
                                egui::pos2(r.center().x + 9.0, r.center().y),
                                egui::Align2::CENTER_CENTER,
                                "SNAP",
                                egui::FontId::proportional(11.0),
                                egui::Color32::WHITE,
                            );
                        }
                        _ => {
                            p.circle_filled(
                                egui::pos2(r.center().x - 16.0, r.center().y),
                                4.5,
                                if self.recording {
                                    theme::SEMANTIC_CRIT
                                } else {
                                    egui::Color32::from_rgb(239, 68, 68)
                                },
                            );
                            p.text(
                                egui::pos2(r.center().x + 7.0, r.center().y),
                                egui::Align2::CENTER_CENTER,
                                "REC",
                                egui::FontId::proportional(11.0),
                                if self.recording {
                                    theme::SEMANTIC_CRIT
                                } else {
                                    egui::Color32::WHITE
                                },
                            );
                        }
                    }
                    if resp.clicked() {
                        match idx {
                            0 => *trigger_poi = true,
                            1 => *trigger_snap = true,
                            _ => *trigger_rec = true,
                        }
                    }
                }

                // 4. BOTTOM-LEFT UNIFIED DOCK (Minimap only when 1-cam active, or Minimap + Cam 2 PiP)
                if show_cam2_dock
                    && snap.cam2_frame.is_some()
                    && self.layout_mode == CameraLayoutMode::Pip
                    && !self.pip_custom_pos
                {
                    // Keep pip_dock_rect completely transparent so WGPU Cam 2 shows at 100% brightness
                    theme::paint_glass_card(p, map_rect.expand(4.0), 10.0);
                    p.rect_stroke(
                        dual_dock,
                        12.0,
                        egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                    );
                } else {
                    theme::paint_glass_card(p, dual_dock, 12.0);
                }
                let n_pill = egui::Rect::from_min_size(
                    map_rect.min + egui::vec2(5.0, 5.0),
                    egui::vec2(50.0, 17.0),
                );
                if ui
                    .interact(
                        n_pill,
                        ui.id().with("gta6_north_nose"),
                        egui::Sense::click(),
                    )
                    .on_hover_text("Toggle Lock North (N) / Nose (HDG) [M]")
                    .clicked()
                {
                    self.map_nose_up = !self.map_nose_up;
                }
                let map_resp = ui
                    .interact(map_rect, ui.id().with("gta6_minimap"), egui::Sense::click())
                    .on_hover_text("Click: Cycle Dark/Satellite/Street • Scroll: Zoom");
                if map_resp.clicked() {
                    self.map_style = self.map_style.next();
                }
                if map_resp.hovered() {
                    let scroll_y = ctx.input(|i| i.raw_scroll_delta.y);
                    if scroll_y > 1.0 && self.map_zoom < 19 {
                        self.map_zoom += 1;
                    } else if scroll_y < -1.0 && self.map_zoom > 13 {
                        self.map_zoom -= 1;
                    }
                }
                let target_scale = (1.0 - (speed_smooth / 65.0).clamp(0.0, 0.45)).clamp(0.55, 1.0);
                let map_scale = self
                    .map_scale_spring
                    .step(target_scale, dt, 6.0, reduced_motion);
                let desired_rot = if self.map_nose_up {
                    -snap.telemetry.yaw_rad
                } else {
                    0.0
                };
                let mut delta = (desired_rot - self.map_rot_spring.value) % std::f32::consts::TAU;
                if delta > std::f32::consts::PI {
                    delta -= std::f32::consts::TAU;
                }
                if delta < -std::f32::consts::PI {
                    delta += std::f32::consts::TAU;
                }
                let target_rot = self.map_rot_spring.value + delta;
                let map_rot = self
                    .map_rot_spring
                    .step(target_rot, dt, 10.0, reduced_motion);
                if (map_rot - target_rot).abs() > 0.002 && !reduced_motion {
                    ctx.request_repaint();
                }
                draw_slippy_map_ex(
                    ctx,
                    p,
                    map_rect,
                    &mut self.map_tiles,
                    map_lat,
                    map_lon,
                    self.map_zoom,
                    self.map_style,
                    self.offline_only,
                    map_rot,
                    map_scale,
                );
                let mp = p.with_clip_rect(map_rect);
                let mc = map_rect.center();
                let mpp = (meters_per_pixel(map_lat, self.map_zoom).max(0.05) as f32)
                    / map_scale.max(0.4);
                let hover_mini_s =
                    predict_hover_seconds_remaining(&snap.telemetry, snap.r_int_ohm, cap_mah);
                let r_rth_mini =
                    ((hover_mini_s * 5.0 * 0.45).clamp(25.0, 2500.0) / mpp).clamp(26.0, 48.0);
                mp.circle_filled(
                    mc,
                    r_rth_mini,
                    egui::Color32::from_rgba_unmultiplied(0, 229, 255, 28),
                );
                mp.circle_stroke(
                    mc,
                    r_rth_mini,
                    egui::Stroke::new(1.6_f32, theme::ACCENT_CYAN),
                );
                let chevron_yaw = snap.telemetry.yaw_rad + map_rot;
                draw_quadrotor_icon(
                    &mp,
                    mc + egui::vec2(0.0, -7.0),
                    chevron_yaw,
                    8.5,
                    egui::Color32::WHITE,
                );
                let map_status_lbl = if has_gps_fix {
                    "SAFE RTH"
                } else {
                    "NO GPS • HOME"
                };
                let status_pill = egui::Rect::from_center_size(
                    mc + egui::vec2(0.0, 22.0),
                    egui::vec2(if has_gps_fix { 64.0 } else { 86.0 }, 16.0),
                );
                mp.rect_filled(status_pill, 5.0, theme::GLASS_CAPSULE);
                mp.rect_stroke(
                    status_pill,
                    5.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                mp.text(
                    status_pill.center(),
                    egui::Align2::CENTER_CENTER,
                    map_status_lbl,
                    egui::FontId::proportional(8.8),
                    egui::Color32::WHITE,
                );
                p.rect_stroke(
                    map_rect,
                    7.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                p.rect_filled(n_pill, 5.0, theme::GLASS_CAPSULE);
                p.rect_stroke(n_pill, 5.0, egui::Stroke::new(1.0_f32, theme::GLASS_STROKE));
                p.text(
                    n_pill.center(),
                    egui::Align2::CENTER_CENTER,
                    if self.map_nose_up { "HDG" } else { "N / HDG" },
                    egui::FontId::proportional(9.5),
                    egui::Color32::WHITE,
                );

                // Small 1-Cam / Dual Focus pill on Minimap top-right corner
                let cam_mode_pill = egui::Rect::from_min_size(
                    egui::pos2(map_rect.right() - 56.0, map_rect.top() + 5.0),
                    egui::vec2(50.0, 16.0),
                );
                p.rect_filled(cam_mode_pill, 5.0, theme::GLASS_CAPSULE);
                p.rect_stroke(
                    cam_mode_pill,
                    5.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                p.text(
                    cam_mode_pill.center(),
                    egui::Align2::CENTER_CENTER,
                    self.cam_view_mode.label(),
                    egui::FontId::proportional(8.8),
                    theme::ACCENT_CYAN,
                );
                if ui
                    .interact(
                        cam_mode_pill,
                        ui.id().with("dock_cam_view_btn"),
                        egui::Sense::click(),
                    )
                    .on_hover_cursor(egui::CursorIcon::PointingHand)
                    .on_hover_text("Cycle Camera Focus: Auto / 1-Cam / Dual")
                    .clicked()
                {
                    self.cam_view_mode = self.cam_view_mode.next();
                }

                // Right slot of Bottom-Left Dual Dock: Cam 2 PiP / SWAP & SPLIT (hidden when 1-cam focused)
                if show_cam2_dock {
                    if snap.cam2_frame.is_none()
                        || self.layout_mode != CameraLayoutMode::Pip
                        || self.pip_custom_pos
                    {
                        p.rect_filled(pip_dock_rect, 7.0, egui::Color32::from_rgb(12, 15, 20));
                        p.text(
                            pip_dock_rect.center() + egui::vec2(0.0, -7.0),
                            egui::Align2::CENTER_CENTER,
                            if self.pip_custom_pos {
                                "CAM 2 DETACHED"
                            } else {
                                "CAM 2 STANDBY"
                            },
                            egui::FontId::proportional(10.5),
                            theme::TEXT_MUTED,
                        );
                        if !self.pip_custom_pos {
                            p.text(
                                pip_dock_rect.center() + egui::vec2(0.0, 9.0),
                                egui::Align2::CENTER_CENTER,
                                "UDP :5601",
                                egui::FontId::monospace(8.5),
                                egui::Color32::from_rgb(82, 92, 108),
                            );
                        }
                    }
                    p.rect_stroke(
                        pip_dock_rect,
                        7.0,
                        egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                    );
                    let swap_split_rect = egui::Rect::from_min_size(
                        egui::pos2(pip_dock_rect.right() - 92.0, pip_dock_rect.bottom() - 22.0),
                        egui::vec2(87.0, 18.0),
                    );
                    p.rect_filled(swap_split_rect, 5.0, theme::GLASS_CAPSULE);
                    p.rect_stroke(
                        swap_split_rect,
                        5.0,
                        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
                    );
                    p.text(
                        swap_split_rect.center(),
                        egui::Align2::CENTER_CENTER,
                        "SWAP / SPLIT",
                        egui::FontId::proportional(9.5),
                        egui::Color32::WHITE,
                    );
                    let ss_resp = ui.interact(
                        swap_split_rect,
                        ui.id().with("swap_split_dock"),
                        egui::Sense::click(),
                    );
                    if ss_resp.clicked() {
                        self.swapped_cams = !self.swapped_cams;
                        let _ = self.cam_swap_tx.send(self.swapped_cams);
                    } else if ss_resp.secondary_clicked() {
                        self.layout_mode = self.layout_mode.next();
                    }
                }

                // 5. BOTTOM-RIGHT DUAL CIRCULAR FLIGHT DIALS
                let sc = egui::pos2(vid_rect.right() - 190.0, vid_rect.bottom() - 72.0);
                let wc = egui::pos2(vid_rect.right() - 72.0, vid_rect.bottom() - 72.0);
                let dr = 47.0_f32;
                p.circle_filled(sc, dr + 4.0, theme::GLASS_CAPSULE);
                p.circle_stroke(
                    sc,
                    dr + 4.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                draw_arc(
                    p,
                    sc,
                    dr - 2.0,
                    135.0,
                    405.0,
                    egui::Stroke::new(
                        3.0_f32,
                        egui::Color32::from_rgba_unmultiplied(255, 255, 255, 70),
                    ),
                );
                let spd_frac = (speed_smooth / 100.0).clamp(0.0, 1.0);
                if spd_frac > 0.01 {
                    draw_arc(
                        p,
                        sc,
                        dr - 2.0,
                        135.0,
                        135.0 + 270.0 * spd_frac,
                        egui::Stroke::new(5.5_f32, theme::ACCENT_CYAN),
                    );
                }
                p.text(
                    sc + egui::vec2(0.0, -7.0),
                    egui::Align2::CENTER_CENTER,
                    format!("{speed_smooth:.0}"),
                    egui::FontId::proportional(28.0),
                    egui::Color32::WHITE,
                );
                p.text(
                    sc + egui::vec2(0.0, 17.0),
                    egui::Align2::CENTER_CENTER,
                    "KM/H",
                    egui::FontId::proportional(10.5),
                    theme::TEXT_MUTED,
                );

                // Wind Compass Dial with perimeter ticks + cardinal label
                p.circle_filled(wc, dr + 4.0, theme::GLASS_CAPSULE);
                p.circle_stroke(
                    wc,
                    dr + 4.0,
                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                );
                for i in 0..12 {
                    let a = (i as f32 * 30.0).to_radians();
                    let r_in = if i % 3 == 0 { dr - 5.0 } else { dr - 2.0 };
                    let dir = egui::vec2(a.cos(), a.sin());
                    p.line_segment(
                        [wc + dir * r_in, wc + dir * (dr + 1.0)],
                        egui::Stroke::new(
                            if i % 3 == 0 { 1.3_f32 } else { 0.8_f32 },
                            egui::Color32::from_rgba_unmultiplied(
                                220,
                                230,
                                245,
                                if i % 3 == 0 { 170 } else { 80 },
                            ),
                        ),
                    );
                }
                let has_wind_rx = snap
                    .mav_msg_stats
                    .iter()
                    .any(|s| s.name == "WIND" && s.count > 0);
                // ArduPilot WIND.direction is meteorological FROM (0=N, 90=E); rim mark shows FROM, arrow points TO flow
                let from_rad = (snap.wind.dir_deg - 90.0).to_radians();
                let flow_rad = (snap.wind.dir_deg + 90.0).to_radians();
                let dial_col = if has_wind_rx {
                    theme::ACCENT_CYAN
                } else {
                    theme::TEXT_MUTED
                };
                let from_pt =
                    wc + egui::vec2(from_rad.cos() * (dr - 4.0), from_rad.sin() * (dr - 4.0));
                let tip_pt =
                    wc + egui::vec2(flow_rad.cos() * (dr - 8.0), flow_rad.sin() * (dr - 8.0));
                p.circle_filled(from_pt, 2.3, dial_col);
                if has_wind_rx && snap.wind.speed_mps > 0.05 {
                    p.line_segment(
                        [
                            wc + egui::vec2(from_rad.cos() * 14.0, from_rad.sin() * 14.0),
                            wc + egui::vec2(
                                from_rad.cos() * (dr - 7.0),
                                from_rad.sin() * (dr - 7.0),
                            ),
                        ],
                        egui::Stroke::new(1.2_f32, dial_col),
                    );
                    p.line_segment(
                        [
                            wc + egui::vec2(flow_rad.cos() * 14.0, flow_rad.sin() * 14.0),
                            tip_pt,
                        ],
                        egui::Stroke::new(2.0_f32, dial_col),
                    );
                    p.circle_filled(tip_pt, 3.0, dial_col);
                }
                p.text(
                    wc + egui::vec2(0.0, -3.0),
                    egui::Align2::CENTER_CENTER,
                    format!("{:.1} m/s", snap.wind.speed_mps),
                    egui::FontId::proportional(13.0),
                    egui::Color32::WHITE,
                );
                let wind_lbl = if !has_wind_rx {
                    if snap.telemetry.telemetry_live {
                        "NO WIND".to_string()
                    } else {
                        "--".to_string()
                    }
                } else if snap.wind.speed_mps <= 0.05 {
                    "STATIC".to_string()
                } else {
                    format!("FROM {}", wind_cardinal(snap.wind.dir_deg))
                };
                p.text(
                    wc + egui::vec2(0.0, 16.0),
                    egui::Align2::CENTER_CENTER,
                    wind_lbl,
                    egui::FontId::proportional(10.0),
                    theme::TEXT_MUTED,
                );

                // 6. CENTER SIGHTLINE: LUMINOUS AR RIBBON + VELOCITY VECTOR + KIROSHI DETECTIONS
                if self.show_ar_path {
                    let p0 = egui::pos2(
                        vid_rect.left() + vid_rect.width() * 0.25,
                        vid_rect.top() + vid_rect.height() * 0.65,
                    );
                    let p1 = egui::pos2(
                        vid_rect.left() + vid_rect.width() * 0.57,
                        vid_rect.top() + vid_rect.height() * 0.48,
                    );
                    let mut path_pts = Vec::with_capacity(28);
                    for i in 0..=27 {
                        let t = i as f32 / 27.0;
                        let x = p0.x + (p1.x - p0.x) * t;
                        let base_y = p0.y + (p1.y - p0.y) * t;
                        let wave = (t * std::f32::consts::PI * 2.5).sin() * 14.0 * (1.0 - t * 0.6);
                        path_pts.push(egui::pos2(x, base_y + wave));
                    }
                    p.add(egui::Shape::line(
                        path_pts.clone(),
                        egui::Stroke::new(
                            6.0_f32,
                            egui::Color32::from_rgba_unmultiplied(217, 249, 77, 48),
                        ),
                    ));
                    p.add(egui::Shape::line(
                        path_pts,
                        egui::Stroke::new(2.0_f32, theme::ACCENT_LIME),
                    ));
                    for (pin_pos, lbl) in [(p0, "P1"), (p1, "Z1")] {
                        p.circle_filled(pin_pos, 4.5, theme::ACCENT_LIME);
                        draw_pill_label(
                            p,
                            pin_pos + egui::vec2(-16.0, -24.0),
                            lbl,
                            theme::ACCENT_LIME,
                        );
                    }
                }

                let cam1_center_x = match self.layout_mode {
                    CameraLayoutMode::SplitH => vid_rect.left() + vid_rect.width() * 0.25,
                    CameraLayoutMode::Focus70_30 => vid_rect.left() + vid_rect.width() * 0.35,
                    _ => vid_rect.center().x,
                };
                let cam1_center_y = match self.layout_mode {
                    CameraLayoutMode::SplitV => vid_rect.top() + vid_rect.height() * 0.25,
                    _ => vid_rect.center().y,
                };
                let body_lat_mps = snap.telemetry.vx_mps * snap.telemetry.yaw_rad.cos()
                    - snap.telemetry.vy_mps * snap.telemetry.yaw_rad.sin();
                let vv_pos = egui::pos2(
                    cam1_center_x + (body_lat_mps * 6.5).clamp(-90.0, 90.0),
                    cam1_center_y
                        + ((agl_smooth - snap.telemetry.agl_ft) * 14.0 + pitch * 42.0)
                            .clamp(-70.0, 70.0),
                );
                let vv_col = egui::Color32::from_rgba_unmultiplied(0, 229, 255, 225);
                p.circle_stroke(vv_pos, 6.5, egui::Stroke::new(1.5_f32, vv_col));
                p.line_segment(
                    [
                        vv_pos + egui::vec2(-15.0, 0.0),
                        vv_pos + egui::vec2(-6.5, 0.0),
                    ],
                    egui::Stroke::new(1.5_f32, vv_col),
                );
                p.line_segment(
                    [
                        vv_pos + egui::vec2(6.5, 0.0),
                        vv_pos + egui::vec2(15.0, 0.0),
                    ],
                    egui::Stroke::new(1.5_f32, vv_col),
                );
                p.line_segment(
                    [
                        vv_pos + egui::vec2(0.0, -6.5),
                        vv_pos + egui::vec2(0.0, -13.0),
                    ],
                    egui::Stroke::new(1.5_f32, vv_col),
                );
                if snap.cam1_frame.is_none() && self.layout_mode != CameraLayoutMode::Cam2Only {
                    let standby_pill = egui::Rect::from_center_size(
                        egui::pos2(cam1_center_x, cam1_center_y + 118.0),
                        egui::vec2(214.0, 24.0),
                    );
                    theme::paint_glass_card(p, standby_pill, 12.0);
                    p.text(
                        standby_pill.center(),
                        egui::Align2::CENTER_CENTER,
                        "CAM 1 STANDBY  •  UDP :5600",
                        egui::FontId::monospace(9.5),
                        theme::TEXT_MUTED,
                    );
                }

                // Kill Switch Activated Alert Banner + GeoFence Proximity + ADS-B
                if kill_activated {
                    let reason = if snap.lora.state == KillSwitchState::Triggered {
                        format!(
                            "LoRa RF {:.1} MHz ({} dBm)",
                            snap.lora.freq_mhz, snap.lora.rssi_dbm
                        )
                    } else {
                        snap.telemetry
                            .fc_kill_reason
                            .clone()
                            .unwrap_or_else(|| "FC Emergency E-Stop".to_string())
                    };
                    draw_pill_label(
                        p,
                        egui::pos2(vid_rect.center().x - 165.0, vid_rect.top() + 86.0),
                        &format!("KILL SWITCH ACTIVATED — {reason}"),
                        theme::SEMANTIC_CRIT,
                    );
                }
                if let Some(d_fence) = distance_to_fence_m(
                    snap.telemetry.gps_lat,
                    snap.telemetry.gps_lon,
                    &self.fence_points,
                ) {
                    if d_fence < 15.0 {
                        draw_pill_label(
                            p,
                            egui::pos2(vid_rect.center().x - 85.0, vid_rect.top() + 58.0),
                            &format!("FENCE PROXIMITY: {d_fence:.1} m"),
                            theme::SEMANTIC_CRIT,
                        );
                    }
                }
                for ad in &snap.adsb_targets {
                    let d_m = haversine_m(
                        snap.telemetry.gps_lat,
                        snap.telemetry.gps_lon,
                        ad.lat,
                        ad.lon,
                    );
                    if d_m < 2000.0 {
                        draw_pill_label(
                            p,
                            egui::pos2(vid_rect.center().x - 95.0, vid_rect.top() + 80.0),
                            &format!("ADS-B {} {:.0}m ALT {:.0}m", ad.callsign, d_m, ad.alt_m),
                            theme::SEMANTIC_WARN,
                        );
                        break;
                    }
                }
                if let Some((ref msg, ts)) = self.snap_toast {
                    if ts.elapsed().as_secs_f32() < 2.5 {
                        draw_pill_label(
                            p,
                            egui::pos2(vid_rect.center().x - 75.0, vid_rect.top() + 80.0),
                            msg,
                            theme::ACCENT_LIME,
                        );
                    }
                }

                // Kiroshi Target Detections with Non-Overlapping Exclusion Zones
                let cam1_pane = match self.layout_mode {
                    CameraLayoutMode::SplitH => egui::Rect::from_min_max(
                        vid_rect.min,
                        egui::pos2(
                            vid_rect.left() + vid_rect.width() * 0.499,
                            vid_rect.bottom(),
                        ),
                    ),
                    CameraLayoutMode::SplitV => egui::Rect::from_min_max(
                        vid_rect.min,
                        egui::pos2(vid_rect.right(), vid_rect.top() + vid_rect.height() * 0.498),
                    ),
                    CameraLayoutMode::Focus70_30 => egui::Rect::from_min_max(
                        vid_rect.min,
                        egui::pos2(
                            vid_rect.left() + vid_rect.width() * 0.699,
                            vid_rect.bottom(),
                        ),
                    ),
                    CameraLayoutMode::Cam2Only => egui::Rect::NOTHING,
                    _ => vid_rect,
                };
                let cam1_draw_rect = if let Some(ref f) = snap.cam1_frame {
                    if cam1_pane == egui::Rect::NOTHING {
                        egui::Rect::NOTHING
                    } else {
                        let box_aspect = cam1_pane.width() / cam1_pane.height().max(1.0);
                        let tex_aspect = f.width.max(1) as f32 / f.height.max(1) as f32;
                        if box_aspect > tex_aspect {
                            let w = cam1_pane.height() * tex_aspect;
                            egui::Rect::from_center_size(
                                cam1_pane.center(),
                                egui::vec2(w, cam1_pane.height()),
                            )
                        } else {
                            let h = cam1_pane.width() / tex_aspect;
                            egui::Rect::from_center_size(
                                cam1_pane.center(),
                                egui::vec2(cam1_pane.width(), h),
                            )
                        }
                    }
                } else {
                    cam1_pane
                };
                if cam1_draw_rect != egui::Rect::NOTHING {
                    let excl_bl = dual_dock.expand(6.0);
                    let excl_br = egui::Rect::from_min_max(
                        egui::pos2(vid_rect.right() - 240.0, vid_rect.bottom() - 165.0),
                        vid_rect.max,
                    );
                    let excl_tr = egui::Rect::from_min_max(
                        egui::pos2(loupe_rect.left() - 12.0, vid_rect.top()),
                        egui::pos2(vid_rect.right(), act_bar.bottom() + 8.0),
                    );
                    let scan_t = (self.start_time.elapsed().as_secs_f32() * 1.4).fract();

                    for b in &snap.detections.boxes {
                        let x0 = cam1_draw_rect.left() + b.bbox_norm[0] * cam1_draw_rect.width();
                        let y0 = cam1_draw_rect.top() + b.bbox_norm[1] * cam1_draw_rect.height();
                        let x1 = cam1_draw_rect.left() + b.bbox_norm[2] * cam1_draw_rect.width();
                        let y1 = cam1_draw_rect.top() + b.bbox_norm[3] * cam1_draw_rect.height();
                        let c_len = ((x1 - x0).min(y1 - y0) * 0.25).clamp(8.0, 20.0);
                        let is_pinned = self.pinned_target_id == Some(b.id);
                        let box_col = if is_pinned {
                            theme::ACCENT_CYAN
                        } else {
                            theme::ACCENT_LIME
                        };
                        let st =
                            egui::Stroke::new(if is_pinned { 2.4_f32 } else { 1.8_f32 }, box_col);
                        p.line_segment([egui::pos2(x0, y0), egui::pos2(x0 + c_len, y0)], st);
                        p.line_segment([egui::pos2(x0, y0), egui::pos2(x0, y0 + c_len)], st);
                        p.line_segment([egui::pos2(x1, y0), egui::pos2(x1 - c_len, y0)], st);
                        p.line_segment([egui::pos2(x1, y0), egui::pos2(x1, y0 + c_len)], st);
                        p.line_segment([egui::pos2(x0, y1), egui::pos2(x0 + c_len, y1)], st);
                        p.line_segment([egui::pos2(x0, y1), egui::pos2(x0, y1 - c_len)], st);
                        p.line_segment([egui::pos2(x1, y1), egui::pos2(x1 - c_len, y1)], st);
                        p.line_segment([egui::pos2(x1, y1), egui::pos2(x1, y1 - c_len)], st);
                        if is_pinned {
                            let scan_y = y0 + (y1 - y0) * scan_t;
                            p.line_segment(
                                [egui::pos2(x0 + 3.0, scan_y), egui::pos2(x1 - 3.0, scan_y)],
                                egui::Stroke::new(1.4_f32, theme::ACCENT_CYAN),
                            );
                        }
                        let mut px = x0.clamp(
                            cam1_draw_rect.left() + 82.0,
                            (vid_rect.right() - 165.0).max(cam1_draw_rect.left() + 82.0),
                        );
                        let mut py = (y0 - 22.0).max(vid_rect.top() + 56.0);
                        let probe_rect =
                            egui::Rect::from_min_size(egui::pos2(px, py), egui::vec2(148.0, 20.0));
                        if probe_rect.intersects(excl_br) {
                            py = excl_br.top() - 24.0;
                        } else if probe_rect.intersects(excl_bl) {
                            py = excl_bl.top() - 24.0;
                        } else if probe_rect.intersects(excl_tr) {
                            px = (excl_tr.left() - 154.0).max(cam1_draw_rect.left() + 82.0);
                        }
                        let pill_pos = egui::pos2(px, py);
                        let pill_txt =
                            format!("TARGET #{} {} {:.0}%", b.id, b.label, b.confidence * 100.0);
                        draw_pill_label(p, pill_pos, &pill_txt, box_col);
                        if ui
                            .interact(
                                egui::Rect::from_min_size(pill_pos, egui::vec2(150.0, 20.0)),
                                ui.id().with(("det_pill", b.id)),
                                egui::Sense::click(),
                            )
                            .clicked()
                        {
                            self.pinned_target_id = if is_pinned { None } else { Some(b.id) };
                        }
                    }
                }

                // 7. CENTERED FLOATING COMMAND CAPSULE (centered in bottom gap so it never overlaps dual_dock or dials)
                let cap_cx =
                    if compact_hud && (dual_dock.right() + 12.0 + cap_w + 12.0) <= dials_left_x {
                        (dual_dock.right() + dials_left_x) * 0.5
                    } else {
                        vid_rect.center().x
                    };
                let capsule = egui::Rect::from_center_size(
                    egui::pos2(cap_cx, vid_rect.bottom() - 34.0),
                    egui::vec2(cap_w, 40.0),
                );
                draw_floating_capsule_dock(ui, capsule, &mut self.active_tab, dock_pill_x_unused);
            });
    }
}
