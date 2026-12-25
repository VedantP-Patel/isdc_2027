use crate::map_tiles::{draw_slippy_map, enumerate_area_tiles, meters_per_pixel};
use crate::mission_geo::{
    compute_camera_footprint, compute_gsd_cm_px, export_qgc_plan_json, export_qgc_wpl_110,
    generate_corridor_scan, generate_facade_scan, generate_orbit_pattern, generate_survey_grid, haversine_m,
    latlon_to_screen, screen_to_latlon,
};
use crate::widgets::{
    bento_card, draw_corner_brackets, draw_floating_capsule_dock, draw_micro_icon, draw_pill_label,
    draw_quadrotor_icon, MicroIcon,
};
use crate::{theme, BenchCommand, GcsApp, HudSnapshot, MapEditMode, WaypointItem};
use eframe::egui;
use gcs_autopilot::{is_valid_gps_coord, predict_hover_seconds_remaining, OperatingMode};
use gcs_vision::postprocess::build_mars_report;
use gcs_vision::recorder::BookmarkRecord;
use std::path::PathBuf;
use std::sync::atomic::Ordering;

impl GcsApp {
    pub(crate) fn render_map_tab(
        &mut self,
        ctx: &egui::Context,
        snap: &HudSnapshot,
        tab_t: f32,
        speed_smooth: f32,
        dock_pill_x_unused: f32,
    ) {
        // Concept 4: Spatial MAP & Mission Planner Studio (72% Interactive Map Canvas + 28% Frosted Inspector)
        egui::CentralPanel::default()
            .frame(
                egui::Frame::none().fill(theme::BG_CANVAS).inner_margin(egui::Margin::symmetric(12.0, 8.0)),
            )
            .show(ctx, |ui| {
                ui.set_opacity(tab_t.clamp(0.15, 1.0));
                let bat_pct = snap.telemetry.battery_remaining_pct.min(100);
                let cap_mah = snap.fc_params.get("BATT_CAPACITY").copied().unwrap_or(5200.0);
                let hover_s_map = predict_hover_seconds_remaining(&snap.telemetry, snap.r_int_ohm, cap_mah);
                let total_dist_m: f64 = self
                    .waypoints
                    .windows(2)
                    .map(|w| haversine_m(w[0].lat, w[0].lon, w[1].lat, w[1].lon))
                    .sum();

                // Top Mission Header Bar (Concept 4)
                ui.horizontal(|ui| {
                    ui.label(
                        egui::RichText::new("MISSION PLANNER")
                            .font(egui::FontId::proportional(12.5))
                            .strong()
                            .color(theme::ACCENT_CYAN),
                    );
                    ui.label(egui::RichText::new("•").color(theme::TEXT_MUTED));
                    ui.label(
                        egui::RichText::new(if snap.mavlink_packets > 0 {
                            "ACTIVE SURVEY"
                        } else {
                            "PRE-FLIGHT PLANNING"
                        })
                        .font(egui::FontId::proportional(11.5))
                        .color(if snap.mavlink_packets > 0 {
                            theme::SEMANTIC_SAFE
                        } else {
                            theme::ACCENT_LIME
                        }),
                    );
                    ui.label(
                        egui::RichText::new(format!(
                            "// {:.4}°N  {:.4}°E",
                            self.map_center_lat, self.map_center_lon
                        ))
                        .font(egui::FontId::monospace(10.5))
                        .color(theme::TEXT_MUTED),
                    );
                    ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                        ui.label(
                            egui::RichText::new(format!(
                                "BAT {}%   •   MESH-NODE {}   •   {} WPs ({:.0}m)   •   GSD {:.2} cm/px",
                                bat_pct,
                                snap.nodes.len(),
                                self.waypoints.len(),
                                total_dist_m,
                                compute_gsd_cm_px(self.survey_alt_m)
                            ))
                            .font(egui::FontId::monospace(10.5))
                            .color(theme::TEXT_PRIMARY),
                        );
                    });
                });
                ui.add_space(6.0);

                let full_avail = ui.available_rect_before_wrap();
                let sidebar_w = (full_avail.width() * 0.28).clamp(328.0, 392.0);
                let map_pane_w = (full_avail.width() - sidebar_w - 10.0).max(400.0);

                ui.horizontal_top(|ui| {
                    // LEFT (~72%): Full-Height Spatial Terrain Map Canvas + Floating Overlays + Bottom Dock
                    ui.allocate_ui_with_layout(
                        egui::vec2(map_pane_w, full_avail.height()),
                        egui::Layout::top_down(egui::Align::Min),
                        |ui| {
                            let (map_rect, resp) = ui.allocate_exact_size(
                                egui::vec2(map_pane_w, full_avail.height()),
                                egui::Sense::click_and_drag(),
                            );
                            let p = ui.painter_at(map_rect);
                            draw_slippy_map(
                                ctx,
                                &p,
                                map_rect,
                                &mut self.map_tiles,
                                self.map_center_lat,
                                self.map_center_lon,
                                self.map_zoom,
                                self.map_style,
                                self.offline_only,
                            );

                            // Vector Overlays clipped strictly inside map_rect
                            {
                                let mp = p.with_clip_rect(map_rect);
                                let mpp =
                                    meters_per_pixel(self.map_center_lat, self.map_zoom).max(0.05) as f32;
                                let c = map_rect.center();

                                // Subtle coordinate planning grid overlay (Concept 4)
                                let grid_step = 96.0_f32;
                                let grid_col = egui::Color32::from_rgba_unmultiplied(255, 255, 255, 16);
                                let mut gx = map_rect.left() + grid_step * 0.7;
                                while gx < map_rect.right() {
                                    mp.line_segment(
                                        [egui::pos2(gx, map_rect.top()), egui::pos2(gx, map_rect.bottom())],
                                        egui::Stroke::new(1.0_f32, grid_col),
                                    );
                                    gx += grid_step;
                                }
                                let mut gy = map_rect.top() + grid_step * 0.7;
                                while gy < map_rect.bottom() {
                                    mp.line_segment(
                                        [egui::pos2(map_rect.left(), gy), egui::pos2(map_rect.right(), gy)],
                                        egui::Stroke::new(1.0_f32, grid_col),
                                    );
                                    gy += grid_step;
                                }

                                // Offline Area Bounding Box with clean corner brackets (Concept 4)
                                let half_area = ((self.area_radius_m as f32) / mpp)
                                    .clamp(24.0, map_rect.width().min(map_rect.height()) * 0.44);
                                let area_box = egui::Rect::from_center_size(
                                    c,
                                    egui::vec2(half_area * 2.0, half_area * 2.0),
                                );
                                mp.rect_filled(
                                    area_box,
                                    2.0,
                                    egui::Color32::from_rgba_unmultiplied(15, 23, 42, 22),
                                );
                                mp.rect_stroke(
                                    area_box,
                                    2.0,
                                    egui::Stroke::new(
                                        1.0_f32,
                                        egui::Color32::from_rgba_unmultiplied(226, 232, 240, 95),
                                    ),
                                );
                                draw_corner_brackets(
                                    &mp,
                                    area_box,
                                    10.0,
                                    egui::Stroke::new(
                                        1.8_f32,
                                        egui::Color32::from_rgba_unmultiplied(240, 244, 248, 200),
                                    ),
                                );
                                mp.text(
                                    area_box.min + egui::vec2(8.0, 6.0),
                                    egui::Align2::LEFT_TOP,
                                    format!("OFFLINE AREA ({:.0}m)", self.area_radius_m),
                                    egui::FontId::proportional(10.0),
                                    egui::Color32::from_rgba_unmultiplied(232, 238, 248, 220),
                                );

                                let (drone_lat, drone_lon) =
                                    if is_valid_gps_coord(snap.telemetry.gps_lat, snap.telemetry.gps_lon) {
                                        (snap.telemetry.gps_lat, snap.telemetry.gps_lon)
                                    } else {
                                        (self.map_center_lat, self.map_center_lon)
                                    };
                                // Safe RTH Battery Reach Ring with soft cyan aura centered on drone
                                let rth_m = (hover_s_map * 5.0 * 0.45).clamp(25.0, 2500.0);
                                let drone_sp = latlon_to_screen(
                                    drone_lat,
                                    drone_lon,
                                    self.map_center_lat,
                                    self.map_center_lon,
                                    self.map_zoom,
                                    map_rect,
                                );
                                let r_rth_px = (rth_m / mpp).clamp(22.0, 520.0);
                                let rth_col = if hover_s_map < 180.0 {
                                    theme::SEMANTIC_WARN
                                } else {
                                    theme::ACCENT_CYAN
                                };
                                mp.circle_stroke(
                                    drone_sp,
                                    r_rth_px,
                                    egui::Stroke::new(
                                        6.0_f32,
                                        egui::Color32::from_rgba_unmultiplied(0, 229, 255, 28),
                                    ),
                                );
                                mp.circle_stroke(drone_sp, r_rth_px, egui::Stroke::new(1.8_f32, rth_col));
                                mp.text(
                                    drone_sp + egui::vec2(0.0, -r_rth_px.min(map_rect.height() * 0.44) - 6.0),
                                    egui::Align2::CENTER_BOTTOM,
                                    format!("SAFE RTH REACH ({rth_m:.0}m)"),
                                    egui::FontId::proportional(10.0),
                                    rth_col,
                                );

                                // Glowing Double-Stroke GeoFence (avoids bowtie artifacts on concave clicks!)
                                if self.fence_points.len() >= 2 {
                                    let mut pts: Vec<egui::Pos2> = self
                                        .fence_points
                                        .iter()
                                        .map(|&(la, lo)| {
                                            latlon_to_screen(
                                                la,
                                                lo,
                                                self.map_center_lat,
                                                self.map_center_lon,
                                                self.map_zoom,
                                                map_rect,
                                            )
                                        })
                                        .collect();
                                    if pts.len() >= 3 {
                                        pts.push(pts[0]);
                                    }
                                    mp.add(egui::Shape::line(
                                        pts.clone(),
                                        egui::Stroke::new(
                                            6.0_f32,
                                            egui::Color32::from_rgba_unmultiplied(239, 68, 68, 48),
                                        ),
                                    ));
                                    mp.add(egui::Shape::line(
                                        pts,
                                        egui::Stroke::new(2.0_f32, theme::SEMANTIC_CRIT),
                                    ));
                                }
                                for &(la, lo) in &self.fence_points {
                                    let sp = latlon_to_screen(
                                        la,
                                        lo,
                                        self.map_center_lat,
                                        self.map_center_lon,
                                        self.map_zoom,
                                        map_rect,
                                    );
                                    mp.circle_filled(sp, 4.0, theme::BG_DOCK);
                                    mp.circle_stroke(
                                        sp,
                                        4.0,
                                        egui::Stroke::new(1.8_f32, theme::SEMANTIC_CRIT),
                                    );
                                }

                                // Rally Points
                                for (i, &(la, lo)) in self.rally_points.iter().enumerate() {
                                    let sp = latlon_to_screen(
                                        la,
                                        lo,
                                        self.map_center_lat,
                                        self.map_center_lon,
                                        self.map_zoom,
                                        map_rect,
                                    );
                                    mp.circle_filled(sp, 5.5, theme::SEMANTIC_WARN);
                                    mp.text(
                                        sp + egui::vec2(8.0, -8.0),
                                        egui::Align2::LEFT_CENTER,
                                        format!("R{}", i + 1),
                                        egui::FontId::proportional(10.5),
                                        theme::SEMANTIC_WARN,
                                    );
                                }

                                // Waypoints & Flight Path
                                let wp_pts: Vec<egui::Pos2> = self
                                    .waypoints
                                    .iter()
                                    .map(|w| {
                                        latlon_to_screen(
                                            w.lat,
                                            w.lon,
                                            self.map_center_lat,
                                            self.map_center_lon,
                                            self.map_zoom,
                                            map_rect,
                                        )
                                    })
                                    .collect();
                                if wp_pts.len() >= 2 {
                                    mp.add(egui::Shape::line(
                                        wp_pts.clone(),
                                        egui::Stroke::new(
                                            6.0_f32,
                                            egui::Color32::from_rgba_unmultiplied(34, 197, 94, 42),
                                        ),
                                    ));
                                    mp.add(egui::Shape::line(
                                        wp_pts.clone(),
                                        egui::Stroke::new(2.2_f32, theme::SEMANTIC_SAFE),
                                    ));
                                }
                                for (idx, sp) in wp_pts.iter().enumerate() {
                                    mp.circle_filled(*sp, 5.5, theme::SEMANTIC_SAFE);
                                    mp.circle_stroke(*sp, 5.5, egui::Stroke::new(1.5_f32, theme::BG_DOCK));
                                    mp.text(
                                        *sp + egui::vec2(-10.0, -8.0),
                                        egui::Align2::RIGHT_CENTER,
                                        format!("WP{}", idx + 1),
                                        egui::FontId::proportional(10.5),
                                        egui::Color32::WHITE,
                                    );
                                }

                                // Camera Footprint Polygon
                                let fp_coords = compute_camera_footprint(
                                    drone_lat,
                                    drone_lon,
                                    (snap.telemetry.agl_ft / 3.28084).max(3.0),
                                    snap.telemetry.yaw_rad,
                                );
                                let fp_pts: Vec<egui::Pos2> = fp_coords
                                    .iter()
                                    .map(|&(la, lo)| {
                                        latlon_to_screen(
                                            la,
                                            lo,
                                            self.map_center_lat,
                                            self.map_center_lon,
                                            self.map_zoom,
                                            map_rect,
                                        )
                                    })
                                    .collect();
                                mp.add(egui::Shape::convex_polygon(
                                    fp_pts,
                                    egui::Color32::from_rgba_unmultiplied(56, 189, 248, 42),
                                    egui::Stroke::new(1.4_f32, theme::ACCENT_CYAN),
                                ));

                                // POIs, Multi-Pos, ADS-B
                                for &(la, lo, ref lbl) in &self.pinpoints {
                                    let sp = latlon_to_screen(
                                        la,
                                        lo,
                                        self.map_center_lat,
                                        self.map_center_lon,
                                        self.map_zoom,
                                        map_rect,
                                    );
                                    mp.circle_filled(sp, 5.0, theme::ACCENT_CYAN);
                                    mp.text(
                                        sp + egui::vec2(7.0, -7.0),
                                        egui::Align2::LEFT_CENTER,
                                        lbl,
                                        egui::FontId::proportional(10.0),
                                        theme::ACCENT_CYAN,
                                    );
                                }
                                if self.show_multi_pos {
                                    for (pos_opt, col, lbl) in [
                                        (snap.multi_pos.gps2, egui::Color32::from_rgb(56, 189, 248), "GPS2"),
                                        (
                                            snap.multi_pos.ahrs2,
                                            egui::Color32::from_rgb(168, 85, 247),
                                            "AHRS2",
                                        ),
                                        (
                                            snap.multi_pos.ahrs3,
                                            egui::Color32::from_rgb(244, 114, 182),
                                            "AHRS3",
                                        ),
                                    ] {
                                        if let Some((la, lo)) = pos_opt {
                                            let sp = latlon_to_screen(
                                                la,
                                                lo,
                                                self.map_center_lat,
                                                self.map_center_lon,
                                                self.map_zoom,
                                                map_rect,
                                            );
                                            mp.circle_stroke(sp, 4.5, egui::Stroke::new(1.5_f32, col));
                                            mp.text(
                                                sp + egui::vec2(6.0, 6.0),
                                                egui::Align2::LEFT_CENTER,
                                                lbl,
                                                egui::FontId::proportional(9.0),
                                                col,
                                            );
                                        }
                                    }
                                }
                                for ad in &snap.adsb_targets {
                                    let sp = latlon_to_screen(
                                        ad.lat,
                                        ad.lon,
                                        self.map_center_lat,
                                        self.map_center_lon,
                                        self.map_zoom,
                                        map_rect,
                                    );
                                    mp.circle_filled(sp, 5.0, theme::SEMANTIC_WARN);
                                    mp.text(
                                        sp + egui::vec2(8.0, -6.0),
                                        egui::Align2::LEFT_CENTER,
                                        format!("{} {:.0}m", ad.callsign, ad.alt_m),
                                        egui::FontId::proportional(10.0),
                                        theme::SEMANTIC_WARN,
                                    );
                                }

                                // Golden X-Quadrotor Icon + Floating Concept-4 Callout Card
                                mp.circle_filled(
                                    drone_sp,
                                    14.0,
                                    egui::Color32::from_rgba_unmultiplied(234, 179, 8, 36),
                                );
                                draw_quadrotor_icon(
                                    &mp,
                                    drone_sp,
                                    snap.telemetry.yaw_rad,
                                    11.0,
                                    theme::SEMANTIC_WARN,
                                );
                                let uav_card = egui::Rect::from_min_size(
                                    drone_sp + egui::vec2(16.0, -28.0),
                                    egui::vec2(138.0, 52.0),
                                );
                                mp.rect_filled(
                                    uav_card,
                                    6.0,
                                    egui::Color32::from_rgba_unmultiplied(46, 38, 16, 220),
                                );
                                mp.rect_stroke(
                                    uav_card,
                                    6.0,
                                    egui::Stroke::new(
                                        1.0_f32,
                                        egui::Color32::from_rgba_unmultiplied(234, 179, 8, 180),
                                    ),
                                );
                                mp.text(
                                    uav_card.min + egui::vec2(8.0, 11.0),
                                    egui::Align2::LEFT_CENTER,
                                    "UAV-01 ALPHA",
                                    egui::FontId::proportional(10.5),
                                    theme::SEMANTIC_WARN,
                                );
                                mp.text(
                                    uav_card.min + egui::vec2(8.0, 26.0),
                                    egui::Align2::LEFT_CENTER,
                                    format!(
                                        "ALT: {:.1}ft   SPD: {:.1}m/s",
                                        snap.telemetry.agl_ft,
                                        speed_smooth / 3.6
                                    ),
                                    egui::FontId::monospace(8.5),
                                    egui::Color32::WHITE,
                                );
                                mp.text(
                                    uav_card.min + egui::vec2(8.0, 41.0),
                                    egui::Align2::LEFT_CENTER,
                                    format!(
                                        "BAT: {}%   HOV {:02}:{:02}",
                                        bat_pct,
                                        (hover_s_map as u64) / 60,
                                        (hover_s_map as u64) % 60
                                    ),
                                    egui::FontId::monospace(8.5),
                                    egui::Color32::from_rgb(220, 224, 232),
                                );

                                // Compass Rose (Top-Right inside Map) & Dynamic Scale Bar (Bottom-Left)
                                let rose_c = egui::pos2(map_rect.right() - 32.0, map_rect.top() + 34.0);
                                mp.circle_filled(rose_c, 21.0, theme::GLASS_CAPSULE);
                                mp.circle_stroke(
                                    rose_c,
                                    21.0,
                                    egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                                );
                                mp.text(
                                    rose_c + egui::vec2(0.0, -13.0),
                                    egui::Align2::CENTER_CENTER,
                                    "N",
                                    egui::FontId::proportional(9.5),
                                    theme::SEMANTIC_CRIT,
                                );
                                mp.text(
                                    rose_c + egui::vec2(0.0, 13.0),
                                    egui::Align2::CENTER_CENTER,
                                    "S",
                                    egui::FontId::proportional(8.5),
                                    theme::TEXT_MUTED,
                                );
                                mp.text(
                                    rose_c + egui::vec2(13.0, 0.0),
                                    egui::Align2::CENTER_CENTER,
                                    "E",
                                    egui::FontId::proportional(8.5),
                                    theme::TEXT_MUTED,
                                );
                                mp.text(
                                    rose_c + egui::vec2(-13.0, 0.0),
                                    egui::Align2::CENTER_CENTER,
                                    "W",
                                    egui::FontId::proportional(8.5),
                                    theme::TEXT_MUTED,
                                );

                                let scale_m = (80.0 * mpp).round().max(10.0);
                                let sb_x0 = map_rect.left() + 18.0;
                                let sb_y = map_rect.bottom() - 20.0;
                                mp.line_segment(
                                    [egui::pos2(sb_x0, sb_y), egui::pos2(sb_x0 + 80.0, sb_y)],
                                    egui::Stroke::new(2.0_f32, egui::Color32::WHITE),
                                );
                                mp.line_segment(
                                    [egui::pos2(sb_x0, sb_y - 4.0), egui::pos2(sb_x0, sb_y + 2.0)],
                                    egui::Stroke::new(1.5_f32, egui::Color32::WHITE),
                                );
                                mp.line_segment(
                                    [
                                        egui::pos2(sb_x0 + 80.0, sb_y - 4.0),
                                        egui::pos2(sb_x0 + 80.0, sb_y + 2.0),
                                    ],
                                    egui::Stroke::new(1.5_f32, egui::Color32::WHITE),
                                );
                                mp.text(
                                    egui::pos2(sb_x0 + 40.0, sb_y - 10.0),
                                    egui::Align2::CENTER_CENTER,
                                    format!("{scale_m:.0} m"),
                                    egui::FontId::proportional(10.0),
                                    egui::Color32::WHITE,
                                );
                            }
                            p.rect_stroke(map_rect, 10.0, egui::Stroke::new(1.2_f32, theme::GLASS_STROKE));

                            // Floating Top-Left Toolbar Card inside Map Canvas
                            let tb_rect = egui::Rect::from_min_size(
                                map_rect.min + egui::vec2(12.0, 12.0),
                                egui::vec2(348.0, 84.0),
                            );
                            theme::paint_glass_card(&p, tb_rect, 10.0);
                            let mut ui_tb =
                                ui.new_child(egui::UiBuilder::new().max_rect(tb_rect.shrink(10.0)));
                            ui_tb.spacing_mut().item_spacing = egui::vec2(5.0, 6.0);
                            ui_tb.spacing_mut().button_padding = egui::vec2(8.0, 3.5);
                            ui_tb.horizontal(|ui| {
                                ui.label(
                                    egui::RichText::new("ISDC Map Control")
                                        .font(egui::FontId::proportional(13.0))
                                        .strong()
                                        .color(egui::Color32::WHITE),
                                );
                                ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                                    if ui
                                        .selectable_label(
                                            self.offline_only,
                                            egui::RichText::new(if self.offline_only {
                                                "OFFLINE"
                                            } else {
                                                "ONLINE"
                                            })
                                            .font(egui::FontId::proportional(10.5)),
                                        )
                                        .clicked()
                                    {
                                        self.offline_only = !self.offline_only;
                                    }
                                    if ui
                                        .button(
                                            egui::RichText::new(self.map_style.label())
                                                .font(egui::FontId::proportional(10.5)),
                                        )
                                        .clicked()
                                    {
                                        self.map_style = self.map_style.next();
                                    }
                                });
                            });
                            ui_tb.horizontal(|ui| {
                                for (m, lbl) in [
                                    (MapEditMode::Waypoint, "+ WP"),
                                    (MapEditMode::Fence, "+ Fence"),
                                    (MapEditMode::Rally, "+ Rally"),
                                ] {
                                    if ui
                                        .selectable_label(
                                            self.map_edit_mode == m,
                                            egui::RichText::new(lbl).font(egui::FontId::proportional(11.0)),
                                        )
                                        .clicked()
                                    {
                                        self.map_edit_mode = m;
                                    }
                                }
                                if ui
                                    .selectable_label(
                                        self.map_follow_drone,
                                        egui::RichText::new("Follow").font(egui::FontId::proportional(11.0)),
                                    )
                                    .clicked()
                                {
                                    self.map_follow_drone = !self.map_follow_drone;
                                }
                                if ui
                                    .selectable_label(
                                        self.offline_cache_open,
                                        egui::RichText::new("Cache").font(egui::FontId::proportional(11.0)),
                                    )
                                    .clicked()
                                {
                                    self.offline_cache_open = !self.offline_cache_open;
                                }
                            });

                            // Zoom +/- buttons (Bottom-Right inside Map Canvas)
                            let zp_rect = egui::Rect::from_min_size(
                                egui::pos2(map_rect.right() - 40.0, map_rect.bottom() - 78.0),
                                egui::vec2(28.0, 56.0),
                            );
                            theme::paint_glass_card(&p, zp_rect, 7.0);
                            let z_plus = egui::Rect::from_min_size(zp_rect.min, egui::vec2(28.0, 28.0));
                            let z_minus = egui::Rect::from_min_size(
                                zp_rect.min + egui::vec2(0.0, 28.0),
                                egui::vec2(28.0, 28.0),
                            );
                            p.text(
                                z_plus.center(),
                                egui::Align2::CENTER_CENTER,
                                "+",
                                egui::FontId::monospace(14.0),
                                egui::Color32::WHITE,
                            );
                            p.text(
                                z_minus.center(),
                                egui::Align2::CENTER_CENTER,
                                "−",
                                egui::FontId::monospace(14.0),
                                egui::Color32::WHITE,
                            );
                            let z_plus_hit = ui
                                .interact(z_plus, ui.id().with("map_zoom_plus"), egui::Sense::click())
                                .clicked();
                            let z_minus_hit = ui
                                .interact(z_minus, ui.id().with("map_zoom_minus"), egui::Sense::click())
                                .clicked();
                            if z_plus_hit && self.map_zoom < 19 {
                                self.map_zoom += 1;
                            }
                            if z_minus_hit && self.map_zoom > 12 {
                                self.map_zoom -= 1;
                            }

                            // Handle Map Click/Drag ONLY outside floating overlay panels
                            let pointer_in_overlay = resp
                                .interact_pointer_pos()
                                .map_or(false, |pos| tb_rect.contains(pos) || zp_rect.contains(pos));
                            if resp.clicked() && !pointer_in_overlay {
                                if let Some(pos) = resp.interact_pointer_pos() {
                                    let (lat, lon) = screen_to_latlon(
                                        pos,
                                        self.map_center_lat,
                                        self.map_center_lon,
                                        self.map_zoom,
                                        map_rect,
                                    );
                                    match self.map_edit_mode {
                                        MapEditMode::Waypoint => {
                                            let seq = self.waypoints.len() as u16 + 1;
                                            self.waypoints.push(WaypointItem {
                                                seq,
                                                lat,
                                                lon,
                                                alt_m: self.survey_alt_m,
                                            });
                                        }
                                        MapEditMode::Fence => self.fence_points.push((lat, lon)),
                                        MapEditMode::Rally => self.rally_points.push((lat, lon)),
                                    }
                                }
                            }
                            if resp.dragged() {
                                self.map_follow_drone = false;
                                let d = resp.drag_delta();
                                let mpp = meters_per_pixel(self.map_center_lat, self.map_zoom);
                                let d_lat = (d.y as f64 * mpp) / 111_320.0;
                                let cos_lat = self.map_center_lat.to_radians().cos().abs().max(0.15);
                                let d_lon = (-d.x as f64 * mpp) / (111_320.0 * cos_lat);
                                self.map_center_lat = (self.map_center_lat + d_lat).clamp(-85.0, 85.0);
                                self.map_center_lon = (self.map_center_lon + d_lon).clamp(-180.0, 180.0);
                            }
                            if resp.hovered() {
                                let scroll_y = ctx.input(|i| i.raw_scroll_delta.y);
                                if scroll_y > 1.0 && self.map_zoom < 19 {
                                    self.map_zoom += 1;
                                } else if scroll_y < -1.0 && self.map_zoom > 12 {
                                    self.map_zoom -= 1;
                                }
                            }

                            // Concept 4 Centered Floating Command Capsule over Bottom Center of Map Canvas
                            let capsule = egui::Rect::from_center_size(
                                egui::pos2(map_rect.center().x, map_rect.bottom() - 28.0),
                                egui::vec2(316.0, 40.0),
                            );
                            draw_floating_capsule_dock(ui, capsule, &mut self.active_tab, dock_pill_x_unused);
                        },
                    );

                    ui.add_space(10.0);

                    // RIGHT (~28%): Frosted Glass Sidebar (Explicit top_down layout so ScrollArea stacks vertically!)
                    ui.allocate_ui_with_layout(
                        egui::vec2(sidebar_w, full_avail.height()),
                        egui::Layout::top_down(egui::Align::Min),
                        |ui| {
                            bento_card().show(ui, |ui| {
                                ui.set_min_height((full_avail.height() - 28.0).max(200.0));
                                egui::ScrollArea::vertical().auto_shrink([false, false]).show(ui, |ui| {
                                    // 1. Live CAM 1 Preview Card
                                    if let Some(ref f) = snap.cam1_frame {
                                        if f.seq != self.map_cam_seq && f.width >= 16 && f.height >= 16 {
                                            let step = 4usize;
                                            let pw = (f.width as usize / step).max(1);
                                            let ph = (f.height as usize / step).max(1);
                                            let mut small_rgba = Vec::with_capacity(pw * ph * 4);
                                            for y in 0..ph {
                                                let sy = y * step;
                                                for x in 0..pw {
                                                    let sx = x * step;
                                                    let idx = (sy * f.width as usize + sx) * 4;
                                                    if idx + 3 < f.rgba.len() {
                                                        small_rgba.extend_from_slice(&f.rgba[idx..idx + 4]);
                                                    }
                                                }
                                            }
                                            if small_rgba.len() == pw * ph * 4 {
                                                let cimg = egui::ColorImage::from_rgba_unmultiplied(
                                                    [pw, ph],
                                                    &small_rgba,
                                                );
                                                self.map_cam_tex = Some(ctx.load_texture(
                                                    "map_cam1_preview",
                                                    cimg,
                                                    egui::TextureOptions::LINEAR,
                                                ));
                                                self.map_cam_seq = f.seq;
                                            }
                                        }
                                    }
                                    let cam_w = ui.available_width();
                                    let cam_h = (cam_w * 0.54).clamp(118.0, 182.0);
                                    let (crect, _) = ui
                                        .allocate_exact_size(egui::vec2(cam_w, cam_h), egui::Sense::hover());
                                    let cp = ui.painter_at(crect);
                                    cp.rect_filled(crect, 8.0, theme::BG_DOCK);
                                    if let Some(ref tex) = self.map_cam_tex {
                                        cp.image(
                                            tex.id(),
                                            crect,
                                            egui::Rect::from_min_max(
                                                egui::pos2(0.0, 0.0),
                                                egui::pos2(1.0, 1.0),
                                            ),
                                            egui::Color32::WHITE,
                                        );
                                    } else {
                                        cp.text(
                                            crect.center(),
                                            egui::Align2::CENTER_CENTER,
                                            "CAM 1 FPV STANDBY",
                                            egui::FontId::proportional(11.0),
                                            theme::TEXT_MUTED,
                                        );
                                    }
                                    draw_corner_brackets(
                                        &cp,
                                        crect.shrink(10.0),
                                        10.0,
                                        egui::Stroke::new(
                                            1.1_f32,
                                            egui::Color32::from_rgba_unmultiplied(255, 255, 255, 130),
                                        ),
                                    );
                                    cp.circle_stroke(
                                        crect.center(),
                                        12.0,
                                        egui::Stroke::new(
                                            1.0_f32,
                                            egui::Color32::from_rgba_unmultiplied(255, 255, 255, 160),
                                        ),
                                    );
                                    cp.line_segment(
                                        [
                                            crect.center() - egui::vec2(16.0, 0.0),
                                            crect.center() - egui::vec2(5.0, 0.0),
                                        ],
                                        egui::Stroke::new(
                                            1.0_f32,
                                            egui::Color32::from_rgba_unmultiplied(255, 255, 255, 150),
                                        ),
                                    );
                                    cp.line_segment(
                                        [
                                            crect.center() + egui::vec2(5.0, 0.0),
                                            crect.center() + egui::vec2(16.0, 0.0),
                                        ],
                                        egui::Stroke::new(
                                            1.0_f32,
                                            egui::Color32::from_rgba_unmultiplied(255, 255, 255, 150),
                                        ),
                                    );
                                    cp.rect_stroke(
                                        crect,
                                        8.0,
                                        egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                                    );
                                    draw_pill_label(
                                        &cp,
                                        crect.min + egui::vec2(7.0, 7.0),
                                        "CAM 1 FPV • LIVE",
                                        theme::SEMANTIC_CRIT,
                                    );
                                    draw_pill_label(
                                        &cp,
                                        egui::pos2(crect.right() - 72.0, crect.top() + 7.0),
                                        &format!("{:.0} fps", snap.cam1_fps),
                                        theme::TEXT_PRIMARY,
                                    );
                                    draw_pill_label(
                                        &cp,
                                        egui::pos2(crect.left() + 7.0, crect.bottom() - 24.0),
                                        &format!(
                                            "HDG {:03.0}°",
                                            snap.telemetry.yaw_rad.to_degrees().rem_euclid(360.0)
                                        ),
                                        theme::TEXT_PRIMARY,
                                    );
                                    draw_pill_label(
                                        &cp,
                                        egui::pos2(crect.right() - 68.0, crect.bottom() - 24.0),
                                        "FOV 64°",
                                        theme::TEXT_PRIMARY,
                                    );

                                    ui.add_space(10.0);
                                    ui.label(
                                        egui::RichText::new("MISSION PATTERN GENERATOR")
                                            .font(egui::FontId::proportional(11.0))
                                            .strong()
                                            .color(theme::TEXT_MUTED),
                                    );
                                    ui.add_space(4.0);

                                    // 2x2 Concept-4 Tactile Pattern Cards (38px tall with icons & active emerald card state)
                                    let pattern_defs = [
                                        (0u8, "50m Survey", MicroIcon::Survey),
                                        (1u8, "Corridor", MicroIcon::Corridor),
                                        (2u8, "Orbit", MicroIcon::Orbit),
                                        (3u8, "Facade", MicroIcon::Facade),
                                    ];
                                    for row in 0..2 {
                                        ui.columns(2, |c2| {
                                            for col_i in 0..2 {
                                                let (p_idx, p_lbl, p_icon) = pattern_defs[row * 2 + col_i];
                                                let is_sel = self.active_pattern_idx == p_idx;
                                                let cu = &mut c2[col_i];
                                                let (btn_r, resp) = cu.allocate_exact_size(
                                                    egui::vec2(cu.available_width(), 38.0),
                                                    egui::Sense::click(),
                                                );
                                                let bp = cu.painter();
                                                let fill = if is_sel {
                                                    egui::Color32::from_rgba_unmultiplied(34, 197, 94, 42)
                                                } else if resp.hovered() {
                                                    egui::Color32::from_rgb(38, 44, 56)
                                                } else {
                                                    theme::BG_ELEVATED
                                                };
                                                let stroke_c = if is_sel {
                                                    theme::SEMANTIC_SAFE
                                                } else {
                                                    theme::GLASS_STROKE
                                                };
                                                bp.rect_filled(btn_r, 7.0, fill);
                                                bp.rect_stroke(
                                                    btn_r,
                                                    7.0,
                                                    egui::Stroke::new(
                                                        if is_sel { 1.4_f32 } else { 1.0_f32 },
                                                        stroke_c,
                                                    ),
                                                );
                                                let icon_col = if is_sel {
                                                    theme::SEMANTIC_SAFE
                                                } else {
                                                    theme::ACCENT_CYAN
                                                };
                                                draw_micro_icon(
                                                    bp,
                                                    egui::pos2(btn_r.left() + 18.0, btn_r.center().y),
                                                    p_icon,
                                                    icon_col,
                                                );
                                                bp.text(
                                                    egui::pos2(btn_r.left() + 34.0, btn_r.center().y),
                                                    egui::Align2::LEFT_CENTER,
                                                    p_lbl,
                                                    egui::FontId::proportional(12.0),
                                                    if is_sel {
                                                        egui::Color32::WHITE
                                                    } else {
                                                        theme::TEXT_PRIMARY
                                                    },
                                                );
                                                if resp.clicked() {
                                                    self.active_pattern_idx = p_idx;
                                                    match p_idx {
                                                        0 => {
                                                            self.waypoints = generate_survey_grid(
                                                                self.map_center_lat,
                                                                self.map_center_lon,
                                                                25.0,
                                                                self.survey_spacing_m,
                                                                self.survey_alt_m,
                                                                self.survey_angle_deg,
                                                                self.survey_crosshatch,
                                                            )
                                                        }
                                                        1 => {
                                                            self.waypoints = generate_corridor_scan(
                                                                self.map_center_lat,
                                                                self.map_center_lon,
                                                                80.0,
                                                                15.0,
                                                                self.survey_alt_m,
                                                            )
                                                        }
                                                        2 => {
                                                            self.waypoints = generate_orbit_pattern(
                                                                self.map_center_lat,
                                                                self.map_center_lon,
                                                                self.orbit_radius_m as f64,
                                                                self.survey_alt_m,
                                                                12,
                                                            )
                                                        }
                                                        _ => {
                                                            self.waypoints = generate_facade_scan(
                                                                self.map_center_lat,
                                                                self.map_center_lon,
                                                                40.0,
                                                                10.0,
                                                                self.survey_alt_m.max(25.0),
                                                                3,
                                                            )
                                                        }
                                                    }
                                                    self.map_export_status = Some(format!(
                                                        "Generated {} {} WPs",
                                                        self.waypoints.len(),
                                                        p_lbl
                                                    ));
                                                }
                                            }
                                        });
                                        ui.add_space(4.0);
                                    }

                                    // Concept-4 Full-Width Alt & Spacing Sliders with Right Value Badges
                                    ui.add_space(4.0);
                                    ui.horizontal(|ui| {
                                        ui.label(
                                            egui::RichText::new("Alt")
                                                .font(egui::FontId::proportional(11.5))
                                                .color(theme::TEXT_MUTED),
                                        );
                                        ui.add_space(16.0);
                                        let w = (ui.available_width() - 56.0).max(80.0);
                                        ui.add_sized(
                                            [w, 18.0],
                                            egui::Slider::new(&mut self.survey_alt_m, 5.0..=120.0)
                                                .show_value(false),
                                        );
                                        ui.monospace(format!("{:.0}m", self.survey_alt_m));
                                    });
                                    ui.horizontal(|ui| {
                                        ui.label(
                                            egui::RichText::new("Spacing")
                                                .font(egui::FontId::proportional(11.5))
                                                .color(theme::TEXT_MUTED),
                                        );
                                        let w = (ui.available_width() - 56.0).max(80.0);
                                        ui.add_sized(
                                            [w, 18.0],
                                            egui::Slider::new(&mut self.survey_spacing_m, 4.0..=50.0)
                                                .show_value(false),
                                        );
                                        ui.monospace(format!("{:.0}m", self.survey_spacing_m));
                                    });

                                    ui.add_space(4.0);
                                    ui.horizontal(|ui| {
                                        let bench_ok = snap.mode != OperatingMode::CompetitionReadOnly;
                                        if ui
                                            .add_enabled(
                                                bench_ok && !self.waypoints.is_empty(),
                                                egui::Button::new("Upload FC"),
                                            )
                                            .clicked()
                                        {
                                            let pts: Vec<(f64, f64, f32)> = self
                                                .waypoints
                                                .iter()
                                                .map(|w| (w.lat, w.lon, w.alt_m))
                                                .collect();
                                            let cnt = pts.len();
                                            let _ = self.bench_tx.send(BenchCommand::UploadMission(pts));
                                            self.map_export_status =
                                                Some(format!("Uploaded {cnt} WPs to FC"));
                                        }
                                        if ui.button("Clear").clicked() {
                                            self.waypoints.clear();
                                            self.fence_points.clear();
                                            self.rally_points.clear();
                                            self.pinpoints.clear();
                                            self.map_export_status =
                                                Some("Cleared all mission overlays".to_string());
                                        }
                                        ui.checkbox(&mut self.survey_crosshatch, "Hatch");
                                        ui.checkbox(&mut self.show_multi_pos, "GPS2");
                                    });

                                    // Collapsible Offline Map Area Downloader (collapsed by default to preserve Concept 4 breathing room)
                                    ui.add_space(4.0);
                                    let cache_hdr = if self.offline_cache_open {
                                        format!(
                                            "▾ Offline Map Cache ({:.0}m • Z{})",
                                            self.area_radius_m, self.area_max_zoom
                                        )
                                    } else {
                                        format!(
                                            "▸ Offline Map Cache ({:.0}m • Z{})",
                                            self.area_radius_m, self.area_max_zoom
                                        )
                                    };
                                    if ui
                                        .selectable_label(
                                            self.offline_cache_open,
                                            egui::RichText::new(cache_hdr)
                                                .font(egui::FontId::proportional(11.0)),
                                        )
                                        .clicked()
                                    {
                                        self.offline_cache_open = !self.offline_cache_open;
                                    }
                                    if self.offline_cache_open {
                                        ui.horizontal(|ui| {
                                            for (lbl, r_m) in [
                                                ("250m", 250.0),
                                                ("500m", 500.0),
                                                ("1km", 1000.0),
                                                ("2km", 2000.0),
                                            ] {
                                                if ui
                                                    .selectable_label(
                                                        (self.area_radius_m - r_m).abs() < 1.0,
                                                        lbl,
                                                    )
                                                    .clicked()
                                                {
                                                    self.area_radius_m = r_m;
                                                }
                                            }
                                            for (lbl, mz) in [("Z17", 17u8), ("Z18", 18u8), ("Z19", 19u8)] {
                                                if ui
                                                    .selectable_label(self.area_max_zoom == mz, lbl)
                                                    .clicked()
                                                {
                                                    self.area_max_zoom = mz;
                                                }
                                            }
                                        });
                                        let est_tiles = enumerate_area_tiles(
                                            self.map_center_lat,
                                            self.map_center_lon,
                                            self.area_radius_m,
                                            15,
                                            self.area_max_zoom,
                                            self.map_style,
                                        )
                                        .len();
                                        let est_mb = (est_tiles as f32 * 22.0) / 1024.0;
                                        ui.horizontal(|ui| {
                                            if ui
                                                .button(format!("Cache {est_tiles} tiles (~{est_mb:.1}MB)"))
                                                .clicked()
                                            {
                                                self.map_tiles.start_area_download(
                                                    self.map_center_lat,
                                                    self.map_center_lon,
                                                    self.area_radius_m,
                                                    15,
                                                    self.area_max_zoom,
                                                    self.map_style,
                                                );
                                            }
                                            if ui.button("Cancel").clicked() {
                                                self.map_tiles.cancel_area_download();
                                            }
                                        });
                                        if let Some(ref job) = self.map_tiles.bulk_job {
                                            let tot = job.total.load(Ordering::Relaxed).max(1);
                                            let done = job.completed.load(Ordering::Relaxed);
                                            let dl = job.downloaded.load(Ordering::Relaxed);
                                            ui.add(
                                                egui::ProgressBar::new(
                                                    (done as f32 / tot as f32).clamp(0.0, 1.0),
                                                )
                                                .text(format!("{done}/{tot} ({dl} dl)")),
                                            );
                                        }
                                    }

                                    ui.add_space(6.0);
                                    ui.label(
                                        egui::RichText::new("2D TERRAIN / AGL ELEVATION PROFILE")
                                            .font(egui::FontId::proportional(11.0))
                                            .strong()
                                            .color(theme::TEXT_MUTED),
                                    );
                                    ui.add_space(3.0);
                                    let (erect, _) = ui.allocate_exact_size(
                                        egui::vec2(ui.available_width(), 78.0),
                                        egui::Sense::hover(),
                                    );
                                    let ep = ui.painter_at(erect);
                                    ep.rect_filled(erect, 7.0, theme::BG_DOCK);
                                    ep.rect_stroke(
                                        erect,
                                        7.0,
                                        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
                                    );
                                    let plot = egui::Rect::from_min_max(
                                        erect.min + egui::vec2(28.0, 8.0),
                                        erect.max - egui::vec2(8.0, 16.0),
                                    );
                                    let max_alt =
                                        self.waypoints.iter().map(|w| w.alt_m).fold(50.0f32, f32::max);
                                    for (frac, lbl) in [
                                        (1.0f32, format!("{max_alt:.0}m")),
                                        (0.5, format!("{:.0}m", max_alt * 0.5)),
                                        (0.0, "0m".to_string()),
                                    ] {
                                        let y = plot.bottom() - frac * plot.height();
                                        ep.line_segment(
                                            [egui::pos2(plot.left(), y), egui::pos2(plot.right(), y)],
                                            egui::Stroke::new(
                                                1.0_f32,
                                                egui::Color32::from_rgba_unmultiplied(255, 255, 255, 20),
                                            ),
                                        );
                                        ep.text(
                                            egui::pos2(erect.left() + 24.0, y),
                                            egui::Align2::RIGHT_CENTER,
                                            lbl,
                                            egui::FontId::monospace(8.0),
                                            theme::TEXT_MUTED,
                                        );
                                    }
                                    if self.waypoints.len() >= 2 {
                                        let n = self.waypoints.len();
                                        let pts: Vec<egui::Pos2> = self
                                            .waypoints
                                            .iter()
                                            .enumerate()
                                            .map(|(i, w)| {
                                                let x = plot.left()
                                                    + (i as f32 / (n - 1).max(1) as f32) * plot.width();
                                                let y = plot.bottom()
                                                    - (w.alt_m / max_alt).clamp(0.06, 0.96) * plot.height();
                                                egui::pos2(x, y)
                                            })
                                            .collect();
                                        let gnd: Vec<egui::Pos2> = (0..n)
                                            .map(|i| {
                                                let t = i as f32 / (n - 1).max(1) as f32;
                                                let x = plot.left() + t * plot.width();
                                                let h =
                                                    0.28 + 0.16 * (t * 7.0).sin() + 0.08 * (t * 13.0).cos();
                                                egui::pos2(
                                                    x,
                                                    plot.bottom() - h.clamp(0.08, 0.45) * plot.height(),
                                                )
                                            })
                                            .collect();
                                        for i in 0..(n - 1) {
                                            ep.add(egui::Shape::convex_polygon(
                                                vec![
                                                    pts[i],
                                                    pts[i + 1],
                                                    egui::pos2(pts[i + 1].x, plot.bottom()),
                                                    egui::pos2(pts[i].x, plot.bottom()),
                                                ],
                                                egui::Color32::from_rgba_unmultiplied(34, 197, 94, 34),
                                                egui::Stroke::NONE,
                                            ));
                                            ep.add(egui::Shape::convex_polygon(
                                                vec![
                                                    gnd[i],
                                                    gnd[i + 1],
                                                    egui::pos2(gnd[i + 1].x, plot.bottom()),
                                                    egui::pos2(gnd[i].x, plot.bottom()),
                                                ],
                                                egui::Color32::from_rgba_unmultiplied(234, 179, 8, 36),
                                                egui::Stroke::NONE,
                                            ));
                                        }
                                        ep.add(egui::Shape::line(
                                            gnd,
                                            egui::Stroke::new(1.2_f32, theme::SEMANTIC_WARN),
                                        ));
                                        ep.add(egui::Shape::line(
                                            pts.clone(),
                                            egui::Stroke::new(2.0_f32, theme::SEMANTIC_SAFE),
                                        ));
                                        for (i, pt) in pts.iter().enumerate() {
                                            if n <= 8 || i % (n / 6).max(1) == 0 || i == n - 1 {
                                                ep.text(
                                                    egui::pos2(pt.x, erect.bottom() - 7.0),
                                                    egui::Align2::CENTER_CENTER,
                                                    format!("WP{}", i + 1),
                                                    egui::FontId::monospace(7.5),
                                                    theme::TEXT_MUTED,
                                                );
                                            }
                                        }
                                    } else {
                                        ep.text(
                                            plot.center(),
                                            egui::Align2::CENTER_CENTER,
                                            "Pick a Pattern or Click Map to Plot AGL",
                                            egui::FontId::proportional(10.0),
                                            theme::TEXT_MUTED,
                                        );
                                    }

                                    ui.add_space(8.0);
                                    ui.label(
                                        egui::RichText::new("ISDC 2027 3-ZONE BOOKMARKS")
                                            .font(egui::FontId::proportional(11.0))
                                            .strong()
                                            .color(theme::TEXT_MUTED),
                                    );
                                    ui.add_space(3.0);
                                    ui.columns(3, |c3| {
                                        for z in 1..=3u8 {
                                            let count = self.mission.zone_samples[(z - 1) as usize];
                                            let done = count >= 2;
                                            let cu = &mut c3[(z - 1) as usize];
                                            let (br, resp) = cu.allocate_exact_size(
                                                egui::vec2(cu.available_width(), 28.0),
                                                egui::Sense::click(),
                                            );
                                            let bp = cu.painter();
                                            bp.rect_filled(
                                                br,
                                                6.0,
                                                if done {
                                                    egui::Color32::from_rgba_unmultiplied(34, 197, 94, 38)
                                                } else {
                                                    theme::BG_ELEVATED
                                                },
                                            );
                                            bp.rect_stroke(
                                                br,
                                                6.0,
                                                egui::Stroke::new(
                                                    1.0_f32,
                                                    if done {
                                                        theme::SEMANTIC_SAFE
                                                    } else {
                                                        theme::GLASS_STROKE
                                                    },
                                                ),
                                            );
                                            bp.text(
                                                br.center(),
                                                egui::Align2::CENTER_CENTER,
                                                format!("Z{z}: {count}/2"),
                                                egui::FontId::proportional(11.0),
                                                if done { theme::SEMANTIC_SAFE } else { theme::ACCENT_CYAN },
                                            );
                                            if resp.clicked() {
                                                self.mission.record_zone_sample(z);
                                                let rec = BookmarkRecord::from_telemetry(
                                                    self.start_time.elapsed().as_millis() as u64,
                                                    &format!("science_zone_{z}"),
                                                    &snap.telemetry,
                                                );
                                                self.recorded_bookmarks.push(rec.clone());
                                                if let Some(ref mut r) = self.recorder {
                                                    r.push_bookmark(rec);
                                                }
                                            }
                                        }
                                    });
                                    ui.add_space(6.0);
                                    ui.columns(2, |c2| {
                                        let r0 = c2[0].allocate_exact_size(
                                            egui::vec2(c2[0].available_width(), 34.0),
                                            egui::Sense::click(),
                                        );
                                        let p0 = c2[0].painter();
                                        p0.rect_filled(
                                            r0.0,
                                            7.0,
                                            if r0.1.hovered() {
                                                egui::Color32::from_rgb(42, 48, 60)
                                            } else {
                                                theme::BG_ELEVATED
                                            },
                                        );
                                        p0.rect_stroke(
                                            r0.0,
                                            7.0,
                                            egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                                        );
                                        p0.text(
                                            r0.0.center(),
                                            egui::Align2::CENTER_CENTER,
                                            "Export QGC .plan",
                                            egui::FontId::proportional(11.5),
                                            egui::Color32::WHITE,
                                        );
                                        if r0.1.clicked() {
                                            let plan = export_qgc_plan_json(
                                                self.map_center_lat,
                                                self.map_center_lon,
                                                &self.waypoints,
                                                &self.fence_points,
                                                &self.rally_points,
                                            );
                                            let out =
                                                PathBuf::from(&self.output_dir).join("isdc_mission.plan");
                                            if let Some(par) = out.parent() {
                                                let _ = std::fs::create_dir_all(par);
                                            }
                                            if std::fs::write(&out, plan).is_ok() {
                                                self.map_export_status =
                                                    Some(format!("Saved {}", out.display()));
                                            }
                                        }

                                        let r1 = c2[1].allocate_exact_size(
                                            egui::vec2(c2[1].available_width(), 34.0),
                                            egui::Sense::click(),
                                        );
                                        let p1 = c2[1].painter();
                                        p1.rect_filled(
                                            r1.0,
                                            7.0,
                                            if r1.1.hovered() {
                                                egui::Color32::from_rgb(42, 48, 60)
                                            } else {
                                                theme::BG_ELEVATED
                                            },
                                        );
                                        p1.rect_stroke(
                                            r1.0,
                                            7.0,
                                            egui::Stroke::new(1.0_f32, theme::GLASS_STROKE),
                                        );
                                        p1.text(
                                            r1.0.center(),
                                            egui::Align2::CENTER_CENTER,
                                            "Export Mars Report",
                                            egui::FontId::proportional(11.5),
                                            egui::Color32::WHITE,
                                        );
                                        if r1.1.clicked() {
                                            let rows = build_mars_report(&self.recorded_bookmarks);
                                            let out_path = PathBuf::from(&self.output_dir)
                                                .join("mars_presentation_report.json");
                                            if let Some(par) = out_path.parent() {
                                                let _ = std::fs::create_dir_all(par);
                                            }
                                            if let Ok(json) = serde_json::to_string_pretty(&rows) {
                                                if std::fs::write(&out_path, json).is_ok() {
                                                    self.export_status =
                                                        Some(format!("Exported {} rows", rows.len()));
                                                }
                                            }
                                        }
                                    });
                                    ui.add_space(4.0);
                                    if ui
                                        .add_sized(
                                            [ui.available_width(), 24.0],
                                            egui::Button::new(
                                                egui::RichText::new("Export QGC WPL 110 (.waypoints)")
                                                    .font(egui::FontId::proportional(10.5)),
                                            ),
                                        )
                                        .clicked()
                                    {
                                        let wpl = export_qgc_wpl_110(
                                            self.map_center_lat,
                                            self.map_center_lon,
                                            &self.waypoints,
                                        );
                                        let out =
                                            PathBuf::from(&self.output_dir).join("isdc_mission.waypoints");
                                        if let Some(par) = out.parent() {
                                            let _ = std::fs::create_dir_all(par);
                                        }
                                        if std::fs::write(&out, wpl).is_ok() {
                                            self.map_export_status = Some(format!("Saved {}", out.display()));
                                        }
                                    }
                                    if let Some(ref st) = self.map_export_status {
                                        ui.colored_label(theme::ACCENT_LIME, st);
                                    }
                                    if let Some(ref msg) = self.export_status {
                                        ui.colored_label(theme::SEMANTIC_SAFE, msg);
                                    }
                                });
                            });
                        },
                    );
                });
            });
    }
}
