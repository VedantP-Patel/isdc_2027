//! Reusable Bento HUD cards, micro-icons, quadrotor symbol, and floating/bottom docks.

use crate::{theme, ActiveTab};
use eframe::egui;
use gcs_protocol::PowerProfile;

pub(crate) fn draw_pill_label(
    painter: &egui::Painter,
    pos: egui::Pos2,
    text: &str,
    text_col: egui::Color32,
) {
    let font = egui::FontId::monospace(10.5);
    let galley = painter.layout_no_wrap(text.to_string(), font, text_col);
    let rect = egui::Rect::from_min_size(pos, galley.size() + egui::vec2(10.0, 5.0));
    painter.rect_filled(
        rect,
        4.0,
        egui::Color32::from_rgba_unmultiplied(13, 14, 16, 210),
    );
    painter.rect_stroke(
        rect,
        4.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );
    painter.galley(pos + egui::vec2(5.0, 2.5), galley, text_col);
}

pub(crate) fn draw_chevron(
    painter: &egui::Painter,
    center: egui::Pos2,
    pointing_up: bool,
    col: egui::Color32,
) {
    let dy = if pointing_up { -2.2 } else { 2.2 };
    let st = egui::Stroke::new(1.5_f32, col);
    painter.line_segment(
        [center + egui::vec2(-4.0, -dy), center + egui::vec2(0.0, dy)],
        st,
    );
    painter.line_segment(
        [center + egui::vec2(0.0, dy), center + egui::vec2(4.0, -dy)],
        st,
    );
}

pub(crate) fn bento_card() -> egui::Frame {
    egui::Frame::none()
        .fill(theme::BG_PANEL)
        .stroke(egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE))
        .rounding(14.0)
        .inner_margin(14.0)
}

pub(crate) fn draw_arc(
    painter: &egui::Painter,
    center: egui::Pos2,
    radius: f32,
    start_deg: f32,
    end_deg: f32,
    stroke: egui::Stroke,
) {
    let steps = 36usize;
    let mut pts = Vec::with_capacity(steps + 1);
    for i in 0..=steps {
        let t = i as f32 / steps as f32;
        let rad = (start_deg + (end_deg - start_deg) * t).to_radians();
        pts.push(center + egui::vec2(rad.cos() * radius, rad.sin() * radius));
    }
    painter.add(egui::Shape::line(pts, stroke));
}

#[derive(Clone, Copy)]
pub(crate) enum MicroIcon {
    Hud,
    Map,
    Log,
    Cfg,
    Pin,
    Camera,
    Survey,
    Corridor,
    Orbit,
    Facade,
    Battery(f32),
}

pub(crate) fn wind_cardinal(deg: f32) -> &'static str {
    let idx = (((deg.rem_euclid(360.0) + 22.5) / 45.0).floor() as usize) % 8;
    ["N", "NE", "E", "SE", "S", "SW", "W", "NW"][idx]
}

pub(crate) fn draw_micro_icon(
    p: &egui::Painter,
    c: egui::Pos2,
    icon: MicroIcon,
    col: egui::Color32,
) {
    let st = egui::Stroke::new(1.3_f32, col);
    match icon {
        MicroIcon::Hud => {
            // Viewfinder reticle squares
            for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
                let k = c + egui::vec2(sx * 5.0, sy * 4.5);
                p.line_segment([k, k + egui::vec2(-sx * 3.0, 0.0)], st);
                p.line_segment([k, k + egui::vec2(0.0, -sy * 2.5)], st);
            }
            p.circle_stroke(c, 2.0, st);
        }
        MicroIcon::Map | MicroIcon::Corridor => {
            let pts = [
                c + egui::vec2(-5.5, -2.5),
                c + egui::vec2(-1.8, -4.5),
                c + egui::vec2(1.8, -2.5),
                c + egui::vec2(5.5, -4.5),
                c + egui::vec2(5.5, 2.5),
                c + egui::vec2(1.8, 4.5),
                c + egui::vec2(-1.8, 2.5),
                c + egui::vec2(-5.5, 4.5),
            ];
            p.line_segment([pts[0], pts[1]], st);
            p.line_segment([pts[1], pts[2]], st);
            p.line_segment([pts[2], pts[3]], st);
            p.line_segment([pts[3], pts[4]], st);
            p.line_segment([pts[4], pts[5]], st);
            p.line_segment([pts[5], pts[6]], st);
            p.line_segment([pts[6], pts[7]], st);
            p.line_segment([pts[7], pts[0]], st);
        }
        MicroIcon::Log | MicroIcon::Facade => {
            p.rect_stroke(
                egui::Rect::from_center_size(c, egui::vec2(9.5, 11.0)),
                1.5,
                st,
            );
            p.line_segment([c + egui::vec2(-2.5, -2.5), c + egui::vec2(2.5, -2.5)], st);
            p.line_segment([c + egui::vec2(-2.5, 0.5), c + egui::vec2(2.5, 0.5)], st);
            p.line_segment([c + egui::vec2(-2.5, 3.2), c + egui::vec2(1.0, 3.2)], st);
        }
        MicroIcon::Cfg => {
            p.circle_stroke(c, 3.8, st);
            p.circle_filled(c, 1.3, col);
            for i in 0..4 {
                let a = (i as f32) * std::f32::consts::FRAC_PI_4;
                let v = egui::vec2(a.cos(), a.sin());
                p.line_segment([c + v * 3.8, c + v * 5.8], st);
                p.line_segment([c - v * 3.8, c - v * 5.8], st);
            }
        }
        MicroIcon::Pin => {
            p.circle_stroke(c + egui::vec2(0.0, -1.5), 3.6, st);
            p.circle_filled(c + egui::vec2(0.0, -1.5), 1.3, col);
            p.line_segment([c + egui::vec2(-2.6, 1.2), c + egui::vec2(0.0, 5.2)], st);
            p.line_segment([c + egui::vec2(2.6, 1.2), c + egui::vec2(0.0, 5.2)], st);
        }
        MicroIcon::Camera => {
            p.rect_stroke(
                egui::Rect::from_center_size(c + egui::vec2(0.0, 1.0), egui::vec2(11.5, 8.0)),
                1.8,
                st,
            );
            p.line_segment([c + egui::vec2(-2.5, -3.2), c + egui::vec2(2.5, -3.2)], st);
            p.circle_stroke(c + egui::vec2(0.0, 1.0), 2.3, st);
        }
        MicroIcon::Survey => {
            for r in [-3.5, 0.0, 3.5] {
                p.line_segment([c + egui::vec2(-5.0, r), c + egui::vec2(5.0, r)], st);
            }
            p.line_segment([c + egui::vec2(5.0, -3.5), c + egui::vec2(5.0, 0.0)], st);
            p.line_segment([c + egui::vec2(-5.0, 0.0), c + egui::vec2(-5.0, 3.5)], st);
        }
        MicroIcon::Orbit => {
            p.circle_stroke(c, 4.5, st);
            p.circle_filled(c, 1.8, col);
        }
        MicroIcon::Battery(frac) => {
            let body =
                egui::Rect::from_center_size(c + egui::vec2(-1.0, 0.0), egui::vec2(15.0, 9.0));
            p.rect_stroke(body, 2.0, egui::Stroke::new(1.1_f32, col));
            let nub = egui::Rect::from_min_size(
                egui::pos2(body.right(), c.y - 2.0),
                egui::vec2(2.0, 4.0),
            );
            p.rect_filled(nub, 0.5, col);
            let fill_w = ((body.width() - 4.0) * frac.clamp(0.08, 1.0)).max(2.0);
            p.rect_filled(
                egui::Rect::from_min_size(body.min + egui::vec2(2.0, 2.0), egui::vec2(fill_w, 5.0)),
                1.0,
                col,
            );
        }
    }
}

pub(crate) fn draw_quadrotor_icon(
    p: &egui::Painter,
    c: egui::Pos2,
    yaw_rad: f32,
    r: f32,
    col: egui::Color32,
) {
    let rot = |v: egui::Vec2| -> egui::Pos2 {
        c + egui::vec2(
            v.x * yaw_rad.cos() - v.y * yaw_rad.sin(),
            v.x * yaw_rad.sin() + v.y * yaw_rad.cos(),
        )
    };
    let arm_st = egui::Stroke::new((r * 0.22).max(1.5), col);
    for (sx, sy) in [(-1.0, -1.0), (1.0, -1.0), (-1.0, 1.0), (1.0, 1.0)] {
        let tip = rot(egui::vec2(sx * r * 0.68, sy * r * 0.68));
        p.line_segment([c, tip], arm_st);
        p.circle_stroke(tip, r * 0.34, egui::Stroke::new(1.3_f32, col));
    }
    p.add(egui::Shape::convex_polygon(
        vec![
            rot(egui::vec2(0.0, -r * 0.52)),
            rot(egui::vec2(r * 0.26, r * 0.30)),
            rot(egui::vec2(-r * 0.26, r * 0.30)),
        ],
        col,
        egui::Stroke::NONE,
    ));
}

pub(crate) fn draw_corner_brackets(
    p: &egui::Painter,
    rect: egui::Rect,
    len: f32,
    st: egui::Stroke,
) {
    let corners = [
        (rect.left_top(), 1.0, 1.0),
        (rect.right_top(), -1.0, 1.0),
        (rect.left_bottom(), 1.0, -1.0),
        (rect.right_bottom(), -1.0, -1.0),
    ];
    for (pt, sx, sy) in corners {
        p.line_segment([pt, pt + egui::vec2(sx * len, 0.0)], st);
        p.line_segment([pt, pt + egui::vec2(0.0, sy * len)], st);
    }
}

pub(crate) fn draw_floating_capsule_dock(
    ui: &mut egui::Ui,
    dock_rect: egui::Rect,
    active_tab: &mut ActiveTab,
    pill_idx_anim: f32,
) {
    let dp = ui.painter();
    theme::paint_glass_card(dp, dock_rect, 14.0);
    let tabs = [
        (
            ActiveTab::FlightHud,
            0usize,
            "HUD",
            MicroIcon::Hud,
            "Flight HUD",
        ),
        (
            ActiveTab::MapAndMission,
            1usize,
            "MAP",
            MicroIcon::Map,
            "Mission Planner",
        ),
        (
            ActiveTab::BenchAndLogs,
            2usize,
            "LOG",
            MicroIcon::Log,
            "Calibration & Logs",
        ),
        (
            ActiveTab::Settings,
            3usize,
            "CFG",
            MicroIcon::Cfg,
            "Vision & Mesh Settings",
        ),
    ];
    let slot_w = (dock_rect.width() - 16.0) / 4.0;
    let start_x = dock_rect.left() + 8.0 + slot_w * 0.5;
    let pill_cx = start_x + pill_idx_anim * slot_w;
    let pill_col = if *active_tab == ActiveTab::MapAndMission {
        egui::Color32::from_rgb(244, 247, 252)
    } else {
        theme::ACCENT_CYAN
    };
    dp.rect_filled(
        egui::Rect::from_center_size(
            egui::pos2(pill_cx, dock_rect.center().y),
            egui::vec2(slot_w - 6.0, dock_rect.height() - 10.0),
        ),
        9.0,
        pill_col,
    );
    for (tab, idx, lbl, icon, tip) in tabs {
        let cx = start_x + idx as f32 * slot_w;
        let btn_rect = egui::Rect::from_center_size(
            egui::pos2(cx, dock_rect.center().y),
            egui::vec2(slot_w, dock_rect.height()),
        );
        let resp = ui
            .interact(
                btn_rect,
                ui.id().with(("capsule_tab", idx)),
                egui::Sense::click(),
            )
            .on_hover_text(tip);
        if resp.clicked() {
            *active_tab = tab;
        }
        let active = *active_tab == tab;
        let fg = if active {
            theme::BG_DOCK
        } else if resp.hovered() {
            egui::Color32::WHITE
        } else {
            egui::Color32::from_rgba_unmultiplied(220, 226, 236, 200)
        };
        draw_micro_icon(dp, egui::pos2(cx - 17.0, dock_rect.center().y), icon, fg);
        dp.text(
            egui::pos2(cx + 9.0, dock_rect.center().y),
            egui::Align2::CENTER_CENTER,
            lbl,
            egui::FontId::proportional(11.5),
            fg,
        );
        if idx < 3 {
            let sx = dock_rect.left() + 8.0 + (idx + 1) as f32 * slot_w;
            dp.line_segment(
                [
                    egui::pos2(sx, dock_rect.top() + 10.0),
                    egui::pos2(sx, dock_rect.bottom() - 10.0),
                ],
                egui::Stroke::new(
                    1.0_f32,
                    egui::Color32::from_rgba_unmultiplied(255, 255, 255, 22),
                ),
            );
        }
    }
}

pub(crate) fn draw_bottom_dock(
    ui: &mut egui::Ui,
    dock_rect: egui::Rect,
    active_tab: &mut ActiveTab,
    pill_idx_anim: f32,
    power_profile: PowerProfile,
    fps_ema: f32,
    translucent: bool,
) {
    let dp = ui.painter();
    if translucent {
        dp.rect_filled(
            dock_rect,
            14.0,
            egui::Color32::from_rgba_unmultiplied(11, 13, 17, 135),
        );
        dp.rect_stroke(
            dock_rect,
            14.0,
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(255, 255, 255, 28),
            ),
        );
    }

    // Left: Folded-wing white geometric emblem + ISDC-GCS
    let lc = egui::pos2(dock_rect.left() + 24.0, dock_rect.center().y);
    dp.add(egui::Shape::convex_polygon(
        vec![
            lc + egui::vec2(-10.0, -4.0),
            lc + egui::vec2(-2.0, -10.0),
            lc + egui::vec2(2.0, 2.0),
            lc + egui::vec2(-6.0, 10.0),
        ],
        egui::Color32::WHITE,
        egui::Stroke::NONE,
    ));
    dp.add(egui::Shape::convex_polygon(
        vec![
            lc + egui::vec2(2.0, -4.0),
            lc + egui::vec2(10.0, -8.0),
            lc + egui::vec2(6.0, 8.0),
            lc + egui::vec2(-1.0, 10.0),
        ],
        egui::Color32::from_rgb(200, 208, 220),
        egui::Stroke::NONE,
    ));
    dp.text(
        lc + egui::vec2(18.0, 0.0),
        egui::Align2::LEFT_CENTER,
        "ISDC-GCS",
        egui::FontId::proportional(15.0),
        egui::Color32::WHITE,
    );

    // Center: 4 clean vector icon buttons (HUD, MAP, LOG, CFG)
    let tabs = [
        (ActiveTab::FlightHud, 0usize, "HUD (Flight)"),
        (ActiveTab::MapAndMission, 1usize, "MAP (Mission)"),
        (ActiveTab::BenchAndLogs, 2usize, "LOG (Bench)"),
        (ActiveTab::Settings, 3usize, "CFG (Settings)"),
    ];
    let spacing = 46.0_f32;
    let start_x = dock_rect.center().x - 1.5 * spacing;
    // Smoothly gliding active white pill behind the selected icon
    let pill_x = start_x + pill_idx_anim * spacing;
    dp.rect_filled(
        egui::Rect::from_center_size(
            egui::pos2(pill_x, dock_rect.center().y),
            egui::vec2(26.0, 26.0),
        ),
        7.0,
        egui::Color32::WHITE,
    );
    for (tab, idx, tip) in tabs {
        let ic = egui::pos2(start_x + idx as f32 * spacing, dock_rect.center().y);
        let btn_rect = egui::Rect::from_center_size(ic, egui::vec2(30.0, 30.0));
        let resp = ui
            .interact(
                btn_rect,
                ui.id().with(("dock_tab", idx)),
                egui::Sense::click(),
            )
            .on_hover_text(tip);
        if resp.clicked() {
            *active_tab = tab;
        }
        let active = *active_tab == tab;
        let fg = if active {
            theme::BG_DOCK
        } else if resp.hovered() {
            egui::Color32::WHITE
        } else {
            egui::Color32::from_rgba_unmultiplied(220, 226, 236, 185)
        };
        match idx {
            0 => {
                dp.add(egui::Shape::convex_polygon(
                    vec![
                        ic + egui::vec2(0.0, -7.0),
                        ic + egui::vec2(7.0, -1.0),
                        ic + egui::vec2(5.0, -1.0),
                        ic + egui::vec2(5.0, 6.0),
                        ic + egui::vec2(-5.0, 6.0),
                        ic + egui::vec2(-5.0, -1.0),
                        ic + egui::vec2(-7.0, -1.0),
                    ],
                    fg,
                    egui::Stroke::NONE,
                ));
            }
            1 => {
                dp.circle_stroke(ic, 7.0, egui::Stroke::new(1.8_f32, fg));
                dp.line_segment(
                    [ic, ic + egui::vec2(0.0, -7.0)],
                    egui::Stroke::new(1.8_f32, fg),
                );
                dp.line_segment(
                    [ic, ic + egui::vec2(6.0, 3.0)],
                    egui::Stroke::new(1.8_f32, fg),
                );
            }
            2 => {
                dp.rect_stroke(
                    egui::Rect::from_center_size(ic, egui::vec2(12.0, 12.0)),
                    3.0,
                    egui::Stroke::new(1.8_f32, fg),
                );
                dp.circle_filled(ic, 2.5, fg);
            }
            _ => {
                dp.circle_stroke(ic, 7.0, egui::Stroke::new(1.8_f32, fg));
                dp.add(egui::Shape::line(
                    vec![
                        ic + egui::vec2(-5.0, 1.0),
                        ic + egui::vec2(-2.0, -3.0),
                        ic + egui::vec2(1.5, 3.0),
                        ic + egui::vec2(5.0, -1.0),
                    ],
                    egui::Stroke::new(1.6_f32, fg),
                ));
            }
        }
    }

    // Right: Fullscreen toggle [FS] + Pilot label + rounded-square avatar badge
    let av_rect = egui::Rect::from_center_size(
        egui::pos2(dock_rect.right() - 24.0, dock_rect.center().y),
        egui::vec2(28.0, 28.0),
    );
    dp.rect_filled(av_rect, 7.0, theme::BG_ELEVATED);
    dp.rect_stroke(av_rect, 7.0, egui::Stroke::new(1.2_f32, theme::ACCENT_LIME));
    dp.text(
        av_rect.center(),
        egui::Align2::CENTER_CENTER,
        "P1",
        egui::FontId::monospace(10.5),
        theme::ACCENT_LIME,
    );
    let fs_rect = egui::Rect::from_center_size(
        egui::pos2(av_rect.left() - 22.0, dock_rect.center().y),
        egui::vec2(26.0, 26.0),
    );
    let fs_resp = ui
        .interact(fs_rect, ui.id().with("dock_fs_btn"), egui::Sense::click())
        .on_hover_text("Toggle Fullscreen (F11)");
    dp.rect_filled(fs_rect, 6.0, theme::BG_ELEVATED);
    dp.rect_stroke(
        fs_rect,
        6.0,
        egui::Stroke::new(
            1.0_f32,
            if fs_resp.hovered() {
                theme::ACCENT_LIME
            } else {
                theme::BORDER_HAIRLINE
            },
        ),
    );
    dp.text(
        fs_rect.center(),
        egui::Align2::CENTER_CENTER,
        "FS",
        egui::FontId::monospace(9.5),
        theme::TEXT_PRIMARY,
    );
    if fs_resp.clicked() {
        ui.ctx()
            .send_viewport_cmd(egui::ViewportCommand::Fullscreen(
                !ui.ctx().input(|i| i.viewport().fullscreen.unwrap_or(false)),
            ));
    }
    let pwr_lbl = match power_profile {
        PowerProfile::CompetitionMax => "COMP MAX",
        PowerProfile::Auto => "AUTO",
        PowerProfile::Eco => "ECO",
    };
    dp.text(
        egui::pos2(fs_rect.left() - 10.0, dock_rect.center().y),
        egui::Align2::RIGHT_CENTER,
        format!("ISDC-PILOT • {} • {:.0} FPS", pwr_lbl, fps_ema),
        egui::FontId::proportional(13.0),
        theme::TEXT_PRIMARY,
    );
}
