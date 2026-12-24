//! 1:1 Bento Cockpit Design Tokens (Dark Matte #0D0E10 / #16181C)

use egui::{Color32, Rounding, Stroke, Style, Visuals};

pub const BG_CANVAS: Color32 = Color32::from_rgb(13, 14, 16); // #0D0E10 outer shell
pub const BG_DOCK: Color32 = Color32::from_rgb(11, 13, 17); // #0B0D11 bottom navigation dock
pub const BG_RAIL: Color32 = Color32::from_rgb(18, 20, 23); // #121417 left icon rail
pub const BG_PANEL: Color32 = Color32::from_rgb(22, 24, 28); // #16181C bento cards
pub const BG_ELEVATED: Color32 = Color32::from_rgb(32, 35, 41); // #202329 pills & controls
pub const BORDER_HAIRLINE: Color32 = Color32::from_rgb(42, 46, 54); // #2A2E36 subtle 1px border

pub const TEXT_PRIMARY: Color32 = Color32::from_rgb(242, 244, 248);
pub const TEXT_MUTED: Color32 = Color32::from_rgb(132, 140, 154);

pub const ACCENT_LIME: Color32 = Color32::from_rgb(217, 249, 77); // #D9F94D DroneDex lime-yellow
pub const ACCENT_CYAN: Color32 = Color32::from_rgb(0, 229, 255); // #00E5FF Kiroshi / Pilot Studio cyan
pub const GLASS_CAPSULE: Color32 = Color32::from_rgba_premultiplied(17, 21, 29, 224);
pub const GLASS_SUBTLE: Color32 = Color32::from_rgba_premultiplied(13, 16, 23, 198);
pub const GLASS_STROKE: Color32 = Color32::from_rgba_premultiplied(58, 69, 86, 230);
pub const GLASS_HIGHLIGHT: Color32 = Color32::from_rgba_premultiplied(34, 38, 46, 36);
pub const SEMANTIC_SAFE: Color32 = Color32::from_rgb(34, 197, 94); // #22C55E
pub const SEMANTIC_WARN: Color32 = Color32::from_rgb(234, 179, 8); // #EAB308 yellow/amber accent
pub const SEMANTIC_CRIT: Color32 = Color32::from_rgb(239, 68, 68); // #EF4444
pub const SEMANTIC_MESH: Color32 = Color32::from_rgb(56, 189, 248); // #38BDF8 cyan badge
pub const SEMANTIC_TARGET: Color32 = Color32::from_rgb(234, 179, 8); // #EAB308 yellow target box

pub fn paint_glass_card(p: &egui::Painter, rect: egui::Rect, rounding: f32) {
    p.rect_filled(rect, rounding, GLASS_CAPSULE);
    p.rect_stroke(rect, rounding, Stroke::new(1.0_f32, GLASS_STROKE));
    if rect.width() > 24.0 {
        p.line_segment(
            [
                egui::pos2(rect.left() + rounding.max(4.0), rect.top() + 1.0),
                egui::pos2(rect.right() - rounding.max(4.0), rect.top() + 1.0),
            ],
            Stroke::new(1.0_f32, GLASS_HIGHLIGHT),
        );
    }
}

pub fn apply_tactical_theme(ctx: &egui::Context) {
    let mut visuals = Visuals::dark();
    visuals.window_fill = BG_PANEL;
    visuals.panel_fill = BG_CANVAS;
    visuals.extreme_bg_color = BG_CANVAS;
    visuals.widgets.noninteractive.bg_fill = BG_PANEL;
    visuals.widgets.noninteractive.bg_stroke = Stroke::new(1.0_f32, BORDER_HAIRLINE);
    visuals.widgets.noninteractive.fg_stroke = Stroke::new(1.0_f32, TEXT_PRIMARY);
    visuals.widgets.inactive.bg_fill = Color32::from_rgb(54, 62, 76);
    visuals.widgets.inactive.bg_stroke = Stroke::new(1.0_f32, GLASS_STROKE);
    visuals.widgets.inactive.rounding = Rounding::same(8.0);
    visuals.widgets.hovered.bg_fill = Color32::from_rgb(66, 76, 94);
    visuals.widgets.hovered.bg_stroke = Stroke::new(1.0_f32, ACCENT_CYAN);
    visuals.widgets.hovered.rounding = Rounding::same(8.0);
    visuals.widgets.active.bg_fill = Color32::from_rgb(74, 86, 106);
    visuals.widgets.active.rounding = Rounding::same(8.0);
    visuals.selection.bg_fill = ACCENT_CYAN;
    visuals.selection.stroke = Stroke::new(1.0_f32, ACCENT_CYAN);
    visuals.slider_trailing_fill = true;
    visuals.window_rounding = Rounding::same(14.0);

    let mut style: Style = (*ctx.style()).clone();
    style.visuals = visuals;
    style.spacing.item_spacing = egui::vec2(8.0, 6.0);
    style.spacing.window_margin = egui::Margin::same(10.0);
    ctx.set_style(style);
}
