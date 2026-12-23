//! Mission Planner-Grade 3D Calibration Visualizers (Volumetric 3D Drone, Compass Sphere, RC Gimbals, ESC Cal, PID Step)

use crate::anim::SpringF32;
use crate::theme;
use eframe::egui;
use gcs_autopilot::PidTuningSample;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalSubTab {
    Accel6Axis,
    Compass3D,
    RadioCal,
    EscCal,
    FlightModes,
    PidTune,
}

impl CalSubTab {
    pub fn label(self) -> &'static str {
        match self {
            Self::Accel6Axis => "6-Axis Accel",
            Self::Compass3D => "3D Compass",
            Self::RadioCal => "RC Radio",
            Self::EscCal => "ESC & Motors",
            Self::FlightModes => "Flight Modes",
            Self::PidTune => "PID Tune",
        }
    }

    pub fn index(self) -> usize {
        match self {
            Self::Accel6Axis => 0,
            Self::Compass3D => 1,
            Self::RadioCal => 2,
            Self::EscCal => 3,
            Self::FlightModes => 4,
            Self::PidTune => 5,
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub struct AccelPose {
    pub name: &'static str,
    pub roll_deg: f32,
    pub pitch_deg: f32,
}

pub const ACCEL_POSES: [AccelPose; 6] = [
    AccelPose {
        name: "1. LEVEL",
        roll_deg: 0.0,
        pitch_deg: 0.0,
    },
    AccelPose {
        name: "2. LEFT SIDE",
        roll_deg: -90.0,
        pitch_deg: 0.0,
    },
    AccelPose {
        name: "3. RIGHT SIDE",
        roll_deg: 90.0,
        pitch_deg: 0.0,
    },
    AccelPose {
        name: "4. NOSE DOWN",
        roll_deg: 0.0,
        pitch_deg: -90.0,
    },
    AccelPose {
        name: "5. NOSE UP",
        roll_deg: 0.0,
        pitch_deg: 90.0,
    },
    AccelPose {
        name: "6. ON BACK",
        roll_deg: 180.0,
        pitch_deg: 0.0,
    },
];

pub struct Calibration3DState {
    pub active_subtab: CalSubTab,
    pub prev_subtab: CalSubTab,
    pub subtab_anim: SpringF32,
    pub subtab_pill_x: SpringF32,
    pub live_imu_mode: bool,
    pub accel_step: usize,
    pub accel_captured: [bool; 6],
    pub roll_spring: SpringF32,
    pub pitch_spring: SpringF32,
    pub yaw_spring: SpringF32,
    pub cam_yaw: f32,
    pub cam_pitch: f32,
    pub compass_running: bool,
    pub compass_progress: f32,
    pub compass_orbit_yaw: f32,
    pub compass_orbit_pitch: f32,
    pub rc_cal_active: bool,
    pub rc_min: [u16; 8],
    pub rc_max: [u16; 8],
    pub esc_cal_step: usize,
    pub motor_test_pct: [f32; 4],
    pub motor_spin_phases: [f32; 4],
    pub mode_names: [&'static str; 6],
    pub pid_p: f32,
    pub pid_i: f32,
    pub pid_d: f32,
    pub pid_axis: u8,
    pub pid_link_rp: bool,
    pub rat_p: [f32; 3],
    pub rat_i: [f32; 3],
    pub rat_d: [f32; 3],
    pub rat_fltd: [f32; 3],
    pub ang_p: [f32; 3],
    pub pid_backup: Option<([f32; 3], [f32; 3], [f32; 3], [f32; 3], [f32; 3])>,
}

impl Default for Calibration3DState {
    fn default() -> Self {
        Self {
            active_subtab: CalSubTab::Accel6Axis,
            prev_subtab: CalSubTab::Accel6Axis,
            subtab_anim: SpringF32::new(1.0),
            subtab_pill_x: SpringF32::new(0.0),
            live_imu_mode: true,
            accel_step: 0,
            accel_captured: [false; 6],
            roll_spring: SpringF32::new(0.0),
            pitch_spring: SpringF32::new(0.0),
            yaw_spring: SpringF32::new(0.25),
            cam_yaw: 0.55,
            cam_pitch: 0.42,
            compass_running: false,
            compass_progress: 0.0,
            compass_orbit_yaw: 0.4,
            compass_orbit_pitch: 0.35,
            rc_cal_active: false,
            rc_min: [1100; 8],
            rc_max: [1900; 8],
            esc_cal_step: 0,
            motor_test_pct: [0.0; 4],
            motor_spin_phases: [0.0; 4],
            mode_names: ["Stabilize", "AltHold", "Loiter", "RTL", "Auto", "Land"],
            pid_p: 0.135,
            pid_i: 0.135,
            pid_d: 0.0036,
            pid_axis: 0,
            pid_link_rp: true,
            rat_p: [0.135, 0.135, 0.18],
            rat_i: [0.135, 0.135, 0.018],
            rat_d: [0.0036, 0.0036, 0.0],
            rat_fltd: [20.0, 20.0, 20.0],
            ang_p: [4.5, 4.5, 4.5],
            pid_backup: None,
        }
    }
}

#[inline]
pub(crate) fn rotate_vec(pt: [f32; 3], roll: f32, pitch: f32, yaw: f32) -> [f32; 3] {
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let (sy, cy) = yaw.sin_cos();

    // Roll (+roll = right wing -Y drops toward -Z)
    let y1 = pt[1] * cr - pt[2] * sr;
    let z1 = pt[1] * sr + pt[2] * cr;
    let x1 = pt[0];

    // Pitch (+pitch = nose +X rises toward +Z)
    let x2 = x1 * cp - z1 * sp;
    let z2 = x1 * sp + z1 * cp;
    let y2 = y1;

    // Yaw (+yaw = NED clockwise turn from +X nose toward -Y right)
    [x2 * cy + y2 * sy, -x2 * sy + y2 * cy, z2]
}

#[inline]
fn cam_project(
    pt: [f32; 3],
    cam_pitch: f32,
    cam_yaw: f32,
    center: egui::Pos2,
    scale: f32,
) -> (egui::Pos2, f32) {
    // Orbit camera around world Z then tilt down by cam_pitch
    let (sy, cy) = cam_yaw.sin_cos();
    let (sp, cp) = cam_pitch.sin_cos();
    let x1 = pt[0] * cy - pt[1] * sy;
    let y1 = pt[0] * sy + pt[1] * cy;
    let z1 = pt[2];

    // Map world X->screenX, world Z->screenY (up), world Y->depth
    let sy_world = z1 * cp - y1 * sp;
    let depth = z1 * sp + y1 * cp;
    let persp = 4.2 / (4.2 - depth * 0.55).max(0.75);
    (
        egui::pos2(
            center.x + x1 * scale * persp,
            center.y - sy_world * scale * persp,
        ),
        depth,
    )
}

fn push_box_faces(
    faces: &mut Vec<(f32, Vec<egui::Pos2>, egui::Color32, egui::Color32)>,
    min: [f32; 3],
    max: [f32; 3],
    roll: f32,
    pitch: f32,
    yaw: f32,
    cam_pitch: f32,
    cam_yaw: f32,
    center: egui::Pos2,
    scale: f32,
    base_col: [u8; 3],
) {
    let v = [
        [min[0], min[1], min[2]],
        [max[0], min[1], min[2]],
        [max[0], max[1], min[2]],
        [min[0], max[1], min[2]],
        [min[0], min[1], max[2]],
        [max[0], min[1], max[2]],
        [max[0], max[1], max[2]],
        [min[0], max[1], max[2]],
    ];
    let proj: Vec<(egui::Pos2, f32)> = v
        .iter()
        .map(|&p| {
            let w = rotate_vec(p, roll, pitch, yaw);
            cam_project(w, cam_pitch, cam_yaw, center, scale)
        })
        .collect();

    let quads = [
        ([4, 5, 6, 7], 1.00_f32), // top
        ([0, 1, 2, 3], 0.45_f32), // bottom
        ([1, 2, 6, 5], 0.85_f32), // front (+X)
        ([0, 3, 7, 4], 0.62_f32), // back (-X)
        ([2, 3, 7, 6], 0.76_f32), // right
        ([0, 1, 5, 4], 0.70_f32), // left
    ];
    for (idx, shade) in quads {
        let z_avg = 0.25 * (proj[idx[0]].1 + proj[idx[1]].1 + proj[idx[2]].1 + proj[idx[3]].1);
        let fill = egui::Color32::from_rgb(
            (base_col[0] as f32 * shade) as u8,
            (base_col[1] as f32 * shade) as u8,
            (base_col[2] as f32 * shade) as u8,
        );
        let pts = vec![
            proj[idx[0]].0,
            proj[idx[1]].0,
            proj[idx[2]].0,
            proj[idx[3]].0,
        ];
        faces.push((
            z_avg,
            pts,
            fill,
            egui::Color32::from_rgba_unmultiplied(15, 20, 28, 180),
        ));
    }
}

/// Draws a true volumetric 3D shaded quadcopter with accurate ArduPilot Quad-X CW/CCW rotor rotation.
pub fn draw_3d_quadcopter(
    p: &egui::Painter,
    rect: egui::Rect,
    roll: f32,
    pitch: f32,
    yaw: f32,
    cam_pitch: f32,
    cam_yaw: f32,
    motor_phases: [f32; 4],
) {
    p.rect_filled(rect, 10.0, theme::BG_CANVAS);
    p.rect_stroke(
        rect,
        10.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );

    let c = rect.center();
    let scale = rect.width().min(rect.height()) * 0.34;

    // 3D Floor Reference Grid
    let floor_z = -0.58_f32;
    for i in -3..=3 {
        let g = i as f32 * 0.44;
        let (a0, _) = cam_project([-1.32, g, floor_z], cam_pitch, cam_yaw, c, scale);
        let (a1, _) = cam_project([1.32, g, floor_z], cam_pitch, cam_yaw, c, scale);
        p.line_segment(
            [a0, a1],
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(56, 189, 248, 24),
            ),
        );
        let (b0, _) = cam_project([g, -1.32, floor_z], cam_pitch, cam_yaw, c, scale);
        let (b1, _) = cam_project([g, 1.32, floor_z], cam_pitch, cam_yaw, c, scale);
        p.line_segment(
            [b0, b1],
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(56, 189, 248, 24),
            ),
        );
    }

    // Soft 3D Floor Shadow under Drone
    let mut shadow_pts = Vec::with_capacity(16);
    for k in 0..16 {
        let a = (k as f32 / 16.0) * std::f32::consts::TAU;
        let (sp, _) = cam_project(
            [a.cos() * 0.72, a.sin() * 0.72, floor_z + 0.01],
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        shadow_pts.push(sp);
    }
    p.add(egui::Shape::convex_polygon(
        shadow_pts,
        egui::Color32::from_rgba_unmultiplied(0, 0, 0, 95),
        egui::Stroke::NONE,
    ));

    // Volumetric 3D Shaded Mesh Faces (painter's algorithm Z-sorted)
    let mut faces: Vec<(f32, Vec<egui::Pos2>, egui::Color32, egui::Color32)> = Vec::new();
    // Main carbon fuselage
    push_box_faces(
        &mut faces,
        [-0.36, -0.18, -0.09],
        [0.36, 0.18, 0.09],
        roll,
        pitch,
        yaw,
        cam_pitch,
        cam_yaw,
        c,
        scale,
        [58, 66, 82],
    );
    // Top LiPo Battery Pack
    push_box_faces(
        &mut faces,
        [-0.26, -0.11, 0.09],
        [0.16, 0.11, 0.21],
        roll,
        pitch,
        yaw,
        cam_pitch,
        cam_yaw,
        c,
        scale,
        [38, 128, 175],
    );
    // Front Nose Gimbal / FPV Camera Pod (Lime-Yellow accent)
    push_box_faces(
        &mut faces,
        [0.34, -0.10, -0.10],
        [0.49, 0.10, 0.06],
        roll,
        pitch,
        yaw,
        cam_pitch,
        cam_yaw,
        c,
        scale,
        [217, 249, 77],
    );

    // 4 Landing Gear Skids
    for (sx, sy) in [(-0.22, -0.22), (0.22, -0.22), (-0.22, 0.22), (0.22, 0.22)] {
        push_box_faces(
            &mut faces,
            [sx - 0.03, sy - 0.03, -0.34],
            [sx + 0.03, sy + 0.03, -0.08],
            roll,
            pitch,
            yaw,
            cam_pitch,
            cam_yaw,
            c,
            scale,
            [90, 100, 118],
        );
    }
    push_box_faces(
        &mut faces,
        [-0.34, -0.25, -0.37],
        [0.34, -0.19, -0.33],
        roll,
        pitch,
        yaw,
        cam_pitch,
        cam_yaw,
        c,
        scale,
        [130, 142, 160],
    );
    push_box_faces(
        &mut faces,
        [-0.34, 0.19, -0.37],
        [0.34, 0.25, -0.33],
        roll,
        pitch,
        yaw,
        cam_pitch,
        cam_yaw,
        c,
        scale,
        [130, 142, 160],
    );

    // 4 Motor Bells at ArduPilot Quad-X Arm Tips:
    // M1 = Front-Right (CCW +1), M2 = Rear-Left (CCW +1), M3 = Front-Left (CW -1), M4 = Rear-Right (CW -1)
    let arms = [
        (
            [0.74_f32, -0.74, 0.04],
            "M1 CCW",
            1.0_f32,
            theme::ACCENT_LIME,
        ),
        ([-0.74, 0.74, 0.04], "M2 CCW", 1.0_f32, theme::ACCENT_LIME),
        ([0.74, 0.74, 0.04], "M3 CW", -1.0_f32, theme::SEMANTIC_MESH),
        (
            [-0.74, -0.74, 0.04],
            "M4 CW",
            -1.0_f32,
            theme::SEMANTIC_MESH,
        ),
    ];
    for &(arm, _, _, _) in &arms {
        let bell_col = if arm[0] > 0.0 {
            [200, 232, 72]
        } else {
            [56, 189, 248]
        };
        push_box_faces(
            &mut faces,
            [arm[0] - 0.07, arm[1] - 0.07, arm[2] - 0.04],
            [arm[0] + 0.07, arm[1] + 0.07, arm[2] + 0.08],
            roll,
            pitch,
            yaw,
            cam_pitch,
            cam_yaw,
            c,
            scale,
            bell_col,
        );
    }

    // Draw Arms first (behind/inside), then Z-sorted faces
    let (orig, _) = cam_project(
        rotate_vec([0.0, 0.0, 0.0], roll, pitch, yaw),
        cam_pitch,
        cam_yaw,
        c,
        scale,
    );
    for &(arm, _, _, _) in &arms {
        let (end_p, _) = cam_project(
            rotate_vec(arm, roll, pitch, yaw),
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        p.line_segment(
            [orig, end_p],
            egui::Stroke::new(4.5_f32, egui::Color32::from_rgb(175, 185, 200)),
        );
    }

    faces.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (_, pts, fill, stroke_col) in faces {
        p.add(egui::Shape::convex_polygon(
            pts,
            fill,
            egui::Stroke::new(0.8_f32, stroke_col),
        ));
    }

    // 3D Spinning Rotor Discs + True CW/CCW Blade Rotation + Labels
    for (m_idx, &(arm, m_lbl, dir, col)) in arms.iter().enumerate() {
        let phase = motor_phases[m_idx] * dir;
        let mut ring = Vec::with_capacity(21);
        for k in 0..=20 {
            let a = (k as f32 / 20.0) * std::f32::consts::TAU;
            let rw = rotate_vec(
                [
                    arm[0] + a.cos() * 0.34,
                    arm[1] + a.sin() * 0.34,
                    arm[2] + 0.11,
                ],
                roll,
                pitch,
                yaw,
            );
            let (rp, _) = cam_project(rw, cam_pitch, cam_yaw, c, scale);
            ring.push(rp);
        }
        p.add(egui::Shape::convex_polygon(
            ring[..20].to_vec(),
            egui::Color32::from_rgba_unmultiplied(col.r(), col.g(), col.b(), 28),
            egui::Stroke::new(1.4_f32, col),
        ));
        let (b0, _) = cam_project(
            rotate_vec(
                [
                    arm[0] + phase.cos() * 0.31,
                    arm[1] + phase.sin() * 0.31,
                    arm[2] + 0.11,
                ],
                roll,
                pitch,
                yaw,
            ),
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        let (b1, _) = cam_project(
            rotate_vec(
                [
                    arm[0] - phase.cos() * 0.31,
                    arm[1] - phase.sin() * 0.31,
                    arm[2] + 0.11,
                ],
                roll,
                pitch,
                yaw,
            ),
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        p.line_segment([b0, b1], egui::Stroke::new(2.2_f32, col));
        let (lbl_p, _) = cam_project(
            rotate_vec([arm[0], arm[1], arm[2] + 0.24], roll, pitch, yaw),
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        p.text(
            lbl_p,
            egui::Align2::CENTER_CENTER,
            m_lbl,
            egui::FontId::monospace(9.5),
            col,
        );
    }

    // 3D Body Axes (X=Red Forward, Y=Green Right, Z=Blue Up)
    for (axis, col, lbl) in [
        ([0.95, 0.0, 0.0], theme::SEMANTIC_CRIT, "X"),
        ([0.0, 0.95, 0.0], theme::SEMANTIC_SAFE, "Y"),
        ([0.0, 0.0, 0.85], theme::SEMANTIC_MESH, "Z"),
    ] {
        let (tip, _) = cam_project(
            rotate_vec(axis, roll, pitch, yaw),
            cam_pitch,
            cam_yaw,
            c,
            scale,
        );
        p.line_segment([orig, tip], egui::Stroke::new(1.8_f32, col));
        p.text(
            tip,
            egui::Align2::CENTER_CENTER,
            lbl,
            egui::FontId::monospace(10.0),
            col,
        );
    }
}

/// Draws Mission Planner-style 3D Magnetometer Calibration Sphere with animated sample coverage.
pub fn draw_3d_compass_sphere(
    p: &egui::Painter,
    rect: egui::Rect,
    orbit_yaw: f32,
    orbit_pitch: f32,
    progress: f32,
) {
    p.rect_filled(rect, 10.0, theme::BG_CANVAS);
    p.rect_stroke(
        rect,
        10.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );

    let c = rect.center();
    let scale = rect.width().min(rect.height()) * 0.38;

    for lat_deg in [-45.0f32, 0.0, 45.0] {
        let lat = lat_deg.to_radians();
        let mut pts = Vec::with_capacity(33);
        for i in 0..=32 {
            let lon = (i as f32 / 32.0) * std::f32::consts::TAU;
            let (pt, _) = cam_project(
                [lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin()],
                orbit_pitch,
                orbit_yaw,
                c,
                scale,
            );
            pts.push(pt);
        }
        p.add(egui::Shape::line(
            pts,
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(132, 140, 154, 45),
            ),
        ));
    }

    let total_pts = 96usize;
    let lit_pts = ((total_pts as f32) * progress.clamp(0.0, 1.0)).round() as usize;
    let golden = std::f32::consts::PI * (3.0 - 5.0f32.sqrt());

    let mut depth_sorted = Vec::with_capacity(total_pts);
    for i in 0..total_pts {
        let y = 1.0 - (i as f32 / (total_pts - 1) as f32) * 2.0;
        let r = (1.0 - y * y).max(0.0).sqrt();
        let theta = golden * i as f32;
        let (pos, z) = cam_project(
            [theta.cos() * r, theta.sin() * r, y],
            orbit_pitch,
            orbit_yaw,
            c,
            scale,
        );
        depth_sorted.push((z, pos, i < lit_pts));
    }
    depth_sorted.sort_by(|a, b| a.0.total_cmp(&b.0));

    for (z, pos, lit) in depth_sorted {
        let alpha = ((z + 1.2) / 2.2).clamp(0.25, 1.0);
        let col = if lit {
            egui::Color32::from_rgba_unmultiplied(217, 249, 77, (alpha * 255.0) as u8)
        } else {
            egui::Color32::from_rgba_unmultiplied(56, 189, 248, (alpha * 95.0) as u8)
        };
        p.circle_filled(pos, if lit { 3.5 } else { 2.0 }, col);
    }
}

/// Animated Mode-2 Dual-Stick Gimbal Visualizer for RC Radio Calibration.
pub fn draw_dual_stick_gimbals(p: &egui::Painter, rect: egui::Rect, ch: &[u16; 8]) {
    p.rect_filled(rect, 10.0, theme::BG_CANVAS);
    p.rect_stroke(
        rect,
        10.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );

    let norm = |pwm: u16| -> f32 { ((pwm as f32 - 1500.0) / 500.0).clamp(-1.0, 1.0) };
    let left_x = norm(ch[3]); // Yaw
    let left_y = -norm(ch[2]); // Throttle
    let right_x = norm(ch[0]); // Roll
    let right_y = -norm(ch[1]); // Pitch

    let half_w = rect.width() * 0.5;
    let r = (half_w * 0.34).min(rect.height() * 0.36);
    for (idx, (cx, sx, sy, lbl)) in [
        (rect.left() + half_w * 0.5, left_x, left_y, "THR / YAW"),
        (rect.left() + half_w * 1.5, right_x, right_y, "PIT / ROL"),
    ]
    .iter()
    .enumerate()
    {
        let center = egui::pos2(*cx, rect.center().y - 6.0);
        let box_rect = egui::Rect::from_center_size(center, egui::vec2(r * 2.0, r * 2.0));
        p.rect_stroke(
            box_rect,
            8.0,
            egui::Stroke::new(1.2_f32, theme::BORDER_HAIRLINE),
        );
        p.line_segment(
            [
                egui::pos2(center.x - r, center.y),
                egui::pos2(center.x + r, center.y),
            ],
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(132, 140, 154, 60),
            ),
        );
        p.line_segment(
            [
                egui::pos2(center.x, center.y - r),
                egui::pos2(center.x, center.y + r),
            ],
            egui::Stroke::new(
                1.0_f32,
                egui::Color32::from_rgba_unmultiplied(132, 140, 154, 60),
            ),
        );

        let stick = center + egui::vec2(sx * (r - 8.0), sy * (r - 8.0));
        p.line_segment(
            [center, stick],
            egui::Stroke::new(2.5_f32, theme::SEMANTIC_MESH),
        );
        p.circle_filled(
            stick,
            9.0,
            if idx == 0 {
                theme::ACCENT_LIME
            } else {
                theme::SEMANTIC_MESH
            },
        );
        p.circle_stroke(stick, 9.0, egui::Stroke::new(1.5_f32, theme::BG_DOCK));
        p.text(
            egui::pos2(center.x, box_rect.bottom() + 12.0),
            egui::Align2::CENTER_CENTER,
            *lbl,
            egui::FontId::monospace(10.0),
            theme::TEXT_MUTED,
        );
    }
}

/// Live Pixhawk `PID_TUNING` (msg 194) closed-loop Desired vs Achieved oscilloscope.
pub fn draw_live_pid_tuning_plot(
    p: &egui::Painter,
    rect: egui::Rect,
    samples: &[&PidTuningSample],
    axis_label: &str,
) {
    p.rect_filled(rect, 10.0, theme::BG_CANVAS);
    p.rect_stroke(
        rect,
        10.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );

    let inner = rect.shrink(16.0);
    let mut max_abs = 20.0_f32;
    for s in samples {
        max_abs = max_abs.max(s.desired.abs()).max(s.achieved.abs());
    }
    let mid_y = inner.center().y;
    p.line_segment(
        [
            egui::pos2(inner.left(), mid_y),
            egui::pos2(inner.right(), mid_y),
        ],
        egui::Stroke::new(
            1.0_f32,
            egui::Color32::from_rgba_unmultiplied(132, 140, 154, 65),
        ),
    );

    let n = samples.len().max(2);
    let mut des_pts = Vec::with_capacity(n);
    let mut ach_pts = Vec::with_capacity(n);
    for (i, s) in samples.iter().enumerate() {
        let x = inner.left() + (i as f32 / (n - 1).max(1) as f32) * inner.width();
        let dy = mid_y - (s.desired / max_abs).clamp(-1.0, 1.0) * (inner.height() * 0.42);
        let ay = mid_y - (s.achieved / max_abs).clamp(-1.0, 1.0) * (inner.height() * 0.42);
        des_pts.push(egui::pos2(x, dy));
        ach_pts.push(egui::pos2(x, ay));
    }
    if des_pts.len() >= 2 {
        p.add(egui::Shape::line(
            des_pts,
            egui::Stroke::new(2.0_f32, theme::ACCENT_CYAN),
        ));
        p.add(egui::Shape::line(
            ach_pts,
            egui::Stroke::new(2.2_f32, theme::ACCENT_LIME),
        ));
    }
    p.text(
        rect.min + egui::vec2(10.0, 8.0),
        egui::Align2::LEFT_TOP,
        format!("LIVE FC PID_TUNING ({axis_label}) • CYAN: Desired • LIME: Achieved (±{max_abs:.0} deg/s)"),
        egui::FontId::monospace(9.5),
        theme::TEXT_MUTED,
    );
    if let Some(last) = samples.last() {
        p.text(
            egui::pos2(rect.right() - 10.0, rect.bottom() - 8.0),
            egui::Align2::RIGHT_BOTTOM,
            format!(
                "P:{:.3}  I:{:.3}  D:{:.3}  FF:{:.3}",
                last.p, last.i, last.d, last.ff
            ),
            egui::FontId::monospace(9.5),
            theme::ACCENT_CYAN,
        );
    }
}

/// Animated PID Step-Response Curve (Offline P + I + D simulator when `PID_TUNING` is not streaming).
pub fn draw_pid_step_response(
    p: &egui::Painter,
    rect: egui::Rect,
    pid_p: f32,
    pid_i: f32,
    pid_d: f32,
    time_sec: f32,
) {
    p.rect_filled(rect, 10.0, theme::BG_CANVAS);
    p.rect_stroke(
        rect,
        10.0,
        egui::Stroke::new(1.0_f32, theme::BORDER_HAIRLINE),
    );

    let pad = 16.0_f32;
    let inner = rect.shrink(pad);
    let target_y = inner.top() + inner.height() * 0.25;
    p.line_segment(
        [
            egui::pos2(inner.left(), target_y),
            egui::pos2(inner.right(), target_y),
        ],
        egui::Stroke::new(
            1.0_f32,
            egui::Color32::from_rgba_unmultiplied(56, 189, 248, 90),
        ),
    );

    // Discrete-time PID + 2nd-order airframe simulation (shows P rise, I steady-state elimination, D damping)
    let dt_sim = 0.015_f32;
    let mut y_val = 0.0_f32;
    let mut vel = 0.0_f32;
    let mut integ = 0.0_f32;
    let mut prev_err = 1.0_f32;
    let mut pts = Vec::with_capacity(81);
    for i in 0..=80 {
        let err = 1.0 - y_val;
        integ = (integ + err * dt_sim).clamp(-2.0, 2.0);
        let deriv = (err - prev_err) / dt_sim;
        prev_err = err;
        let u = pid_p * 65.0 * err + pid_i * 45.0 * integ + pid_d * 18.0 * deriv;
        let accel = (u - 2.2 * vel) * 4.5;
        vel += accel * dt_sim;
        y_val += vel * dt_sim;

        let x = inner.left() + (i as f32 / 80.0) * inner.width();
        let y = inner.bottom() - y_val.clamp(0.0, 1.35) * (inner.height() * 0.75);
        pts.push(egui::pos2(x, y));
    }
    p.add(egui::Shape::line(
        pts.clone(),
        egui::Stroke::new(2.4_f32, theme::ACCENT_LIME),
    ));
    let scan_t = (time_sec * 0.8).fract();
    let scan_f = scan_t * 80.0;
    let i0 = (scan_f.floor() as usize).min(79);
    let frac = scan_f - i0 as f32;
    let scan_pos = pts[i0].lerp(pts[i0 + 1], frac);
    let edge_fade = (scan_t / 0.1).min((1.0 - scan_t) / 0.1).clamp(0.0, 1.0);
    p.circle_filled(
        scan_pos,
        4.0,
        egui::Color32::from_rgba_unmultiplied(255, 255, 255, (edge_fade * 255.0) as u8),
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rotate_vec_matches_aerospace_roll_pitch_yaw_signs() {
        // +Pitch (nose up): nose (+X) lifts toward +Z
        let pitched = rotate_vec([1.0, 0.0, 0.0], 0.0, 0.5, 0.0);
        assert!(pitched[2] > 0.4);

        // +Roll (right bank): right wing (-Y) dips toward -Z
        let rolled = rotate_vec([0.0, -1.0, 0.0], 0.5, 0.0, 0.0);
        assert!(rolled[2] < -0.4);

        // +Yaw (clockwise): nose (+X) rotates toward right wing (-Y)
        let yawed = rotate_vec([1.0, 0.0, 0.0], 0.0, 0.0, 0.5);
        assert!(yawed[1] < -0.4);
    }
}
