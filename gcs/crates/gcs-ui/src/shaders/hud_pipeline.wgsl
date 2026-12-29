// WGPU Direct 1-Pass Dual-Cam HUD Shader (Raw Live Texture Composite, Zero Upscaling/FG)

struct HudUniforms {
    time_sec: f32,
    width: f32,
    height: f32,
    roll_rad: f32,
    pitch_rad: f32,
    reticle_dx_norm: f32,
    reticle_dy_norm: f32,
    fit_to_screen: f32,
    loupe_roi: vec4<f32>, // [x0, y0, x1, y1]
    pip_rect: vec4<f32>,  // [x0, y0, x1, y1]
    show_loupe: f32,
    alert_level: f32,
    has_cam1: f32,
    has_cam2: f32,
    layout_mode: f32,     // 0=PiP, 1=SplitH, 2=SplitV, 3=Focus70/30, 4=Cam1Only, 5=Cam2Only
    vision_lut_mode: f32, // 0=TrueColor, 1=CamoEdgeBoost, 2=Ironbow, 3=NightAmp
    wb_r_gain: f32,
    wb_b_gain: f32,
    cam1_rot180: f32,
    cam2_rot180: f32,
    _pad1: f32,
    _pad2: f32,
};

@group(0) @binding(0) var<uniform> u: HudUniforms;
@group(0) @binding(1) var cam1_tex: texture_2d<f32>;
@group(0) @binding(2) var cam2_tex: texture_2d<f32>;
@group(0) @binding(3) var cam_samp: sampler;

struct VsOut {
    @builtin(position) pos: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs_main(@builtin(vertex_index) idx: u32) -> VsOut {
    var out: VsOut;
    let x = f32(i32(idx) & 1);
    let y = f32(i32(idx >> 1) & 1);
    out.pos = vec4<f32>(x * 4.0 - 1.0, 1.0 - y * 4.0, 0.0, 1.0);
    out.uv = vec2<f32>(x * 2.0, y * 2.0);
    return out;
}

fn mars_fallback(uv: vec2<f32>, _t: f32) -> vec3<f32> {
    // Sleek dark cockpit tactical slate + subtle 48px hairline grid when Cam 1 is in standby
    let px = uv * vec2<f32>(max(u.width, 1.0), max(u.height, 1.0));
    let d_center = length(uv - vec2<f32>(0.5, 0.48));
    let radial = clamp(1.0 - d_center * 0.85, 0.0, 1.0);
    let base = mix(vec3<f32>(0.039, 0.049, 0.068), vec3<f32>(0.072, 0.092, 0.128), radial);
    let gx = abs(fract(px.x / 48.0) - 0.5) * 48.0;
    let gy = abs(fract(px.y / 48.0) - 0.5) * 48.0;
    let grid = 1.0 - smoothstep(0.0, 1.1, min(gx, gy));
    return base + vec3<f32>(0.016, 0.024, 0.036) * grid * radial;
}

fn sample_cam_tex(tex: texture_2d<f32>, uv: vec2<f32>, box_aspect: f32, rot180: f32) -> vec3<f32> {
    let dims = textureDimensions(tex);
    let tex_aspect = f32(max(dims.x, 1u)) / f32(max(dims.y, 1u));
    var out_uv = uv;
    if (u.fit_to_screen > 0.5) {
        // Cover (Fit-to-Screen): fill pane cleanly with zero side bars while keeping aspect ratio
        if (box_aspect > tex_aspect) {
            out_uv.y = (uv.y - 0.5) * (tex_aspect / box_aspect) + 0.5;
        } else {
            out_uv.x = (uv.x - 0.5) * (box_aspect / tex_aspect) + 0.5;
        }
    } else {
        // Contain (Original Aspect)
        if (box_aspect > tex_aspect) {
            out_uv.x = (uv.x - 0.5) * (box_aspect / tex_aspect) + 0.5;
        } else {
            out_uv.y = (uv.y - 0.5) * (tex_aspect / box_aspect) + 0.5;
        }
    }
    if (out_uv.x < 0.0 || out_uv.x > 1.0 || out_uv.y < 0.0 || out_uv.y > 1.0) {
        return vec3<f32>(0.03, 0.04, 0.06);
    }
    if (rot180 > 0.5) {
        out_uv = vec2<f32>(1.0, 1.0) - out_uv;
    }
    let tuv = clamp(out_uv, vec2<f32>(0.001), vec2<f32>(0.999));
    let rgb = textureSampleLevel(tex, cam_samp, tuv, 0.0).rgb;
    return clamp(rgb * vec3<f32>(u.wb_r_gain, 1.0, u.wb_b_gain), vec3<f32>(0.0), vec3<f32>(1.0));
}

fn sample_cam1(uv: vec2<f32>, box_aspect: f32) -> vec3<f32> {
    if (u.has_cam1 < 0.5) {
        return mars_fallback(uv, u.time_sec);
    }
    return sample_cam_tex(cam1_tex, uv, box_aspect, u.cam1_rot180);
}

fn sample_cam2(uv: vec2<f32>, box_aspect: f32) -> vec3<f32> {
    if (u.has_cam2 < 0.5) {
        return vec3<f32>(0.06, 0.08, 0.11);
    }
    return sample_cam_tex(cam2_tex, uv, box_aspect, u.cam2_rot180);
}

fn sd_segment(p: vec2<f32>, a: vec2<f32>, b: vec2<f32>) -> f32 {
    let pa = p - a;
    let ba = b - a;
    let h = clamp(dot(pa, ba) / max(dot(ba, ba), 1e-6), 0.0, 1.0);
    return length(pa - ba * h);
}

@fragment
fn fs_main(in: VsOut) -> @location(0) vec4<f32> {
    let uv = clamp(in.uv, vec2<f32>(0.0), vec2<f32>(1.0));
    let aspect = u.width / max(u.height, 1.0);
    let m = i32(u.layout_mode + 0.5);
    var col = vec3<f32>(0.04, 0.06, 0.08);
    var in_overlay = false;

    // Early-out 1: 4x Target Loupe (Direct sample from live cam1_tex)
    if (u.show_loupe > 0.5 && u.has_cam1 > 0.5 && (m == 0 || m == 4)) {
        let l_min = vec2<f32>(0.805, 0.155);
        let l_max = vec2<f32>(0.982, 0.375);
        if (all(uv >= l_min) && all(uv <= l_max)) {
            in_overlay = true;
            let border = min(min(uv.x - l_min.x, l_max.x - uv.x), min(uv.y - l_min.y, l_max.y - uv.y));
            if (border < 0.0014) {
                col = vec3<f32>(0.21, 0.25, 0.31);
            } else {
                let local_uv = (uv - l_min) / (l_max - l_min);
                var roi_uv = clamp(mix(u.loupe_roi.xy, u.loupe_roi.zw, local_uv), vec2<f32>(0.001), vec2<f32>(0.999));
                if (u.cam1_rot180 > 0.5) {
                    roi_uv = vec2<f32>(1.0, 1.0) - roi_uv;
                }
                let rgb = textureSampleLevel(cam1_tex, cam_samp, roi_uv, 0.0).rgb;
                col = clamp(rgb * vec3<f32>(u.wb_r_gain, 1.0, u.wb_b_gain), vec3<f32>(0.0), vec3<f32>(1.0));
            }
        }
    }

    // Early-out 2: Dual-Dock / Draggable Secondary Camera PiP
    if (!in_overlay && m == 0 && u.has_cam2 > 0.5) {
        let pip_min = u.pip_rect.xy;
        let pip_max = u.pip_rect.zw;
        if (all(uv >= pip_min) && all(uv <= pip_max)) {
            in_overlay = true;
            let border = min(min(uv.x - pip_min.x, pip_max.x - uv.x), min(uv.y - pip_min.y, pip_max.y - uv.y));
            if (border < 0.0014) {
                col = vec3<f32>(0.21, 0.25, 0.31);
            } else {
                let local_uv = (uv - pip_min) / max(pip_max - pip_min, vec2<f32>(0.01));
                let pip_aspect = aspect * ((pip_max.x - pip_min.x) / max(pip_max.y - pip_min.y, 0.01));
                col = sample_cam2(local_uv, pip_aspect);
            }
        }
    }

    // Main background pass (only runs when not occluded by PiP or Loupe)
    if (!in_overlay) {
        if (m == 1) {
            if (uv.x < 0.499) {
                col = sample_cam1(vec2<f32>(uv.x * 2.0, uv.y), aspect * 0.5);
            } else if (uv.x > 0.501) {
                col = sample_cam2(vec2<f32>((uv.x - 0.5) * 2.0, uv.y), aspect * 0.5);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 2) {
            if (uv.y < 0.498) {
                col = sample_cam1(vec2<f32>(uv.x, uv.y * 2.0), aspect * 2.0);
            } else if (uv.y > 0.502) {
                col = sample_cam2(vec2<f32>(uv.x, (uv.y - 0.5) * 2.0), aspect * 2.0);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 3) {
            if (uv.x < 0.699) {
                col = sample_cam1(vec2<f32>(uv.x / 0.7, uv.y), aspect * 0.7);
            } else if (uv.x > 0.701) {
                col = sample_cam2(vec2<f32>((uv.x - 0.7) / 0.3, uv.y), aspect * 0.3);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 5) {
            col = sample_cam2(uv, aspect);
        } else {
            col = sample_cam1(uv, aspect);
        }

        // GPU Vision LUTs (0=TrueColor, 1=Camo Edge-Boost, 2=Ironbow False-Color, 3=Night-Amp)
        let lut_m = i32(round(u.vision_lut_mode));
        if (lut_m == 1) {
            let luma = dot(col, vec3<f32>(0.299, 0.587, 0.114));
            let chroma = col - vec3<f32>(luma);
            let boost_luma = clamp((luma - 0.5) * 1.45 + 0.5, 0.0, 1.0);
            col = clamp(vec3<f32>(boost_luma) + chroma * 1.65, vec3<f32>(0.0), vec3<f32>(1.0));
        } else if (lut_m == 2) {
            let t = clamp(dot(col, vec3<f32>(0.299, 0.587, 0.114)), 0.0, 1.0);
            let r = smoothstep(0.25, 0.75, t);
            let g = smoothstep(0.55, 1.0, t);
            let b = sin(t * 3.14159) * 0.55 * (1.0 - smoothstep(0.65, 1.0, t));
            col = vec3<f32>(r, g, b);
        } else if (lut_m == 3) {
            let t = clamp(pow(dot(col, vec3<f32>(0.299, 0.587, 0.114)), 0.65) * 1.35, 0.0, 1.0);
            col = vec3<f32>(t * 0.18, t, t * 0.35);
        }

        // Vector HUD centered on Cam 1's pane
        let hud_cx = select(select(select(0.50, 0.35, m == 3), 0.50, m == 2), 0.25, m == 1);
        let hud_cy = select(0.50, 0.25, m == 2);
        let p = vec2<f32>((uv.x - hud_cx) * aspect, uv.y - hud_cy);
        if (abs(p.x) < 0.26 && abs(p.y) < 0.22) {
            let c_r = cos(u.roll_rad);
            let s_r = sin(u.roll_rad);
            let pitch_off = clamp(u.pitch_rad * 0.16, -0.14, 0.14);
            // Screen +Y points down: pitching nose UP (+pitch_rad) drops Earth horizon downward (+Y)
            let rp = vec2<f32>(p.x * c_r - p.y * s_r, p.x * s_r + p.y * c_r) - vec2<f32>(0.0, pitch_off);
            let ladder_window = smoothstep(0.20, 0.13, abs(p.y));

            let d_h = min(
                min(
                    sd_segment(rp, vec2<f32>(-0.18, 0.0), vec2<f32>(-0.065, 0.0)),
                    sd_segment(rp, vec2<f32>(0.065, 0.0), vec2<f32>(0.18, 0.0))
                ),
                min(
                    sd_segment(rp, vec2<f32>(-0.18, 0.0), vec2<f32>(-0.18, 0.012)),
                    sd_segment(rp, vec2<f32>(0.18, 0.0), vec2<f32>(0.18, 0.012))
                )
            );
            let d_p1 = min(
                min(
                    sd_segment(rp, vec2<f32>(-0.095, 0.065), vec2<f32>(-0.045, 0.065)),
                    sd_segment(rp, vec2<f32>(0.045, 0.065), vec2<f32>(0.095, 0.065))
                ),
                min(
                    sd_segment(rp, vec2<f32>(-0.095, 0.065), vec2<f32>(-0.095, 0.056)),
                    sd_segment(rp, vec2<f32>(0.095, 0.065), vec2<f32>(0.095, 0.056))
                )
            );
            let d_p2 = min(
                min(
                    sd_segment(rp, vec2<f32>(-0.095, -0.065), vec2<f32>(-0.045, -0.065)),
                    sd_segment(rp, vec2<f32>(0.045, -0.065), vec2<f32>(0.095, -0.065))
                ),
                min(
                    sd_segment(rp, vec2<f32>(-0.095, -0.065), vec2<f32>(-0.095, -0.056)),
                    sd_segment(rp, vec2<f32>(0.095, -0.065), vec2<f32>(0.095, -0.056))
                )
            );
            let d_ladder = min(d_h, min(d_p1, d_p2));
            let ladder_shadow = (1.0 - smoothstep(0.0012, 0.0028, d_ladder)) * ladder_window;
            let ladder_line = (1.0 - smoothstep(0.0005, 0.0015, d_ladder)) * ladder_window;
            col = mix(col, vec3<f32>(0.02, 0.03, 0.04), ladder_shadow * 0.40);
            col = mix(col, vec3<f32>(0.92, 0.96, 1.0), ladder_line * 0.62);

            let d_cross = min(
                min(
                    sd_segment(p, vec2<f32>(-0.018, 0.0), vec2<f32>(-0.007, 0.0)),
                    sd_segment(p, vec2<f32>(0.007, 0.0), vec2<f32>(0.018, 0.0))
                ),
                min(
                    sd_segment(p, vec2<f32>(0.0, -0.016), vec2<f32>(0.0, -0.006)),
                    sd_segment(p, vec2<f32>(0.0, 0.006), vec2<f32>(0.0, 0.016))
                )
            );
            let d_dot = length(p) - 0.0018;
            let bore_a = 1.0 - smoothstep(0.0005, 0.0014, min(d_cross, d_dot));
            col = mix(col, vec3<f32>(0.96, 0.98, 1.0), bore_a * 0.88);

            let dc = p - vec2<f32>(u.reticle_dx_norm * aspect, u.reticle_dy_norm);
            let r_dist = length(dc);
            let d_ring = abs(r_dist - 0.026);
            let arc_mask = step(0.008, min(abs(dc.x), abs(dc.y)));
            let d_ret_ticks = min(
                sd_segment(dc, vec2<f32>(-0.035, 0.0), vec2<f32>(-0.022, 0.0)),
                sd_segment(dc, vec2<f32>(0.022, 0.0), vec2<f32>(0.035, 0.0))
            );
            let ret_ring_a = (1.0 - smoothstep(0.0006, 0.0016, d_ring)) * arc_mask;
            let ret_tick_a = 1.0 - smoothstep(0.0006, 0.0015, d_ret_ticks);
            let ret_a = max(ret_ring_a, ret_tick_a);
            col = mix(col, vec3<f32>(0.85, 0.98, 0.30), ret_a * 0.90);
        }
    }

    if (u.alert_level > 0.5) {
        let edge_dist = min(min(uv.x, 1.0 - uv.x), min(uv.y, 1.0 - uv.y));
        let edge_mask = 1.0 - smoothstep(0.0, 0.04, edge_dist);
        let pulse = 0.5 + 0.5 * sin(u.time_sec * 12.56);
        let alert_col = select(vec3<f32>(0.96, 0.62, 0.04), vec3<f32>(0.94, 0.27, 0.27), u.alert_level > 1.5);
        col = mix(col, alert_col, edge_mask * (0.25 + 0.45 * pulse));
    }

    return vec4<f32>(col, 1.0);
}
