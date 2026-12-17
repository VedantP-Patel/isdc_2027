// WGPU Shader Pass 2: Dual-Cam Composite + Offscreen SR Sample + LS1/NIS + Anime4K DoG + Compare Wipe

struct HudUniforms {
    time_sec: f32,
    width: f32,
    height: f32,
    roll_rad: f32,
    pitch_rad: f32,
    reticle_dx_norm: f32,
    reticle_dy_norm: f32,
    rcas_sharpness: f32,
    loupe_roi: vec4<f32>, // [x0, y0, x1, y1]
    pip_rect: vec4<f32>,  // [x0, y0, x1, y1]
    show_loupe: f32,
    alert_level: f32,
    has_cam1: f32,
    has_cam2: f32,
    layout_mode: f32,     // 0=PiP, 1=SplitH, 2=SplitV, 3=Focus70/30, 4=Cam1Only, 5=Cam2Only
    upscaler_mode: f32,   // 0=Linear, 1=RCAS, 2=EASU+RCAS, 3=Anime4K DoG, 4=LS1/NIS
    vision_lut_mode: f32, // 0=TrueColor, 1=CamoEdgeBoost, 2=Ironbow, 3=NightAmp
    frame_gen_alpha: f32, // 0..1 quantized 2x/3x/4x or continuous Panel Sync
    frame_gen_on: f32,    // 1.0 when GPU motion-compensated Frame Gen is active
    super_res_scale: f32, // 1.0, 1.5, 2.0
    compare_wipe: f32,    // > 0.01 renders Left=Raw Linear vs Right=SVGF+TSR+SuperRes+FG
    denoise_level: f32,
    tsr_enabled: f32,
    tsr_reset: f32,
    wb_r_gain: f32,
    wb_b_gain: f32,
};

@group(0) @binding(0) var<uniform> u: HudUniforms;
@group(0) @binding(1) var cam1_tex: texture_2d<f32>;
@group(0) @binding(2) var cam2_tex: texture_2d<f32>;
@group(0) @binding(3) var cam_samp: sampler;
@group(0) @binding(4) var cam1_prev_tex: texture_2d<f32>;
@group(0) @binding(5) var cam1_sr_tex: texture_2d<f32>;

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

fn mars_fallback(uv: vec2<f32>, t: f32) -> vec3<f32> {
    let p = (uv - 0.5) * vec2<f32>(3.2, 1.8) + vec2<f32>(t * 0.03, t * 0.015);
    let n1 = sin(p.x * 12.0 + cos(p.y * 9.0)) * 0.5 + 0.5;
    let n2 = cos(p.x * 31.0 - p.y * 27.0) * 0.5 + 0.5;
    return vec3<f32>(0.28, 0.16, 0.11) + vec3<f32>(0.16, 0.09, 0.05) * (n1 * 0.7 + n2 * 0.3);
}

fn fsr_easu_rcas(tex: texture_2d<f32>, tuv: vec2<f32>, dims: vec2<u32>, sharp: f32) -> vec3<f32> {
    let c = textureSampleLevel(tex, cam_samp, tuv, 0.0).rgb;
    if (u.upscaler_mode < 0.5) {
        return c;
    }
    let texel = 1.0 / vec2<f32>(max(dims, vec2<u32>(1u)));
    let n = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(0.0, -texel.y), 0.0).rgb;
    let s = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(0.0, texel.y), 0.0).rgb;
    let e = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(texel.x, 0.0), 0.0).rgb;
    let w = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(-texel.x, 0.0), 0.0).rgb;

    let luma_w = vec3<f32>(0.299, 0.587, 0.114);
    let local_contrast = abs(dot(n - s, luma_w)) + abs(dot(e - w, luma_w));
    let mn = min(c, min(min(n, s), min(e, w)));
    let mx = max(c, max(max(n, s), max(e, w)));

    if (u.upscaler_mode > 3.5) {
        // LS1 / NVIDIA Image Scaling (NIS) Directional Sharpening
        let nw = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(-texel.x, -texel.y), 0.0).rgb;
        let ne = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(texel.x, -texel.y), 0.0).rgb;
        let sw = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(-texel.x, texel.y), 0.0).rgb;
        let se = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(texel.x, texel.y), 0.0).rgb;
        let gx = dot(e - w, luma_w);
        let gy = dot(s - n, luma_w);
        let dl = dot(se - nw, luma_w);
        let dr = dot(sw - ne, luma_w);
        let edge_mag = length(vec2<f32>(gx, gy)) + 0.5 * length(vec2<f32>(dl, dr));
        let ring = (n + s + e + w) * 0.17 + (nw + ne + sw + se) * 0.08;
        let weight = (0.95 + sharp * 1.65) * smoothstep(0.015, 0.12, edge_mag);
        return clamp(c + (c - ring) * weight, max(vec3<f32>(0.0), mn * 0.94), min(vec3<f32>(1.0), mx * 1.06));
    }

    if (u.upscaler_mode > 2.5) {
        // Anime4K-WGSL: Clamp_Highlights + Multi-Radius Deblur_DoG
        let luma = dot(c, luma_w);
        let hl_clamp = select(1.0, 0.92 / max(luma, 0.001), luma > 0.92);
        let c_clamped = c * mix(1.0, hl_clamp, 0.50);
        let wide = texel * 2.2;
        let nw = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(-wide.x, -wide.y), 0.0).rgb;
        let ne = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(wide.x, -wide.y), 0.0).rgb;
        let sw = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(-wide.x, wide.y), 0.0).rgb;
        let se = textureSampleLevel(tex, cam_samp, tuv + vec2<f32>(wide.x, wide.y), 0.0).rgb;
        let gauss_tight = c_clamped * 0.44 + (n + s + e + w) * 0.14;
        let gauss_wide = c_clamped * 0.18 + (n + s + e + w) * 0.115 + (nw + ne + sw + se) * 0.09;
        let dog = gauss_tight - gauss_wide;
        let gate = smoothstep(0.015, 0.10, local_contrast);
        return clamp(c_clamped + dog * (1.45 + sharp * 1.65) * gate, max(vec3<f32>(0.0), mn * 0.93), min(vec3<f32>(1.0), mx * 1.07));
    }

    var base = c;
    if (u.upscaler_mode > 1.5) {
        let f = fract(tuv * vec2<f32>(max(dims, vec2<u32>(1u))) - 0.5);
        let sub_w = 1.0 - abs(f.x - 0.5) * 0.4 - abs(f.y - 0.5) * 0.4;
        let gx = abs(dot(e - w, luma_w));
        let gy = abs(dot(s - n, luma_w));
        let dir_avg = select(0.5 * (n + s), 0.5 * (e + w), gy > gx);
        let ring = (n + s + e + w) * 0.25;
        base = clamp(c + (c - ring) * (0.42 * sub_w) + (dir_avg - c) * 0.24, vec3<f32>(0.0), vec3<f32>(1.0));
    }

    let edge_gate = smoothstep(0.04, 0.16, local_contrast);
    let high_pass = base * 4.0 - (n + s + e + w);
    let gain = 0.18 + sharp * 0.52;
    return clamp(base + high_pass * (gain * edge_gate), mn, mx);
}

fn sample_bicubic_clean(tex: texture_2d<f32>, tuv: vec2<f32>, dims: vec2<u32>) -> vec3<f32> {
    let tex_size = vec2<f32>(max(dims, vec2<u32>(1u)));
    let pos = tuv * tex_size - 0.5;
    let f = fract(pos);
    let tc = (floor(pos) + 0.5) / tex_size;
    let texel = 1.0 / tex_size;
    let uv_min = vec2<f32>(0.001);
    let uv_max = vec2<f32>(0.999);
    let w0 = f * (-0.5 + f * (1.0 - 0.5 * f));
    let w1 = 1.0 + f * f * (-2.5 + 1.5 * f);
    let w2 = f * (0.5 + f * (2.0 - 1.5 * f));
    let w3 = f * f * (-0.5 + 0.5 * f);
    let w12 = w1 + w2;
    let off12 = w2 / max(w12, vec2<f32>(1e-5));
    let p0 = clamp(tc - texel, uv_min, uv_max);
    let p12 = clamp(tc + off12 * texel, uv_min, uv_max);
    let p3 = clamp(tc + 2.0 * texel, uv_min, uv_max);

    let c_center = textureSampleLevel(tex, cam_samp, clamp(tuv, uv_min, uv_max), 0.0).rgb;
    let n = textureSampleLevel(tex, cam_samp, clamp(tuv + vec2<f32>(0.0, -texel.y), uv_min, uv_max), 0.0).rgb;
    let s = textureSampleLevel(tex, cam_samp, clamp(tuv + vec2<f32>(0.0, texel.y), uv_min, uv_max), 0.0).rgb;
    let e = textureSampleLevel(tex, cam_samp, clamp(tuv + vec2<f32>(texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let w = textureSampleLevel(tex, cam_samp, clamp(tuv + vec2<f32>(-texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let mn = min(c_center, min(min(n, s), min(e, w)));
    let mx = max(c_center, max(max(n, s), max(e, w)));

    let r0 = textureSampleLevel(tex, cam_samp, vec2<f32>(p12.x, p0.y), 0.0).rgb * w12.x * w0.y;
    let r1 = (textureSampleLevel(tex, cam_samp, vec2<f32>(p0.x, p12.y), 0.0).rgb * w0.x
            + textureSampleLevel(tex, cam_samp, vec2<f32>(p12.x, p12.y), 0.0).rgb * w12.x
            + textureSampleLevel(tex, cam_samp, vec2<f32>(p3.x, p12.y), 0.0).rgb * w3.x) * w12.y;
    let r2 = textureSampleLevel(tex, cam_samp, vec2<f32>(p12.x, p3.y), 0.0).rgb * w12.x * w3.y;
    let norm = w12.x * w0.y + (w0.x + w12.x + w3.x) * w12.y + w12.x * w3.y;
    return clamp((r0 + r1 + r2) / max(norm, 1e-4), mn, mx);
}

fn sample_cam1_fg(tuv: vec2<f32>, dims: vec2<u32>, sharp: f32) -> vec3<f32> {
    let curr = fsr_easu_rcas(cam1_tex, tuv, dims, sharp);
    if (u.frame_gen_on < 0.5) {
        return curr;
    }
    let texel = 1.0 / vec2<f32>(max(dims, vec2<u32>(1u)));
    let uv_min = vec2<f32>(0.001);
    let uv_max = vec2<f32>(0.999);
    let p_c = textureSampleLevel(cam1_prev_tex, cam_samp, tuv, 0.0).rgb;
    var best_mv = vec2<f32>(0.0);
    var best_d = length(curr - p_c);

    // Scale 1 (Coarse): ±14 texels for fast drone/camera pans
    let c_step = texel * 14.0;
    let c0 = vec2<f32>(c_step.x, 0.0);
    let dc0 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + c0, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - c0, uv_min, uv_max), 0.0).rgb);
    if (dc0 < best_d) { best_d = dc0; best_mv = c0; }

    let c1 = vec2<f32>(-c_step.x, 0.0);
    let dc1 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + c1, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - c1, uv_min, uv_max), 0.0).rgb);
    if (dc1 < best_d) { best_d = dc1; best_mv = c1; }

    let c2 = vec2<f32>(0.0, c_step.y);
    let dc2 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + c2, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - c2, uv_min, uv_max), 0.0).rgb);
    if (dc2 < best_d) { best_d = dc2; best_mv = c2; }

    let c3 = vec2<f32>(0.0, -c_step.y);
    let dc3 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + c3, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - c3, uv_min, uv_max), 0.0).rgb);
    if (dc3 < best_d) { best_d = dc3; best_mv = c3; }

    // Scale 2 (Fine): ±3 texels around coarse flow
    let f_step = texel * 3.0;
    let f0 = best_mv + vec2<f32>(f_step.x, 0.0);
    let df0 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + f0, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - f0, uv_min, uv_max), 0.0).rgb);
    if (df0 < best_d) { best_d = df0; best_mv = f0; }

    let f1 = best_mv + vec2<f32>(-f_step.x, 0.0);
    let df1 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + f1, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - f1, uv_min, uv_max), 0.0).rgb);
    if (df1 < best_d) { best_d = df1; best_mv = f1; }

    let f2 = best_mv + vec2<f32>(0.0, f_step.y);
    let df2 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + f2, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - f2, uv_min, uv_max), 0.0).rgb);
    if (df2 < best_d) { best_d = df2; best_mv = f2; }

    let f3 = best_mv + vec2<f32>(0.0, -f_step.y);
    let df3 = length(textureSampleLevel(cam1_tex, cam_samp, clamp(tuv + f3, uv_min, uv_max), 0.0).rgb
                   - textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - f3, uv_min, uv_max), 0.0).rgb);
    if (df3 < best_d) { best_d = df3; best_mv = f3; }

    // Relaxed occlusion mask: tolerates indoor webcam compression jitter without ghosting
    let occ = exp(-max(best_d - 0.035, 0.0) * 3.5);
    let a = clamp(u.frame_gen_alpha, 0.0, 1.0);
    let prev_w = textureSampleLevel(cam1_prev_tex, cam_samp, clamp(tuv - best_mv * a, uv_min, uv_max), 0.0).rgb;
    let curr_w = fsr_easu_rcas(cam1_tex, clamp(tuv + best_mv * (1.0 - a), uv_min, uv_max), dims, sharp);
    let interp = mix(prev_w, curr_w, a);
    return mix(curr, interp, occ);
}

fn contain_sample(tex: texture_2d<f32>, uv: vec2<f32>, box_aspect: f32, sharp: f32, fast_pip: bool, is_cam1: bool, screen_x: f32) -> vec3<f32> {
    let dims = textureDimensions(tex);
    let tex_aspect = f32(max(dims.x, 1u)) / f32(max(dims.y, 1u));
    var out_uv = uv;
    if (box_aspect > tex_aspect) {
        out_uv.x = (uv.x - 0.5) * (box_aspect / tex_aspect) + 0.5;
    } else {
        out_uv.y = (uv.y - 0.5) * (tex_aspect / box_aspect) + 0.5;
    }
    if (out_uv.x < 0.0 || out_uv.x > 1.0 || out_uv.y < 0.0 || out_uv.y > 1.0) {
        return vec3<f32>(0.03, 0.04, 0.06);
    }
    let tuv = clamp(out_uv, vec2<f32>(0.001), vec2<f32>(0.999));
    if (is_cam1) {
        if (u.compare_wipe > 0.01 && screen_x < u.compare_wipe) {
            return textureSampleLevel(cam1_tex, cam_samp, tuv, 0.0).rgb;
        }
        return textureSampleLevel(cam1_sr_tex, cam_samp, tuv, 0.0).rgb;
    }
    if (fast_pip) {
        return textureSampleLevel(tex, cam_samp, tuv, 0.0).rgb;
    }
    return fsr_easu_rcas(tex, tuv, dims, sharp);
}

fn sample_cam1(uv: vec2<f32>, box_aspect: f32, sharp: f32, screen_x: f32) -> vec3<f32> {
    if (u.has_cam1 < 0.5) {
        return mars_fallback(uv, u.time_sec);
    }
    return contain_sample(cam1_tex, uv, box_aspect, sharp, false, true, screen_x);
}

fn sample_cam2(uv: vec2<f32>, box_aspect: f32, sharp: f32, fast_pip: bool) -> vec3<f32> {
    if (u.has_cam2 < 0.5) {
        return vec3<f32>(0.06, 0.08, 0.11);
    }
    return contain_sample(cam2_tex, uv, box_aspect, sharp, fast_pip, false, 1.0);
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

    // Early-out 1: 4x Auto-Zoom Target Loupe (Concept 3 Pilot Studio Top-Right Card)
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
                let roi_uv = clamp(mix(u.loupe_roi.xy, u.loupe_roi.zw, local_uv), vec2<f32>(0.001), vec2<f32>(0.999));
                // Clean Single-Pass 16-Tap Catmull-Rom Bicubic directly on cam1_sr_tex (zero double-sharpen confetti!)
                let sr_dims = textureDimensions(cam1_sr_tex);
                col = sample_bicubic_clean(cam1_sr_tex, roi_uv, sr_dims);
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
                col = sample_cam2(local_uv, pip_aspect, u.rcas_sharpness, false);
            }
        }
    }

    // Main background pass (only runs when not occluded by PiP or Loupe!)
    if (!in_overlay) {
        if (m == 1) {
            if (uv.x < 0.499) {
                col = sample_cam1(vec2<f32>(uv.x * 2.0, uv.y), aspect * 0.5, u.rcas_sharpness, uv.x);
            } else if (uv.x > 0.501) {
                col = sample_cam2(vec2<f32>((uv.x - 0.5) * 2.0, uv.y), aspect * 0.5, u.rcas_sharpness, false);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 2) {
            if (uv.y < 0.498) {
                col = sample_cam1(vec2<f32>(uv.x, uv.y * 2.0), aspect * 2.0, u.rcas_sharpness, uv.x);
            } else if (uv.y > 0.502) {
                col = sample_cam2(vec2<f32>(uv.x, (uv.y - 0.5) * 2.0), aspect * 2.0, u.rcas_sharpness, false);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 3) {
            if (uv.x < 0.699) {
                col = sample_cam1(vec2<f32>(uv.x / 0.7, uv.y), aspect * 0.7, u.rcas_sharpness, uv.x);
            } else if (uv.x > 0.701) {
                col = sample_cam2(vec2<f32>((uv.x - 0.7) / 0.3, uv.y), aspect * 0.3, u.rcas_sharpness, false);
            } else {
                col = vec3<f32>(0.22, 0.74, 0.97);
            }
        } else if (m == 5) {
            col = sample_cam2(uv, aspect, u.rcas_sharpness, false);
        } else {
            col = sample_cam1(uv, aspect, u.rcas_sharpness, uv.x);
        }

        if (u.compare_wipe > 0.01 && abs(uv.x - u.compare_wipe) < 0.0018) {
            col = vec3<f32>(0.85, 0.98, 0.30);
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

        // Modern Fighter-Jet / Game-Grade Vector HUD centered on Cam 1's pane
        let hud_cx = select(select(select(0.50, 0.35, m == 3), 0.50, m == 2), 0.25, m == 1);
        let hud_cy = select(0.50, 0.25, m == 2);
        let p = vec2<f32>((uv.x - hud_cx) * aspect, uv.y - hud_cy);
        if (abs(p.x) < 0.26 && abs(p.y) < 0.22) {
            let c_r = cos(u.roll_rad);
            let s_r = sin(u.roll_rad);
            let pitch_off = clamp(u.pitch_rad * 0.16, -0.14, 0.14);
            let rp = vec2<f32>(p.x * c_r - p.y * s_r, p.x * s_r + p.y * c_r) + vec2<f32>(0.0, pitch_off);
            let ladder_window = smoothstep(0.20, 0.13, abs(p.y));

            // Horizon line + classic downward staple ticks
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
            // Upper & lower pitch rungs with subtle inward ticks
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

            // Precision Micro-Boresight Crosshair (open center + 1px hairline ticks + micro dot)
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

            // Sleek #D9F94D Segmented Flight-Path / Drop Reticle (replaces bulky orange circle)
            let dc = p - vec2<f32>(u.reticle_dx_norm * aspect, u.reticle_dy_norm);
            let r_dist = length(dc);
            let d_ring = abs(r_dist - 0.026);
            // Cut clean cardinal gaps so it forms 4 sleek curved corner arcs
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
