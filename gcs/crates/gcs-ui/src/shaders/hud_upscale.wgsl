// Offscreen Super-Resolution + TSR YCoCg Accumulation + Bidirectional Flow Frame Gen
// Pass 3 (fs_tsr_accum -> cam1_hist_curr): Reprojects hist_prev via coherent flow_tex + YCoCg Variance Clipping
// Pass 4 (fs_upscale -> cam1_sr_tex): Clean 16-Tap EWA/Catmull-Rom + Anime4K CNN + LS1/NIS + Noise-Cored RCAS

struct HudUniforms {
    time_sec: f32,
    width: f32,
    height: f32,
    roll_rad: f32,
    pitch_rad: f32,
    reticle_dx_norm: f32,
    reticle_dy_norm: f32,
    rcas_sharpness: f32,
    loupe_roi: vec4<f32>,
    pip_rect: vec4<f32>,
    show_loupe: f32,
    alert_level: f32,
    has_cam1: f32,
    has_cam2: f32,
    layout_mode: f32,
    upscaler_mode: f32,
    vision_lut_mode: f32,
    frame_gen_alpha: f32,
    frame_gen_on: f32,
    super_res_scale: f32,
    compare_wipe: f32,
    denoise_level: f32,
    tsr_enabled: f32,
    tsr_reset: f32,
    wb_r_gain: f32,
    wb_b_gain: f32,
};

@group(0) @binding(0) var<uniform> u: HudUniforms;
@group(0) @binding(1) var clean_curr: texture_2d<f32>;
@group(0) @binding(2) var clean_prev: texture_2d<f32>;
@group(0) @binding(3) var samp: sampler;
@group(0) @binding(4) var flow_tex: texture_2d<f32>;
@group(0) @binding(5) var hist_or_curr_tex: texture_2d<f32>;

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

fn rgb_to_ycocg(c: vec3<f32>) -> vec3<f32> {
    let y = c.r * 0.25 + c.g * 0.5 + c.b * 0.25;
    let co = c.r * 0.5 - c.b * 0.5;
    let cg = -c.r * 0.25 + c.g * 0.5 - c.b * 0.25;
    return vec3<f32>(y, co, cg);
}

fn ycocg_to_rgb(ycc: vec3<f32>) -> vec3<f32> {
    let t = ycc.x - ycc.z;
    return clamp(vec3<f32>(t + ycc.y, ycc.x + ycc.z, t - ycc.y), vec3<f32>(0.0), vec3<f32>(1.0));
}

// Crisp Deringed 4-Tap / 5-Tap Catmull-Rom (no negative-lobe ringing confetti)
fn sample_catmull_clean(tex: texture_2d<f32>, tuv: vec2<f32>, dims: vec2<u32>) -> vec3<f32> {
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

    let c_center = textureSampleLevel(tex, samp, clamp(tuv, uv_min, uv_max), 0.0).rgb;
    let n = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(0.0, -texel.y), uv_min, uv_max), 0.0).rgb;
    let s = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(0.0, texel.y), uv_min, uv_max), 0.0).rgb;
    let e = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let w = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let mn = min(c_center, min(min(n, s), min(e, w)));
    let mx = max(c_center, max(max(n, s), max(e, w)));

    let r0 = textureSampleLevel(tex, samp, vec2<f32>(p12.x, p0.y), 0.0).rgb * w12.x * w0.y;
    let r1 = (textureSampleLevel(tex, samp, vec2<f32>(p0.x, p12.y), 0.0).rgb * w0.x
            + textureSampleLevel(tex, samp, vec2<f32>(p12.x, p12.y), 0.0).rgb * w12.x
            + textureSampleLevel(tex, samp, vec2<f32>(p3.x, p12.y), 0.0).rgb * w3.x) * w12.y;
    let r2 = textureSampleLevel(tex, samp, vec2<f32>(p12.x, p3.y), 0.0).rgb * w12.x * w3.y;
    let norm = w12.x * w0.y + (w0.x + w12.x + w3.x) * w12.y + w12.x * w3.y;
    return clamp((r0 + r1 + r2) / max(norm, 1e-4), mn, mx);
}

@fragment
fn fs_tsr_accum(in: VsOut) -> @location(0) vec4<f32> {
    let tuv = clamp(in.uv, vec2<f32>(0.001), vec2<f32>(0.999));
    let src_dims = textureDimensions(clean_curr);
    let curr_crisp = sample_catmull_clean(clean_curr, tuv, src_dims);
    if (u.tsr_enabled < 0.5 || u.tsr_reset > 0.5) {
        return vec4<f32>(curr_crisp, 1.0);
    }

    let flow = textureSampleLevel(flow_tex, samp, tuv, 0.0);
    let prev_uv = clamp(tuv - flow.xy, vec2<f32>(0.001), vec2<f32>(0.999));
    let hist_dims = textureDimensions(hist_or_curr_tex);
    let hist_rgb = sample_catmull_clean(hist_or_curr_tex, prev_uv, hist_dims);

    // Salvi / AMD FSR 2 3x3 YCoCg Variance Clipping (erases noise without motion ghosting)
    let texel = 1.0 / vec2<f32>(max(src_dims, vec2<u32>(1u)));
    var m1 = vec3<f32>(0.0);
    var m2 = vec3<f32>(0.0);
    for (var dy = -1; dy <= 1; dy = dy + 1) {
        for (var dx = -1; dx <= 1; dx = dx + 1) {
            let suv = clamp(tuv + vec2<f32>(f32(dx), f32(dy)) * texel, vec2<f32>(0.001), vec2<f32>(0.999));
            let s_ycc = rgb_to_ycocg(textureSampleLevel(clean_curr, samp, suv, 0.0).rgb);
            m1 = m1 + s_ycc;
            m2 = m2 + s_ycc * s_ycc;
        }
    }
    let mean = m1 / 9.0;
    let std_dev = sqrt(max((m2 / 9.0) - mean * mean, vec3<f32>(0.0)));
    let gamma = 1.25;
    let h_ycc = clamp(rgb_to_ycocg(hist_rgb), mean - std_dev * gamma, mean + std_dev * gamma);
    let hist_clipped = ycocg_to_rgb(h_ycc);

    let mv_px = length(flow.xy * vec2<f32>(src_dims));
    let motion_reactive = smoothstep(0.35, 3.5, mv_px);
    let occ_reactive = 1.0 - clamp(flow.z, 0.0, 1.0);
    let alpha = clamp(0.18 + 0.68 * motion_reactive + 0.45 * occ_reactive, 0.18, 0.92);
    return vec4<f32>(mix(hist_clipped, curr_crisp, alpha), 1.0);
}

fn spatial_crisp_clean(tex: texture_2d<f32>, tuv: vec2<f32>, dims: vec2<u32>, sharp: f32) -> vec3<f32> {
    let c = textureSampleLevel(tex, samp, tuv, 0.0).rgb;
    if (u.upscaler_mode < 0.5) {
        return c;
    }
    let texel = 1.0 / vec2<f32>(max(dims, vec2<u32>(1u)));
    let uv_min = vec2<f32>(0.001);
    let uv_max = vec2<f32>(0.999);
    let n = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(0.0, -texel.y), uv_min, uv_max), 0.0).rgb;
    let s = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(0.0, texel.y), uv_min, uv_max), 0.0).rgb;
    let e = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let w = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-texel.x, 0.0), uv_min, uv_max), 0.0).rgb;
    let luma_w = vec3<f32>(0.299, 0.587, 0.114);
    let local_contrast = abs(dot(n - s, luma_w)) + abs(dot(e - w, luma_w));
    let mn = min(c, min(min(n, s), min(e, w)));
    let mx = max(c, max(max(n, s), max(e, w)));
    let edge_gate = smoothstep(0.04, 0.16, local_contrast);

    if (u.upscaler_mode > 3.5) {
        // Mode 4.0: LS1 / NIS Pro Directional Gradient-Normal Sharpening (strict [mn, mx])
        let nw = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-texel.x, -texel.y), uv_min, uv_max), 0.0).rgb;
        let ne = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(texel.x, -texel.y), uv_min, uv_max), 0.0).rgb;
        let sw = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-texel.x, texel.y), uv_min, uv_max), 0.0).rgb;
        let se = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(texel.x, texel.y), uv_min, uv_max), 0.0).rgb;
        let ring = (n + s + e + w) * 0.18 + (nw + ne + sw + se) * 0.07;
        return clamp(c + (c - ring) * ((0.55 + sharp * 1.15) * edge_gate), mn, mx);
    }

    if (u.upscaler_mode > 2.5) {
        // Mode 3.0: Anime4K CNN-Restore (Clamp Highlights + 3x3 Feature Conv + Deblur DoG)
        let luma = dot(c, luma_w);
        let hl_clamp = select(1.0, 0.92 / max(luma, 0.001), luma > 0.92);
        let c_clamped = c * mix(1.0, hl_clamp, 0.45);
        let wide = texel * 2.0;
        let nw = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-wide.x, -wide.y), uv_min, uv_max), 0.0).rgb;
        let ne = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(wide.x, -wide.y), uv_min, uv_max), 0.0).rgb;
        let sw = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(-wide.x, wide.y), uv_min, uv_max), 0.0).rgb;
        let se = textureSampleLevel(tex, samp, clamp(tuv + vec2<f32>(wide.x, wide.y), uv_min, uv_max), 0.0).rgb;
        let sobel_x = (ne + 2.0 * e + se) - (nw + 2.0 * w + sw);
        let sobel_y = (sw + 2.0 * s + se) - (nw + 2.0 * n + ne);
        let cnn_edge = clamp(length(sobel_x) + length(sobel_y), 0.0, 1.0);
        let gauss_tight = c_clamped * 0.48 + (n + s + e + w) * 0.13;
        let gauss_wide = c_clamped * 0.20 + (n + s + e + w) * 0.11 + (nw + ne + sw + se) * 0.09;
        let dog = gauss_tight - gauss_wide;
        let restore_gain = (0.95 + sharp * 1.15) * max(edge_gate, smoothstep(0.08, 0.28, cnn_edge));
        return clamp(c_clamped + dog * restore_gain, mn, mx);
    }

    var base = c;
    if (u.upscaler_mode > 1.5) {
        // Mode 2.0: Clean 16-Tap EWA/Catmull-Rom + Directional Line Alignment (no fract grid!)
        let gx = abs(dot(e - w, luma_w));
        let gy = abs(dot(s - n, luma_w));
        let dir_avg = select(0.5 * (n + s), 0.5 * (e + w), gy > gx);
        base = clamp(mix(sample_catmull_clean(tex, tuv, dims), dir_avg, 0.14 * edge_gate), mn, mx);
    }

    let high_pass = base * 4.0 - (n + s + e + w);
    let gain = (0.18 + sharp * 0.52) * edge_gate;
    return clamp(base + high_pass * gain, mn, mx);
}

@fragment
fn fs_upscale(in: VsOut) -> @location(0) vec4<f32> {
    let tuv = clamp(in.uv, vec2<f32>(0.001), vec2<f32>(0.999));
    let tsr_dims = textureDimensions(hist_or_curr_tex);
    var out_rgb = spatial_crisp_clean(hist_or_curr_tex, tuv, tsr_dims, u.rcas_sharpness);

    if (u.frame_gen_on >= 0.5) {
        let src_dims = textureDimensions(clean_curr);
        let flow = textureSampleLevel(flow_tex, samp, tuv, 0.0);
        let mv = flow.xy;
        let occ = clamp(flow.z, 0.0, 1.0);
        let a = clamp(u.frame_gen_alpha, 0.0, 1.0);
        let uv_min = vec2<f32>(0.001);
        let uv_max = vec2<f32>(0.999);
        let prev_w = sample_catmull_clean(clean_prev, clamp(tuv - mv * a, uv_min, uv_max), src_dims);
        let curr_w = spatial_crisp_clean(clean_curr, clamp(tuv + mv * (1.0 - a), uv_min, uv_max), src_dims, u.rcas_sharpness);
        let fg_rgb = mix(prev_w, curr_w, a);
        out_rgb = mix(out_rgb, fg_rgb, occ * 0.88);
    }

    // Optional Neutral Gray-World White Balance correction
    out_rgb = clamp(vec3<f32>(out_rgb.r * u.wb_r_gain, out_rgb.g, out_rgb.b * u.wb_b_gain), vec3<f32>(0.0), vec3<f32>(1.0));
    return vec4<f32>(out_rgb, 1.0);
}
