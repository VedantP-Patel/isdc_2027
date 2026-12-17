// WGPU Compute Shader:
// 1) cs_svgf_step1 / cs_svgf_step2: Joint YCoCg À-Trous Wavelet Denoise + 8x8 MJPEG Deblock
// 2) cs_flow_estimate: 1/4-Res 5-Tap Patch-SAD + Gradient Coarse-to-Fine Flow w/ Parabolic Sub-Pixel Fit
// 3) cs_flow_smooth: Edge-Aware 3x3 Bilateral Flow Regularizer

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
@group(0) @binding(1) var src_a: texture_2d<f32>;
@group(0) @binding(2) var src_b: texture_2d<f32>;
@group(0) @binding(3) var samp: sampler;
@group(0) @binding(4) var dst_tex: texture_storage_2d<rgba16float, write>;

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

fn svgf_atrous_pass(gid: vec3<u32>, step_i: i32) {
    let dims = textureDimensions(src_a);
    if (gid.x >= dims.x || gid.y >= dims.y) {
        return;
    }
    let ipos = vec2<i32>(gid.xy);
    let max_i = vec2<i32>(dims) - vec2<i32>(1, 1);
    let c_rgb = textureLoad(src_a, ipos, 0).rgb;
    if (u.denoise_level < 0.5) {
        textureStore(dst_tex, ipos, vec4<f32>(c_rgb, 1.0));
        return;
    }

    let c_ycc = rgb_to_ycocg(c_rgb);
    let is_strong = u.denoise_level > 1.5;
    let is_seam = step_i > 1 && ((ipos.x & 7) == 0 || (ipos.x & 7) == 7 || (ipos.y & 7) == 0 || (ipos.y & 7) == 7);
    let seam_mul = select(1.0, 1.45, is_seam);
    let sig_y = select(0.036, 0.062, is_strong) * seam_mul;
    let sig_c = select(0.095, 0.160, is_strong) * seam_mul;
    let inv_sig_y2 = 1.0 / max(sig_y * sig_y * 2.0, 1e-6);
    let inv_sig_c2 = 1.0 / max(sig_c * sig_c * 2.0, 1e-6);

    var sum_y = 0.0;
    var w_sum_y = 0.0;
    var sum_c = vec2<f32>(0.0);
    var w_sum_c = 0.0;

    for (var dy = -1; dy <= 1; dy = dy + 1) {
        for (var dx = -1; dx <= 1; dx = dx + 1) {
            let sp = clamp(ipos + vec2<i32>(dx * step_i, dy * step_i), vec2<i32>(0, 0), max_i);
            let s_ycc = rgb_to_ycocg(textureLoad(src_a, sp, 0).rgb);
            let dist2 = f32(dx * dx + dy * dy);
            let k_w = select(select(1.0, 0.65, dist2 == 1.0), 0.35, dist2 > 1.5);
            let dy_val = s_ycc.x - c_ycc.x;
            let dc_val = s_ycc.yz - c_ycc.yz;
            let wy = k_w * exp(-(dy_val * dy_val) * inv_sig_y2);
            let wc = k_w * exp(-(dot(dc_val, dc_val) + dy_val * dy_val * 0.35) * inv_sig_c2);
            sum_y = sum_y + s_ycc.x * wy;
            w_sum_y = w_sum_y + wy;
            sum_c = sum_c + s_ycc.yz * wc;
            w_sum_c = w_sum_c + wc;
        }
    }
    let out_ycc = vec3<f32>(sum_y / max(w_sum_y, 1e-5), sum_c / max(w_sum_c, 1e-5));
    textureStore(dst_tex, ipos, vec4<f32>(ycocg_to_rgb(out_ycc), 1.0));
}

@compute @workgroup_size(8, 8, 1)
fn cs_svgf_step1(@builtin(global_invocation_id) gid: vec3<u32>) {
    svgf_atrous_pass(gid, 1);
}

@compute @workgroup_size(8, 8, 1)
fn cs_svgf_step2(@builtin(global_invocation_id) gid: vec3<u32>) {
    svgf_atrous_pass(gid, 2);
}

fn patch_sad(uv: vec2<f32>, mv: vec2<f32>, texel: vec2<f32>) -> f32 {
    let umin = vec2<f32>(0.002);
    let umax = vec2<f32>(0.998);
    let p_step = texel * 1.6;
    let c_uv = clamp(uv + mv * 0.5, umin, umax);
    let p_uv = clamp(uv - mv * 0.5, umin, umax);

    var sad = 0.0;
    let c0 = rgb_to_ycocg(textureSampleLevel(src_a, samp, c_uv, 0.0).rgb);
    let p0 = rgb_to_ycocg(textureSampleLevel(src_b, samp, p_uv, 0.0).rgb);
    sad = sad + abs(c0.x - p0.x) * 2.0 + length(c0.yz - p0.yz);

    let o1 = vec2<f32>(p_step.x, 0.0);
    let c1 = rgb_to_ycocg(textureSampleLevel(src_a, samp, clamp(c_uv + o1, umin, umax), 0.0).rgb);
    let p1 = rgb_to_ycocg(textureSampleLevel(src_b, samp, clamp(p_uv + o1, umin, umax), 0.0).rgb);
    sad = sad + abs(c1.x - p1.x) * 1.5 + length(c1.yz - p1.yz) * 0.7;

    let o2 = vec2<f32>(-p_step.x, 0.0);
    let c2 = rgb_to_ycocg(textureSampleLevel(src_a, samp, clamp(c_uv + o2, umin, umax), 0.0).rgb);
    let p2 = rgb_to_ycocg(textureSampleLevel(src_b, samp, clamp(p_uv + o2, umin, umax), 0.0).rgb);
    sad = sad + abs(c2.x - p2.x) * 1.5 + length(c2.yz - p2.yz) * 0.7;

    let o3 = vec2<f32>(0.0, p_step.y);
    let c3 = rgb_to_ycocg(textureSampleLevel(src_a, samp, clamp(c_uv + o3, umin, umax), 0.0).rgb);
    let p3 = rgb_to_ycocg(textureSampleLevel(src_b, samp, clamp(p_uv + o3, umin, umax), 0.0).rgb);
    sad = sad + abs(c3.x - p3.x) * 1.5 + length(c3.yz - p3.yz) * 0.7;

    let o4 = vec2<f32>(0.0, -p_step.y);
    let c4 = rgb_to_ycocg(textureSampleLevel(src_a, samp, clamp(c_uv + o4, umin, umax), 0.0).rgb);
    let p4 = rgb_to_ycocg(textureSampleLevel(src_b, samp, clamp(p_uv + o4, umin, umax), 0.0).rgb);
    sad = sad + abs(c4.x - p4.x) * 1.5 + length(c4.yz - p4.yz) * 0.7;

    // Census-like local gradient consistency check (lighting-flicker invariant)
    let cgx = (c1.x - c2.x);
    let pgx = (p1.x - p2.x);
    let cgy = (c3.x - c4.x);
    let pgy = (p3.x - p4.x);
    let grad_pen = (abs(cgx - pgx) + abs(cgy - pgy)) * 1.25;
    return (sad / 9.2) + grad_pen;
}

@compute @workgroup_size(8, 8, 1)
fn cs_flow_estimate(@builtin(global_invocation_id) gid: vec3<u32>) {
    let f_dims = textureDimensions(dst_tex);
    if (gid.x >= f_dims.x || gid.y >= f_dims.y) {
        return;
    }
    let src_dims = textureDimensions(src_a);
    let texel = 1.0 / vec2<f32>(max(src_dims, vec2<u32>(1u)));
    let uv = (vec2<f32>(gid.xy) + 0.5) / vec2<f32>(f_dims);

    var best_mv = vec2<f32>(0.0);
    var best_e = patch_sad(uv, vec2<f32>(0.0), texel);
    let zero_e = best_e;

    // Coarse 8-direction (±14 texels cardinal, ±10 diagonal)
    let cs = texel * 14.0;
    let cd = texel * 10.0;
    let e0 = patch_sad(uv, vec2<f32>(cs.x, 0.0), texel);
    if (e0 < best_e) { best_e = e0; best_mv = vec2<f32>(cs.x, 0.0); }
    let e1 = patch_sad(uv, vec2<f32>(-cs.x, 0.0), texel);
    if (e1 < best_e) { best_e = e1; best_mv = vec2<f32>(-cs.x, 0.0); }
    let e2 = patch_sad(uv, vec2<f32>(0.0, cs.y), texel);
    if (e2 < best_e) { best_e = e2; best_mv = vec2<f32>(0.0, cs.y); }
    let e3 = patch_sad(uv, vec2<f32>(0.0, -cs.y), texel);
    if (e3 < best_e) { best_e = e3; best_mv = vec2<f32>(0.0, -cs.y); }
    let e4 = patch_sad(uv, vec2<f32>(cd.x, cd.y), texel);
    if (e4 < best_e) { best_e = e4; best_mv = vec2<f32>(cd.x, cd.y); }
    let e5 = patch_sad(uv, vec2<f32>(-cd.x, cd.y), texel);
    if (e5 < best_e) { best_e = e5; best_mv = vec2<f32>(-cd.x, cd.y); }
    let e6 = patch_sad(uv, vec2<f32>(cd.x, -cd.y), texel);
    if (e6 < best_e) { best_e = e6; best_mv = vec2<f32>(cd.x, -cd.y); }
    let e7 = patch_sad(uv, vec2<f32>(-cd.x, -cd.y), texel);
    if (e7 < best_e) { best_e = e7; best_mv = vec2<f32>(-cd.x, -cd.y); }

    // Medium refinement (±5 texels)
    let ms = texel * 5.0;
    let m0 = best_mv + vec2<f32>(ms.x, 0.0);
    let em0 = patch_sad(uv, m0, texel);
    if (em0 < best_e) { best_e = em0; best_mv = m0; }
    let m1 = best_mv + vec2<f32>(-ms.x, 0.0);
    let em1 = patch_sad(uv, m1, texel);
    if (em1 < best_e) { best_e = em1; best_mv = m1; }
    let m2 = best_mv + vec2<f32>(0.0, ms.y);
    let em2 = patch_sad(uv, m2, texel);
    if (em2 < best_e) { best_e = em2; best_mv = m2; }
    let m3 = best_mv + vec2<f32>(0.0, -ms.y);
    let em3 = patch_sad(uv, m3, texel);
    if (em3 < best_e) { best_e = em3; best_mv = m3; }

    // Fine refinement + Sub-Pixel Parabolic Fit (±2 texels)
    let fs = texel * 2.0;
    let el = patch_sad(uv, best_mv - vec2<f32>(fs.x, 0.0), texel);
    let er = patch_sad(uv, best_mv + vec2<f32>(fs.x, 0.0), texel);
    let eu = patch_sad(uv, best_mv - vec2<f32>(0.0, fs.y), texel);
    let ed = patch_sad(uv, best_mv + vec2<f32>(0.0, fs.y), texel);
    let denom_x = 2.0 * (el + er - 2.0 * best_e);
    let denom_y = 2.0 * (eu + ed - 2.0 * best_e);
    let sub_x = select(0.0, clamp((el - er) / denom_x, -0.5, 0.5), denom_x > 1e-4 && el >= best_e && er >= best_e);
    let sub_y = select(0.0, clamp((eu - ed) / denom_y, -0.5, 0.5), denom_y > 1e-4 && eu >= best_e && ed >= best_e);
    best_mv = best_mv + vec2<f32>(sub_x * fs.x, sub_y * fs.y);

    // Slight zero-motion tie-breaker on static scenes so sensor flicker doesn't drift stationary walls
    if (zero_e - best_e < 0.012) {
        best_mv = vec2<f32>(0.0);
        best_e = zero_e;
    }

    let conf = exp(-max(best_e - 0.025, 0.0) * 4.5);
    textureStore(dst_tex, vec2<i32>(gid.xy), vec4<f32>(best_mv.x, best_mv.y, conf, zero_e));
}

@compute @workgroup_size(8, 8, 1)
fn cs_flow_smooth(@builtin(global_invocation_id) gid: vec3<u32>) {
    let f_dims = textureDimensions(dst_tex);
    if (gid.x >= f_dims.x || gid.y >= f_dims.y) {
        return;
    }
    let ipos = vec2<i32>(gid.xy);
    let max_i = vec2<i32>(f_dims) - vec2<i32>(1, 1);
    let uv = (vec2<f32>(gid.xy) + 0.5) / vec2<f32>(f_dims);
    let c_flow = textureLoad(src_a, ipos, 0);
    let c_luma = dot(textureSampleLevel(src_b, samp, uv, 0.0).rgb, vec3<f32>(0.299, 0.587, 0.114));

    var sum_v = vec2<f32>(0.0);
    var sum_c = 0.0;
    var sum_e = 0.0;
    var w_tot = 0.0;
    for (var dy = -1; dy <= 1; dy = dy + 1) {
        for (var dx = -1; dx <= 1; dx = dx + 1) {
            let sp = clamp(ipos + vec2<i32>(dx, dy), vec2<i32>(0, 0), max_i);
            let sf = textureLoad(src_a, sp, 0);
            let suv = clamp((vec2<f32>(sp) + 0.5) / vec2<f32>(f_dims), vec2<f32>(0.002), vec2<f32>(0.998));
            let s_luma = dot(textureSampleLevel(src_b, samp, suv, 0.0).rgb, vec3<f32>(0.299, 0.587, 0.114));
            let w_luma = exp(-abs(c_luma - s_luma) * 16.0);
            let w = (0.35 + sf.z) * w_luma;
            sum_v = sum_v + sf.xy * w;
            sum_c = sum_c + sf.z * w;
            sum_e = sum_e + sf.w * w;
            w_tot = w_tot + w;
        }
    }
    let inv_w = 1.0 / max(w_tot, 1e-5);
    textureStore(dst_tex, ipos, vec4<f32>(sum_v * inv_w, sum_c * inv_w, sum_e * inv_w));
}
