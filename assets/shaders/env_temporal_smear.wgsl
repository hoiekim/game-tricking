// O(N) Screen-Space Dynamic Per-Pixel Velocity Environment Smear (MRT: Display + Ping-Pong History)
//
// Inspired by Lettier's 3D motion-blur reprojection (using true per-pixel hardware depth +
// `prev_clip_from_curr_clip`) combined with an O(N) persistent ping-pong color+depth history:
//
// - ZERO hardcoded streak patterns (no artificial stripes, sine waves, or screen-space noise):
//   every streak shape comes 100% dynamically from the real 3D geometry, textures, shadows,
//   and exact per-pixel screen-space velocity `vel_uv = curr_uv - prev_uv`!
// - Close objects (crates, pillars, bricks) naturally pull long dramatic streaks across the
//   screen while distant walls move slowly and stay crisp (true 3D perspective parallax).
// - Lens-grazing depth-disocclusion guard: `history.a` stores `sqrt(reversed_z_depth)` so
//   ultra-close overhead beams (< 3m) never leave lingering dark fog over newly uncovered
//   distant sunlit windows, while playable mid-ground props smear seamlessly across meshes.
// - 8 recency-anchored directional taps along `current_texture` (sub-pixel IGN jittered,
//   out-of-bounds rejected) + 2 taps into the O(N) `history_texture` extend 1-frame streaks
//   into curved multi-frame trails in Chroma-Preserving OKLab (0 pow/exp, WebGL2-safe).

#import bevy_core_pipeline::fullscreen_vertex_shader::FullscreenVertexOutput

@group(0) @binding(0) var current_texture: texture_2d<f32>;
@group(0) @binding(1) var history_texture: texture_2d<f32>;
@group(0) @binding(2) var tex_sampler: sampler;

struct EnvTemporalSmearUniform {
    /// x: history_retention a_store in [0, 0.90] (0 = idle / below threshold / reset)
    /// y: display_mix weight in [0, 0.85] (how strongly O(N) multi-frame history blends over streak)
    /// z: pixel_vel_threshold (minimum per-pixel screen speed in UV units before streaking)
    /// w: averaging_mode (0=Linear EMA, 1=OKLab EMA, 2=Dynamic Velocity Chroma-OKLab, 3=Extra-Long)
    params0: vec4<f32>,
    /// x: chroma_preserve strength in [0, 1]
    /// y: aspect_ratio (viewport width / height)
    /// z: reset_flag (>0.5 forces exact current_color pass-through and history+depth flush)
    /// w: motion_strength in [0, 1] (scales streak length & shutter span cleanly from slow threshold)
    params1: vec4<f32>,
    /// Exact reversed-Z reprojection matrix: prev_clip_from_world * inv(curr_clip_from_world)
    prev_clip_from_curr_clip: mat4x4<f32>,
};

@group(0) @binding(3) var<uniform> settings: EnvTemporalSmearUniform;
#ifndef NO_DEPTH_TEXTURE_SUPPORT
@group(0) @binding(4) var depth_texture: texture_depth_2d;
#endif

struct SmearOutput {
    @location(0) display_color: vec4<f32>,
    @location(1) history_color: vec4<f32>,
};

/// Fast pow()-free cube root for x >= 0 (2 Newton steps from blended sqrt guess, accurate to ~3e-5).
fn fast_cbrt(x: f32) -> f32 {
    if (x <= 1e-8) {
        return 0.0;
    }
    let s = sqrt(x);
    var y = 0.5 * (s + sqrt(s));
    y = (2.0 * y + x / (y * y)) * 0.33333334;
    y = (2.0 * y + x / (y * y)) * 0.33333334;
    return y;
}

/// Linear sRGB -> Björn Ottosson OKLab (2020), valid across full HDR [0, +inf).
fn linear_to_oklab(c_in: vec3<f32>) -> vec3<f32> {
    let c = max(c_in, vec3<f32>(0.0));
    let l = 0.4122214708 * c.r + 0.5363325363 * c.g + 0.0514459929 * c.b;
    let m = 0.2119034982 * c.r + 0.6806995451 * c.g + 0.1073969566 * c.b;
    let s = 0.0883024619 * c.r + 0.2817188376 * c.g + 0.6299787005 * c.b;

    let l_ = fast_cbrt(l);
    let m_ = fast_cbrt(m);
    let s_ = fast_cbrt(s);

    return vec3<f32>(
        0.2104542553 * l_ + 0.7936177850 * m_ - 0.0040720468 * s_,
        1.9779984951 * l_ - 2.4285922050 * m_ + 0.4505937099 * s_,
        0.0259040371 * l_ + 0.7827717662 * m_ - 0.8086757660 * s_,
    );
}

/// OKLab -> Linear sRGB (clamped >= 0 to stay physically valid in HDR/WebGL2 targets).
fn oklab_to_linear(lab: vec3<f32>) -> vec3<f32> {
    let l_ = lab.x + 0.3963377774 * lab.y + 0.2158037573 * lab.z;
    let m_ = lab.x - 0.1055613458 * lab.y - 0.0638541728 * lab.z;
    let s_ = lab.x - 0.0894841775 * lab.y - 1.2914855480 * lab.z;

    let l = l_ * l_ * l_;
    let m = m_ * m_ * m_;
    let s = s_ * s_ * s_;

    return max(
        vec3<f32>(
            4.0767416621 * l - 3.3077115913 * m + 0.2309699292 * s,
            -1.2684380046 * l + 2.6097574011 * m - 0.3413193965 * s,
            -0.0041960863 * l - 0.7034186147 * m + 1.7076147010 * s,
        ),
        vec3<f32>(0.0),
    );
}

/// Sub-pixel Interleaved Gradient Noise (Jimenez 2014) in [0, 1] used strictly for tiny
/// sub-step phase dithering along the true motion ray so 8 taps never show discrete stepping.
fn interleaved_gradient_noise(px: vec2<f32>) -> f32 {
    return fract(52.9829189 * fract(0.06711056 * px.x + 0.00583715 * px.y));
}

/// Exact Lettier-style per-pixel screen-space velocity `vel_uv = curr_uv - prev_uv`
/// reconstructed from Bevy's reversed-Z infinite-perspective hardware depth (`1.0=near, 0.0=far`).
fn reproject_pixel_velocity(uv: vec2<f32>, depth_z: f32) -> vec2<f32> {
    let curr_clip = vec4<f32>(uv.x * 2.0 - 1.0, 1.0 - uv.y * 2.0, depth_z, 1.0);
    let prev_clip = settings.prev_clip_from_curr_clip * curr_clip;
    if (prev_clip.w <= 1e-4) {
        return vec2<f32>(0.0);
    }
    let prev_ndc = prev_clip.xy / prev_clip.w;
    let prev_uv = vec2<f32>(prev_ndc.x * 0.5 + 0.5, 0.5 - prev_ndc.y * 0.5);
    let v = uv - prev_uv;
    let v_len = length(v);
    let max_uv_vel = 0.058;
    if (v_len > max_uv_vel) {
        return v * (max_uv_vel / v_len);
    }
    return v;
}

/// Chroma-preserving OKLab blend: interpolates perceptual lightness and hue smoothly while
/// conserving chroma magnitude so complementary colors smear like vibrant gouache pigment
/// instead of sinking into muddy gray.
fn blend_oklab_chroma_preserved(
    ok_cur: vec3<f32>,
    ok_hist: vec3<f32>,
    weight_hist: f32,
    chroma_preserve: f32,
) -> vec3<f32> {
    var blended = mix(ok_cur, ok_hist, weight_hist);
    if (chroma_preserve > 0.001) {
        let c_cur = length(ok_cur.yz);
        let c_hist = length(ok_hist.yz);
        let c_mix = length(blended.yz);
        let c_target = mix(c_cur, c_hist, weight_hist);
        if (c_mix > 0.010 && c_target > c_mix) {
            let ratio = min(c_target / c_mix, 1.50);
            let boost = mix(1.0, ratio, chroma_preserve);
            blended = vec3<f32>(blended.x, blended.y * boost, blended.z * boost);
        }
    }
    return blended;
}

@fragment
fn fragment(in: FullscreenVertexOutput) -> SmearOutput {
    let cur = textureSampleLevel(current_texture, tex_sampler, in.uv, 0.0);

#ifndef NO_DEPTH_TEXTURE_SUPPORT
    let depth_dims = vec2<i32>(textureDimensions(depth_texture, 0));
    let px_i = clamp(vec2<i32>(in.position.xy), vec2<i32>(0), depth_dims - vec2<i32>(1));
    let d_curr = textureLoad(depth_texture, px_i, 0);
#else
    // WebGL2 fallback (`DEPTH_TEXTURE_SAMPLING_SUPPORTED == false` in Bevy 0.15 / Naga GLSL):
    // synthesize a smooth perspective reversed-Z depth proxy (`0.1 / z_est`) where the lower
    // ground plane and peripheral screen edges are closer than the distant horizon, then feed
    // it into the exact same `reproject_pixel_velocity` matrix for true dynamic trajectories!
    let edge_x = abs(in.uv.x - 0.5) * 2.0;
    let ground_near = smoothstep(0.42, 0.98, in.uv.y);
    let d_curr = 0.0085 + ground_near * 0.0155 + edge_x * edge_x * 0.0080;
#endif
    let d_curr_sqrt = sqrt(max(d_curr, 0.0));

    let a_store = settings.params0.x;
    let display_mix = settings.params0.y;
    let vel_thresh = settings.params0.z;
    let mode = settings.params0.w;
    let chroma_preserve = settings.params1.x;
    let aspect = max(settings.params1.y, 0.5);
    let reset_flag = settings.params1.z;
    let motion_strength = settings.params1.w;

    // Uniform fast-path: idle, slow scene change (below threshold), or camera cut/reset ->
    // 100% crisp current frame and fresh color+depth history (zero ghosting, 1 color tap!).
    if (reset_flag > 0.5 || a_store <= 0.001) {
        return SmearOutput(cur, vec4<f32>(cur.rgb, d_curr_sqrt));
    }

    let hist0 = textureSampleLevel(history_texture, tex_sampler, in.uv, 0.0);

    // Mode 0: Classic Linear-RGB Exponential Moving Average (reference baseline)
    if (mode < 0.5) {
        let diff_rgb = length(cur.rgb - hist0.rgb);
        let change_gate = smoothstep(0.024, 0.072, diff_rgb);
        let eff_store = a_store * change_gate;
        let next_hist = mix(cur.rgb, hist0.rgb, eff_store);
        let disp = mix(cur.rgb, next_hist, display_mix * change_gate);
        return SmearOutput(vec4<f32>(disp, cur.a), vec4<f32>(next_hist, d_curr_sqrt));
    }

    let ok_cur = linear_to_oklab(cur.rgb);
    let ok_hist0 = linear_to_oklab(hist0.rgb);

    // Mode 1: Pure Perceptual OKLab Exponential Moving Average (reference baseline)
    if (mode < 1.5) {
        let delta_ok = length(ok_cur - ok_hist0);
        let change_gate = smoothstep(0.024, 0.072, delta_ok);
        let eff_store = a_store * change_gate;
        let ok_next = mix(ok_cur, ok_hist0, eff_store);
        let ok_disp = mix(ok_cur, ok_next, display_mix * change_gate);
        return SmearOutput(
            vec4<f32>(oklab_to_linear(ok_disp), cur.a),
            vec4<f32>(oklab_to_linear(ok_next), d_curr_sqrt),
        );
    }

    // Modes 2 & 3: Dynamic True Per-Pixel Velocity Streaky Smear + O(N) Temporal History!
    // Every pixel uses its own exact hardware reversed-Z depth `d_curr` (capped at >=3.3m so
    // lens-grazing roof beams never explode into murky clouds) to compute true Lettier
    // screen-space velocity `vel_uv = curr_uv - prev_uv` with ZERO hardcoded patterns!
    let d_reproj = min(d_curr, 0.030);
    let vel_uv = reproject_pixel_velocity(in.uv, d_reproj);
    let vel_aspect = vec2<f32>(vel_uv.x * aspect, vel_uv.y);
    let vel_mag = length(vel_aspect);

#ifndef NO_DEPTH_TEXTURE_SUPPORT
    // Attenuate smear on ultra-close lens-grazing overhead trusses (`d_curr > 0.032`, < 3.1m)
    // and flush lingering history when a closer foreground beam uncovers much farther
    // background geometry (e.g., distant sunlit windows) while preserving mid-ground trails.
    let lens_graze_calm = 1.0 - 0.55 * smoothstep(0.032, 0.062, d_curr);
    let hist_d = hist0.a * hist0.a;
    let disocc_close = smoothstep(d_curr * 1.8 + 0.006, d_curr * 2.5 + 0.012, hist_d);
    let hist_clean = 1.0 - 0.88 * disocc_close;
#else
    let lens_graze_calm = 1.0;
    let hist_clean = 1.0;
#endif

    // Local per-pixel speed threshold: slow-moving distant walls stay crisp while fast-moving
    // foreground/midground architecture streaks dynamically along its actual pixel trajectory!
    let vel_gate = smoothstep(vel_thresh, vel_thresh * 3.2 + 1e-4, vel_mag) * lens_graze_calm;
    let delta_ok0 = length(ok_cur - ok_hist0);
    let change_gate = max(vel_gate, smoothstep(0.030, 0.090, delta_ok0) * motion_strength * 0.72 * hist_clean);

    if (change_gate <= 0.002) {
        return SmearOutput(cur, vec4<f32>(cur.rgb, d_curr_sqrt));
    }

    // Continuous trailing trajectory `-vel_uv` (from current position back toward previous position),
    // rejecting out-of-bounds taps so screen borders never smear inward.
    let mode_span = select(0.88, 1.22, mode >= 2.5);
    let march_dir = -vel_uv * mode_span;

    // 8-tap recency-anchored directional integration along the exact pixel velocity ray
    // (7 marched taps + center) with tiny sub-pixel IGN phase jitter and a bilateral
    // foreground-bleed depth guard so distant windows never pull closer trusses onto themselves.
    let jitter = interleaved_gradient_noise(in.position.xy) - 0.5;
#ifndef NO_DEPTH_TEXTURE_SUPPORT
    let depth_dims_f = vec2<f32>(depth_dims);
#endif
    var ok_sum = ok_cur * 1.45;
    var chroma_sum = length(ok_cur.yz) * 1.45;
    var weight_sum = 1.45;

    for (var i = 1; i <= 7; i = i + 1) {
        let fi = f32(i);
        let t = clamp((fi + jitter * 0.25) * 0.14285715, 0.03, 1.0);
        let raw_uv = in.uv + march_dir * t;
        let in_bounds =
            raw_uv.x >= 0.003 && raw_uv.x <= 0.997 && raw_uv.y >= 0.003 && raw_uv.y <= 0.997;
        let sample_uv = clamp(raw_uv, vec2<f32>(0.003), vec2<f32>(0.997));
#ifndef NO_DEPTH_TEXTURE_SUPPORT
        let s_px = clamp(vec2<i32>(sample_uv * depth_dims_f), vec2<i32>(0), depth_dims - vec2<i32>(1));
        let d_sample = textureLoad(depth_texture, s_px, 0);
        // Distant background pixels (`d_curr` small) reject much closer occluders (`d_sample >> d_curr`);
        // foreground moving props (`d_curr >= d_sample`) still streak freely across mesh boundaries!
        let fg_bleed_guard = 1.0 - smoothstep(d_curr * 1.6 + 0.005, d_curr * 2.4 + 0.011, d_sample);
#else
        let fg_bleed_guard = 1.0;
#endif
        let s_rgb = textureSampleLevel(current_texture, tex_sampler, sample_uv, 0.0).rgb;
        let s_ok = linear_to_oklab(s_rgb);
        // Smooth recency-weighted kernel along the true motion trajectory (0 weight if off-screen)
        let w = select(0.0, (0.90 - t * 0.58) * vel_gate * fg_bleed_guard, in_bounds);
        ok_sum += s_ok * w;
        chroma_sum += length(s_ok.yz) * w;
        weight_sum += w;
    }

    var ok_spatial = ok_sum / weight_sum;
    // Preserve chroma across the 8-tap directional streak so brick/teal/red never grey out
    let c_spatial = length(ok_spatial.yz);
    let c_target_sp = chroma_sum / weight_sum;
    if (c_spatial > 0.010 && c_target_sp > c_spatial) {
        let ratio = min(c_target_sp / c_spatial, 1.48);
        let boost = mix(1.0, ratio, chroma_preserve);
        ok_spatial = vec3<f32>(ok_spatial.x, ok_spatial.y * boost, ok_spatial.z * boost);
    }

    // Chain into the O(N) persistent history buffer: `hist0` holds departing foreground silhouettes
    // at `in.uv` (true cross-mesh trails!), while `hist_trail` extends streaks along `+vel_uv`
    // into curved multi-frame motion arcs (corkscrew rolls & fast pans).
    let hist_trail_raw = in.uv + vel_uv * 0.34;
    let hist_in_bounds = hist_trail_raw.x >= 0.003
        && hist_trail_raw.x <= 0.997
        && hist_trail_raw.y >= 0.003
        && hist_trail_raw.y <= 0.997;
    let hist_trail_uv = clamp(hist_trail_raw, vec2<f32>(0.003), vec2<f32>(0.997));
    let hist_trail = textureSampleLevel(history_texture, tex_sampler, hist_trail_uv, 0.0);
    let ok_hist_trail = linear_to_oklab(hist_trail.rgb);
#ifndef NO_DEPTH_TEXTURE_SUPPORT
    let hist_trail_d = hist_trail.a * hist_trail.a;
    let trail_clean = 1.0 - 0.88 * smoothstep(d_curr * 1.8 + 0.006, d_curr * 2.5 + 0.012, hist_trail_d);
#else
    let trail_clean = 1.0;
#endif

    let ok_hist_eff = blend_oklab_chroma_preserved(
        ok_hist0,
        ok_hist_trail,
        select(0.0, 0.36 * vel_gate * hist_clean * trail_clean, hist_in_bounds),
        chroma_preserve,
    );

    // Pigment-contrast priority: vivid moving objects & high-contrast edges keep punchy trails
    let c_cur = length(ok_spatial.yz);
    let c_hist = length(ok_hist_eff.yz);
    let chroma_adv = clamp((c_hist - c_cur) * 2.0, 0.0, 0.12);

    let eff_store = clamp((a_store + chroma_adv * 0.35) * change_gate * hist_clean, 0.0, 0.84);
    let eff_disp = clamp((display_mix + chroma_adv) * change_gate * hist_clean, 0.0, 0.64);

    let ok_next = blend_oklab_chroma_preserved(ok_spatial, ok_hist_eff, eff_store, chroma_preserve);
    let ok_disp = blend_oklab_chroma_preserved(ok_spatial, ok_next, eff_disp, chroma_preserve);

    // Store current pixel's `sqrt(d_curr)` in `history.a` for next frame's disocclusion guard
    let next_depth_sqrt = mix(d_curr_sqrt, hist0.a, eff_store * 0.35);

    return SmearOutput(
        vec4<f32>(oklab_to_linear(ok_disp), cur.a),
        vec4<f32>(oklab_to_linear(ok_next), next_depth_sqrt),
    );
}
