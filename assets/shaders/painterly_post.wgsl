#import bevy_core_pipeline::fullscreen_vertex_shader::FullscreenVertexOutput

@group(0) @binding(0) var screen_texture: texture_2d<f32>;
@group(0) @binding(1) var texture_sampler: sampler;

struct PainterlyPostUniform {
    /// x: brush_radius_px, y: blend, z: edge_crispness, w: anisotropy_alpha
    params0: vec4<f32>,
    /// x: saturation, y: split_tone_strength, z: canvas_tooth, w: shadow_lift
    params1: vec4<f32>,
};

@group(0) @binding(2) var<uniform> settings: PainterlyPostUniform;

const PI: f32 = 3.14159265;
const INV_SQRT2: f32 = 0.70710678;

fn lin_to_perceptual(c: vec3<f32>) -> vec3<f32> {
    return pow(max(c, vec3<f32>(0.0)), vec3<f32>(0.45454545));
}

fn perceptual_to_lin(c: vec3<f32>) -> vec3<f32> {
    return pow(max(c, vec3<f32>(0.0)), vec3<f32>(2.2));
}

fn sample_perceptual(uv: vec2<f32>) -> vec3<f32> {
    let clamped = clamp(uv, vec2<f32>(0.0005), vec2<f32>(0.9995));
    return lin_to_perceptual(textureSample(screen_texture, texture_sampler, clamped).rgb);
}

fn luma(c: vec3<f32>) -> f32 {
    return dot(c, vec3<f32>(0.299, 0.587, 0.114));
}

fn hash21(p: vec2<f32>) -> f32 {
    let q = fract(p * vec2<f32>(123.34, 456.21));
    let d = dot(q, q + 45.32);
    return fract((q.x + q.y) * d);
}

fn value_noise(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

/// Multi-scale inline smoothed structure tensor (1px + 2.2px Sobel) for silky brush flow alignment.
fn compute_structure_tensor(uv: vec2<f32>, texel: vec2<f32>) -> vec3<f32> {
    var jxx = 0.0;
    var jyy = 0.0;
    var jxy = 0.0;

    for (var s = 0; s < 2; s = s + 1) {
        let step_px = select(2.2, 1.0, s == 0);
        let w = select(0.55, 1.0, s == 0);
        let d = texel * step_px;

        let c00 = sample_perceptual(uv + vec2<f32>(-d.x, -d.y));
        let c10 = sample_perceptual(uv + vec2<f32>( 0.0, -d.y));
        let c20 = sample_perceptual(uv + vec2<f32>( d.x, -d.y));
        let c01 = sample_perceptual(uv + vec2<f32>(-d.x,  0.0));
        let c21 = sample_perceptual(uv + vec2<f32>( d.x,  0.0));
        let c02 = sample_perceptual(uv + vec2<f32>(-d.x,  d.y));
        let c12 = sample_perceptual(uv + vec2<f32>( 0.0,  d.y));
        let c22 = sample_perceptual(uv + vec2<f32>( d.x,  d.y));

        let sx = (-c00 - 2.0 * c01 - c02 + c20 + 2.0 * c21 + c22) * 0.25;
        let sy = (-c00 - 2.0 * c10 - c20 + c02 + 2.0 * c12 + c22) * 0.25;

        jxx += dot(sx, sx) * w;
        jyy += dot(sy, sy) * w;
        jxy += dot(sx, sy) * w;
    }

    return vec3<f32>(jxx, jyy, jxy);
}

@fragment
fn fragment(in: FullscreenVertexOutput) -> @location(0) vec4<f32> {
    let dims = vec2<f32>(textureDimensions(screen_texture));
    let texel = 1.0 / max(dims, vec2<f32>(1.0));
    let uv = in.uv;

    let orig_lin = textureSample(screen_texture, texture_sampler, uv).rgb;
    let orig = lin_to_perceptual(orig_lin);

    // 1. Structure tensor -> local tangent orientation + anisotropy (Kyprianidis et al. 2009)
    let tensor = compute_structure_tensor(uv, texel);
    let trace = tensor.x + tensor.y;
    let diff = tensor.x - tensor.y;
    let disc = sqrt(max(diff * diff + 4.0 * tensor.z * tensor.z, 0.0));
    let lambda1 = 0.5 * (trace + disc);
    let lambda2 = 0.5 * (trace - disc);

    // Tangent vector runs ALONG edges so brushstrokes follow architectural arches, limbs & folds
    let grad_angle = 0.5 * atan2(2.0 * tensor.z, diff);
    let tangent_angle = grad_angle + 0.5 * PI;
    let ct = cos(tangent_angle);
    let st = sin(tangent_angle);

    let anisotropy = clamp((lambda1 - lambda2) / (lambda1 + lambda2 + 1e-4), 0.0, 1.0);
    let alpha = max(settings.params0.w, 0.25);

    // Elongate kernel along tangent (stroke direction), compress across edge (crisp silhouettes)
    let base_radius = settings.params0.x * (dims.y / 720.0);
    let rad_a = base_radius * (alpha + anisotropy) / alpha;
    let rad_b = base_radius * alpha / (alpha + anisotropy);

    // 2. 8-Sector Polynomial-Weighted Anisotropic Kuwahara Filter (single 7x7 grid = 49 taps)
    var m: array<vec3<f32>, 8>;
    var s: array<vec3<f32>, 8>;
    var wsum: array<f32, 8>;

    for (var k = 0; k < 8; k = k + 1) {
        m[k] = vec3<f32>(0.0);
        s[k] = vec3<f32>(0.0);
        wsum[k] = 0.0;
    }

    // Center pixel belongs equally to all sectors with modest weight so fine features stay anchored
    let c_w = 0.18;
    for (var k = 0; k < 8; k = k + 1) {
        m[k] += orig * c_w;
        s[k] += orig * orig * c_w;
        wsum[k] += c_w;
    }

    const ZETA: f32 = 0.333333;
    const ETA: f32 = 3.77;

    for (var iy = -3; iy <= 3; iy = iy + 1) {
        for (var ix = -3; ix <= 3; ix = ix + 1) {
            if (ix == 0 && iy == 0) {
                continue;
            }
            // Normalized unit-disk coordinates in brush-aligned local frame
            let vx = f32(ix) / 3.0;
            let vy = f32(iy) / 3.0;
            let r2 = vx * vx + vy * vy;
            if (r2 > 1.08) {
                continue;
            }

            // Map local ellipse coordinates into screen-space offset aligned with tangent flow
            let local_px = vec2<f32>(vx * rad_a, vy * rad_b);
            let screen_offset = vec2<f32>(
                ct * local_px.x - st * local_px.y,
                st * local_px.x + ct * local_px.y,
            ) * texel;

            let col = sample_perceptual(uv + screen_offset);
            let col2 = col * col;
            let radial = exp(-2.75 * r2);

            // Axis-aligned sectors (0, 2, 4, 6)
            let vxx = vx * vx;
            let vyy = vy * vy;

            let w0_r = max(0.0,  vy + ZETA - ETA * vxx);
            let w2_r = max(0.0, -vx + ZETA - ETA * vyy);
            let w4_r = max(0.0, -vy + ZETA - ETA * vxx);
            let w6_r = max(0.0,  vx + ZETA - ETA * vyy);

            let w0 = w0_r * w0_r * radial;
            let w2 = w2_r * w2_r * radial;
            let w4 = w4_r * w4_r * radial;
            let w6 = w6_r * w6_r * radial;

            m[0] += col * w0;  s[0] += col2 * w0;  wsum[0] += w0;
            m[2] += col * w2;  s[2] += col2 * w2;  wsum[2] += w2;
            m[4] += col * w4;  s[4] += col2 * w4;  wsum[4] += w4;
            m[6] += col * w6;  s[6] += col2 * w6;  wsum[6] += w6;

            // Diagonal sectors rotated 45 deg (1, 3, 5, 7)
            let rx = INV_SQRT2 * (vx - vy);
            let ry = INV_SQRT2 * (vx + vy);
            let rxx = rx * rx;
            let ryy = ry * ry;

            let w1_r = max(0.0,  ry + ZETA - ETA * rxx);
            let w3_r = max(0.0, -rx + ZETA - ETA * ryy);
            let w5_r = max(0.0, -ry + ZETA - ETA * rxx);
            let w7_r = max(0.0,  rx + ZETA - ETA * ryy);

            let w1 = w1_r * w1_r * radial;
            let w3 = w3_r * w3_r * radial;
            let w5 = w5_r * w5_r * radial;
            let w7 = w7_r * w7_r * radial;

            m[1] += col * w1;  s[1] += col2 * w1;  wsum[1] += w1;
            m[3] += col * w3;  s[3] += col2 * w3;  wsum[3] += w3;
            m[5] += col * w5;  s[5] += col2 * w5;  wsum[5] += w5;
            m[7] += col * w7;  s[7] += col2 * w7;  wsum[7] += w7;
        }
    }

    // Smooth inverse-variance sector blending (q = 8 sharpness yields crisp painted planes)
    var kuwahara = vec3<f32>(0.0);
    var total_w = 0.0;
    var mean_all = vec3<f32>(0.0);
    for (var k = 0; k < 8; k = k + 1) {
        let denom = max(wsum[k], 1e-5);
        let mean_k = m[k] / denom;
        let var_vec = max(s[k] / denom - mean_k * mean_k, vec3<f32>(0.0));
        let sigma2 = luma(var_vec);
        // Sharp inverse-variance weighting snaps pixels into confident flat-brush gouache planes
        let wk = 1.0 / (1.0 + pow(max(0.0, 1300.0 * sigma2), 4.6));
        kuwahara += mean_k * wk;
        total_w += wk;
        mean_all += mean_k * 0.125;
    }
    kuwahara /= max(total_w, 1e-5);

    // 3. Concept-art brush-edge crispness (gentle unsharp mask on Kuwahara planes so strokes feel
    //    like crisp flat-brush gouache rather than soft blur)
    let crisp = clamp(kuwahara + (kuwahara - mean_all) * settings.params0.z, vec3<f32>(0.0), vec3<f32>(1.0));

    // Blend with original: unified painted strokes across architecture/cloth/foliage, while keeping
    // crisp facial features (eyes, catchlights) and crisp flagstone joints clean and sharp
    let micro_diff = length(orig - kuwahara);
    let detail_guard = smoothstep(0.12, 0.38, micro_diff) * 0.40;
    let effective_blend = clamp(settings.params0.y - detail_guard, 0.38, 0.92);
    var col = mix(orig, crisp, effective_blend);

    // 4. Sun-drenched Gouache Color Grading (creamy ivory-gold highlights + cool periwinkle shadows +
    //    rich dark anchors matching photo-1.jpg — zero milky washout or flat tangerine orange!)
    let y_lum = luma(col);

    let shadow_mask = (1.0 - smoothstep(0.08, 0.46, y_lum)) * smoothstep(0.02, 0.14, y_lum);
    let highlight_mask = smoothstep(0.54, 0.94, y_lum);
    let mid_mask = clamp(1.0 - (1.0 - smoothstep(0.08, 0.46, y_lum)) - highlight_mask, 0.0, 1.0);

    let split = settings.params1.y;
    let shadow_lift = settings.params1.w;
    // Subtle atmospheric lavender lift ONLY on mid-shadows (never turns deep character darks milky!)
    col += vec3<f32>(0.24, 0.30, 0.54) * shadow_lift * shadow_mask;
    // Creamy pale gold highlight glaze (not orange!), warm ochre midtones, cool periwinkle shadows
    col += vec3<f32>(0.055, 0.044, -0.020) * highlight_mask * split;
    col += vec3<f32>(0.036, 0.018, -0.022) * mid_mask * split * 0.55;
    col += vec3<f32>(-0.040, -0.004, 0.070) * shadow_mask * split * 0.92;

    // Gentle highlight shoulder so sunlit sandstone stays creamy pale gold with sculptural relief
    col = col / (vec3<f32>(1.0) + max(col - vec3<f32>(0.80), vec3<f32>(0.0)) * 0.55);

    // Gouache pigment saturation boost
    let lum2 = luma(col);
    col = mix(vec3<f32>(lum2), col, settings.params1.x);

    // 5. Subtle directional gouache canvas/brush tooth aligned with local flow
    let flow_p = vec2<f32>(
        ct * in.position.x + st * in.position.y,
        -st * in.position.x + ct * in.position.y,
    );
    let brush_tooth = value_noise(flow_p * vec2<f32>(0.08, 0.32)) * 0.65
        + value_noise(in.position.xy * 0.24) * 0.35;
    col *= 1.0 + (brush_tooth - 0.5) * settings.params1.z;

    // Soft framing vignette
    let centered = (uv - 0.5) * vec2<f32>(1.15, 1.0);
    let vig = 1.0 - dot(centered, centered) * 0.14;
    col *= clamp(vig, 0.85, 1.0);

    let out_lin = perceptual_to_lin(clamp(col, vec3<f32>(0.0), vec3<f32>(1.0)));
    return vec4<f32>(out_lin, 1.0);
}
