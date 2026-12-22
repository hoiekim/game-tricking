#import bevy_pbr::{
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::alpha_discard,
}

#ifdef PREPASS_PIPELINE
#import bevy_pbr::{
    prepass_io::{VertexOutput, FragmentOutput},
    pbr_deferred_functions::deferred_output,
}
#else
#import bevy_pbr::{
    forward_io::{VertexOutput, FragmentOutput},
    pbr_functions::{apply_pbr_lighting, main_pass_post_lighting_processing},
}
#endif

struct PainterlyToonUniform {
    rim_color: vec4<f32>,
    shadow_tint: vec4<f32>,
    /// x: cel bands, y: rim_power, z: brush_strength, w: ink_strength
    params: vec4<f32>,
};

@group(2) @binding(100)
var<uniform> toon: PainterlyToonUniform;

fn hash21(p: vec2<f32>) -> f32 {
    let h = dot(p, vec2<f32>(127.1, 311.7));
    return fract(sin(h) * 43758.5453123);
}

fn painterly_grain(uv: vec2<f32>) -> f32 {
    let i = floor(uv);
    let f = fract(uv);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

@fragment
fn fragment(
    in: VertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    pbr_input.material.base_color = alpha_discard(pbr_input.material, pbr_input.material.base_color);

#ifdef PREPASS_PIPELINE
    let out = deferred_output(in, pbr_input);
#else
    var out: FragmentOutput;
    out.color = apply_pbr_lighting(pbr_input);

    let N = normalize(pbr_input.N);
    let V = normalize(pbr_input.V);
    let wp = pbr_input.world_position.xyz;
    let lit = out.color.rgb;
    let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
    let ndotv = clamp(dot(N, V), 0.0, 1.0);

    var stylized: vec3<f32>;
    if (toon.params.x < 0.5) {
        // AAA Stylized Satin PBR Character Mode (Fortnite / UE5 studio look):
        // Preserves full tangent-space normal map, glossy eye catchlights, hair sheen, and metallic
        // hardware with zero blotchy brush grain, zero posterized cheek banding, and zero muddy ink!
        let soft_shadow = 1.0 - smoothstep(0.02, 0.36, lum);
        let warm_key = smoothstep(0.48, 1.25, lum);
        // Subtle cool-sky shadow bounce keeps under-chin & skin luminous and alive
        stylized = lit + toon.shadow_tint.rgb * soft_shadow * 0.14;
        // Gentle golden sunlight warmth on key highlights
        stylized += vec3<f32>(1.0, 0.94, 0.82) * warm_key * 0.045;
        // Clean grazing sunlit rim light to pop character silhouette cleanly against warehouse walls
        let rim = pow(1.0 - ndotv, toon.params.y) * smoothstep(0.06, 0.55, lum);
        stylized += toon.rim_color.rgb * rim * toon.rim_color.a;
    } else {
        // Environment Illustrated Sunlit Painterly Cel-Shading Mode
        let stroke_uv = vec2<f32>(wp.x * 16.0 + wp.z * 13.0, wp.y * 24.0 - wp.x * 4.5);
        let grain = painterly_grain(stroke_uv) * 0.65 + painterly_grain(stroke_uv * 2.35) * 0.35;
        let brush_delta = (grain - 0.5) * toon.params.z;

        let bands = max(toon.params.x, 2.0);
        let shifted_lum = max(lum + brush_delta * 0.12, 0.001);
        let scaled = shifted_lum * bands;
        let band_idx = floor(scaled);
        let band_frac = fract(scaled);
        let smooth_step = smoothstep(0.30, 0.54, band_frac);
        let toon_lum = (band_idx + smooth_step) / bands;

        let stylize_factor = select(1.0, clamp(toon_lum / max(lum, 0.001), 0.76, 1.24), lum < 1.9);
        stylized = lit * stylize_factor;

        let shadow_mask = 1.0 - smoothstep(0.05, 0.42, lum);
        let highlight_mask = smoothstep(0.52, 1.18, lum);
        stylized = mix(stylized, stylized * 0.74 + toon.shadow_tint.rgb * 0.24, shadow_mask * 0.52);
        stylized += vec3<f32>(1.0, 0.91, 0.72) * highlight_mask * 0.075;
        stylized *= (1.0 + brush_delta * 0.075);

        let rim = pow(1.0 - ndotv, toon.params.y) * smoothstep(0.10, 0.60, lum);
        stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

        let ink_edge = smoothstep(0.24, 0.08, ndotv) * toon.params.w;
        let ink_color = vec3<f32>(0.055, 0.058, 0.095);
        stylized = mix(stylized, ink_color, clamp(ink_edge * 0.85, 0.0, 0.88));
    }

    out.color = vec4<f32>(stylized, out.color.a);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
#endif
    return out;
}
