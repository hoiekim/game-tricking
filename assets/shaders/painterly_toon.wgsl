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

    // Fine directional gouache / ink-wash brushstroke grain (subtle, never blotchy)
    let stroke_uv = vec2<f32>(wp.x * 18.0 + wp.z * 14.0, wp.y * 26.0 - wp.x * 5.0);
    let grain = painterly_grain(stroke_uv) * 0.65 + painterly_grain(stroke_uv * 2.4) * 0.35;
    let brush_delta = (grain - 0.5) * toon.params.z;

    let lit = out.color.rgb;
    let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
    let bands = max(toon.params.x, 2.0);

    // Illustrated stylized cel-shading bands: crisp warm light vs cool atmospheric shadow
    let shifted_lum = max(lum + brush_delta * 0.14, 0.001);
    let scaled = shifted_lum * bands;
    let band_idx = floor(scaled);
    let band_frac = fract(scaled);
    let smooth_step = smoothstep(0.32, 0.58, band_frac);
    let toon_lum = (band_idx + smooth_step) / bands;

    let stylize_factor = select(1.0, clamp(toon_lum / max(lum, 0.001), 0.72, 1.28), lum < 1.8);
    var stylized = lit * stylize_factor;

    // Warm sunlight highlight lift + cool dusty blue-teal shadow shift (matches inspiration boards)
    let shadow_mask = 1.0 - smoothstep(0.06, 0.45, lum);
    let highlight_mask = smoothstep(0.55, 1.25, lum);
    stylized = mix(stylized, stylized * 0.72 + toon.shadow_tint.rgb * 0.22, shadow_mask * 0.55);
    stylized += vec3<f32>(1.0, 0.90, 0.72) * highlight_mask * 0.06;

    // Subtle paper/gouache grain
    stylized *= (1.0 + brush_delta * 0.09);

    // Soft daylight rim light (warm sun-kissed rim on edges)
    let ndotv = clamp(dot(N, V), 0.0, 1.0);
    let rim = pow(1.0 - ndotv, toon.params.y) * smoothstep(0.15, 0.65, lum);
    stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

    // Crisp comic/anime dark-ink silhouette edge line
    let ink_edge = smoothstep(0.30, 0.10, ndotv) * toon.params.w;
    let ink_color = vec3<f32>(0.07, 0.06, 0.09);
    stylized = mix(stylized, ink_color, clamp(ink_edge * 0.88, 0.0, 0.92));

    out.color = vec4<f32>(stylized, out.color.a);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
#endif
    return out;
}
