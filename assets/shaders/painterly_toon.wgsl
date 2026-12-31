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
    lighting,
    mesh_types::MESH_FLAGS_SHADOW_RECEIVER_BIT,
    mesh_view_bindings as view_bindings,
    mesh_view_types,
    pbr_functions::{
        apply_pbr_lighting,
        calculate_diffuse_color,
        calculate_F0,
        main_pass_post_lighting_processing,
    },
    shadows,
}
#endif

struct PainterlyToonUniform {
    /// rgb: sunlit grazing rim color, a: rim intensity
    rim_color: vec4<f32>,
    /// rgb: lifted atmospheric shadow tint (cool lavender-periwinkle), a: upward ground bounce strength
    shadow_tint: vec4<f32>,
    /// x: bands (< 0.5 = character gouache, >= 0.5 = environment gouache),
    /// y: rim_power, z: brush_strength, w: warm terminator scatter strength
    params: vec4<f32>,
};

struct FarShadowUniform {
    uv_depth_from_world: mat4x4<f32>,
    /// x: enabled (1.0/0.0), y: 1.0 / map_size, z: normal_bias_world (m), w: depth_bias_world (m)
    params: vec4<f32>,
};

@group(2) @binding(100)
var<uniform> toon: PainterlyToonUniform;
@group(2) @binding(101)
var<uniform> far_shadow: FarShadowUniform;
@group(2) @binding(102)
var far_shadow_map: texture_2d<f32>;
@group(2) @binding(103)
var far_shadow_sampler: sampler;

fn unpack_far_shadow_depth(uv: vec2<f32>) -> f32 {
    let tex = textureSampleLevel(far_shadow_map, far_shadow_sampler, uv, 0.0);
    return (tex.r * 255.0 * 256.0 + tex.g * 255.0) / 65535.0;
}

/// 2x2 bilinear PCF lookup against the baked coarse static warehouse depth map.
fn sample_far_static_shadow(wp: vec3<f32>, geom_n: vec3<f32>, dir_to_light: vec3<f32>) -> f32 {
    let biased_wp = wp + geom_n * far_shadow.params.z + dir_to_light * far_shadow.params.w;
    let p = (far_shadow.uv_depth_from_world * vec4<f32>(biased_wp, 1.0)).xyz;
    if (p.x <= 0.0 || p.x >= 1.0 || p.y <= 0.0 || p.y >= 1.0 || p.z <= 0.0) {
        return 1.0;
    }
    let cmp_z = min(p.z, 0.9999);
    let texel = far_shadow.params.y;
    let map_size = 1.0 / max(texel, 1e-6);
    let tc = p.xy * map_size - vec2<f32>(0.5);
    let base = floor(tc);
    let f = fract(tc);

    let uv00 = clamp((base + vec2<f32>(0.5, 0.5)) * texel, vec2<f32>(0.0), vec2<f32>(1.0));
    let uv10 = clamp((base + vec2<f32>(1.5, 0.5)) * texel, vec2<f32>(0.0), vec2<f32>(1.0));
    let uv01 = clamp((base + vec2<f32>(0.5, 1.5)) * texel, vec2<f32>(0.0), vec2<f32>(1.0));
    let uv11 = clamp((base + vec2<f32>(1.5, 1.5)) * texel, vec2<f32>(0.0), vec2<f32>(1.0));

    let s00 = select(0.0, 1.0, cmp_z <= unpack_far_shadow_depth(uv00));
    let s10 = select(0.0, 1.0, cmp_z <= unpack_far_shadow_depth(uv10));
    let s01 = select(0.0, 1.0, cmp_z <= unpack_far_shadow_depth(uv01));
    let s11 = select(0.0, 1.0, cmp_z <= unpack_far_shadow_depth(uv11));

    let sx0 = mix(s00, s10, f.x);
    let sx1 = mix(s01, s11, f.x);
    return mix(sx0, sx1, f.y);
}

fn hash21(p: vec2<f32>) -> f32 {
    let q = fract(p * vec2<f32>(127.1, 311.7));
    let d = dot(q, q + 34.5);
    return fract((q.x + q.y) * d);
}

fn hash22(p: vec2<f32>) -> vec2<f32> {
    let n = vec2<f32>(
        dot(p, vec2<f32>(127.1, 311.7)),
        dot(p, vec2<f32>(269.5, 183.3)),
    );
    return fract(sin(n) * 43758.5453);
}

/// Broad anisotropic Voronoi flat-brush cell field (Cody Gindy / Alan Wyatt painterly normal faceting).
fn voronoi_brush_plane(uv: vec2<f32>) -> vec3<f32> {
    let n = floor(uv);
    let f = fract(uv);
    var best_d = 8.0;
    var best_cell = n;

    for (var j = -1; j <= 1; j = j + 1) {
        for (var i = -1; i <= 1; i = i + 1) {
            let g = vec2<f32>(f32(i), f32(j));
            let cell = n + g;
            let o = hash22(cell);
            let r = g + o - f;
            let d = r.x * r.x * 0.48 + r.y * r.y * 1.55;
            if (d < best_d) {
                best_d = d;
                best_cell = cell;
            }
        }
    }
    let best_id = hash22(best_cell + vec2<f32>(13.7, 29.3));
    let dab = hash21(best_id * 19.3 + vec2<f32>(4.1, 7.9));
    return vec3<f32>(best_id.x - 0.5, best_id.y - 0.5, dab - 0.5);
}

/// Triplanar brushstroke field in world space (organic broad brush dabs with zero UV stretching).
fn triplanar_brush_field(wp: vec3<f32>, n: vec3<f32>, scale: f32) -> vec3<f32> {
    let an = abs(n);
    let w = an / max(an.x + an.y + an.z, 1e-4);

    var acc = vec3<f32>(0.0);
    var w_sum = 0.0;
    if (w.x >= 0.05) {
        let uv_x = vec2<f32>(wp.z * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.z * 0.22) * scale;
        acc += voronoi_brush_plane(uv_x) * w.x;
        w_sum += w.x;
    }
    if (w.y >= 0.05) {
        let uv_y = vec2<f32>(wp.x * 0.80 + wp.z * 0.25, wp.z * 1.80 - wp.x * 0.25) * scale;
        acc += voronoi_brush_plane(uv_y) * w.y;
        w_sum += w.y;
    }
    if (w.z >= 0.05) {
        let uv_z = vec2<f32>(wp.x * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.x * 0.22) * scale;
        acc += voronoi_brush_plane(uv_z) * w.z;
        w_sum += w.z;
    }
    return acc / max(w_sum, 1e-4);
}

/// Soft chroma-preserving highlight rolloff keeping sunlit stone creamy ivory-gold and preventing
/// saturated red/crimson fabric from blowing out into glowing salmon-pink.
fn compress_sunlight(c: vec3<f32>, knee: f32) -> vec3<f32> {
    let peak = max(c.r, max(c.g, c.b));
    if (peak <= knee) {
        return c;
    }
    let excess = peak - knee;
    let target_peak = knee + excess / (1.0 + excess * 1.85);
    return c * (target_peak / max(peak, 1e-4));
}

@fragment
fn fragment(
    in: VertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    var pbr_input = pbr_input_from_standard_material(in, is_front);
    pbr_input.material.base_color = alpha_discard(pbr_input.material, pbr_input.material.base_color);

    let is_character = toon.params.x < 0.5;
    let is_foliage = toon.params.x > 8.0;
    let wp = pbr_input.world_position.xyz;
    let orig_n = normalize(pbr_input.N);

    let brush_scale = select(select(1.25, 0.72, is_foliage), 2.6, is_character);
    let brush_cell = triplanar_brush_field(wp, orig_n, brush_scale);

    if (is_character) {
        // Pure matte gouache character shading (zero glossy CG plastic specular!)
        pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, 0.88);
        pbr_input.material.metallic = pbr_input.material.metallic * 0.10;

        let a_rgb = pbr_input.material.base_color.rgb;
        let is_skin = clamp((a_rgb.r - a_rgb.b) * 2.6, 0.0, 1.0)
                    * clamp((a_rgb.g - a_rgb.b) * 3.5, 0.0, 1.0)
                    * smoothstep(0.28, 0.62, a_rgb.r);
        let n_strength = mix(0.22, 0.06, is_skin);
        pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y, brush_cell.z) * n_strength);
    } else if (is_foliage) {
        // Soft Impressionist gouache foliage: keep smooth spherical normals for gentle botanical volume
        pbr_input.material.perceptual_roughness = 0.96;
        pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y, brush_cell.z) * 0.10);
    } else {
        // Chalky matte sunlit gouache limestone/timber with crisp flat-brush normal planes
        pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, 0.92);
        let n_strength = 0.22 * clamp(toon.params.z * 3.0, 0.25, 1.10);
        pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y * 0.85, brush_cell.z) * n_strength);
    }

#ifdef PREPASS_PIPELINE
    let out = deferred_output(in, pbr_input);
#else
    var out: FragmentOutput;
    out.color = apply_pbr_lighting(pbr_input);

    // Seamless handoff from Bevy's dynamic directional shadow cascade(s) into the baked
    // coarse static warehouse shadow map so distant shadows never cut off or pop in as
    // the character moves (especially critical on WebGL2 where MAX_CASCADES_PER_LIGHT == 1).
    if (!is_character
        && far_shadow.params.x > 0.5
        && view_bindings::lights.n_directional_lights > 0u
        && (pbr_input.flags & MESH_FLAGS_SHADOW_RECEIVER_BIT) != 0u) {
        let light = &view_bindings::lights.directional_lights[0u];
        if ((*light).skip == 0u
            && ((*light).flags & mesh_view_types::DIRECTIONAL_LIGHT_FLAGS_SHADOWS_ENABLED_BIT) != 0u
            && (*light).num_cascades > 0u) {
            let view_z = dot(vec4<f32>(
                view_bindings::view.view_from_world[0].z,
                view_bindings::view.view_from_world[1].z,
                view_bindings::view.view_from_world[2].z,
                view_bindings::view.view_from_world[3].z,
            ), pbr_input.world_position);
            let view_dist = -view_z;
            let far_bound = (*light).cascades[(*light).num_cascades - 1u].far_bound;
            let blend_start = far_bound * 0.78;
            if (view_dist > blend_start) {
                let far_s = sample_far_static_shadow(wp, orig_n, (*light).direction_to_light.xyz);
                var delta_s: f32;
                if (view_dist < far_bound) {
                    let dyn_s = shadows::fetch_directional_shadow(
                        0u,
                        pbr_input.world_position,
                        pbr_input.world_normal,
                        view_z,
                    );
                    let blend_t = smoothstep(blend_start, far_bound, view_dist);
                    delta_s = blend_t * (far_s - dyn_s);
                } else {
                    delta_s = far_s - 1.0;
                }
                if (abs(delta_s) > 1e-4) {
                    let metallic = pbr_input.material.metallic;
                    let perceptual_roughness = pbr_input.material.perceptual_roughness;
                    let roughness = lighting::perceptualRoughnessToRoughness(perceptual_roughness);
                    let NdotV = max(dot(pbr_input.N, pbr_input.V), 0.0001);
                    let R = reflect(-pbr_input.V, pbr_input.N);
                    let diffuse_color = calculate_diffuse_color(
                        pbr_input.material.base_color.rgb,
                        metallic,
                        pbr_input.material.specular_transmission,
                        pbr_input.material.diffuse_transmission,
                    );
                    let F0 = calculate_F0(
                        pbr_input.material.base_color.rgb,
                        metallic,
                        pbr_input.material.reflectance,
                    );
                    var li: lighting::LightingInput;
                    li.layers[lighting::LAYER_BASE].NdotV = NdotV;
                    li.layers[lighting::LAYER_BASE].N = pbr_input.N;
                    li.layers[lighting::LAYER_BASE].R = R;
                    li.layers[lighting::LAYER_BASE].perceptual_roughness = perceptual_roughness;
                    li.layers[lighting::LAYER_BASE].roughness = roughness;
                    li.P = pbr_input.world_position.xyz;
                    li.V = pbr_input.V;
                    li.diffuse_color = diffuse_color;
                    li.F0_ = F0;
                    li.F_ab = lighting::F_AB(perceptual_roughness, NdotV);
                    let sun_direct = view_bindings::view.exposure * lighting::directional_light(0u, &li);
                    out.color = vec4<f32>(
                        max(out.color.rgb + sun_direct * delta_s, vec3<f32>(0.0)),
                        out.color.a,
                    );
                }
            }
        }
    }

    let V = normalize(pbr_input.V);
    let lit = out.color.rgb;
    let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
    let ndotv = clamp(dot(orig_n, V), 0.0, 1.0);
    let albedo = pbr_input.material.base_color.rgb;
    let albedo_lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));

    // Warm sunlit terracotta-gold reflected light bouncing upward onto undersides of arches, faces & limbs
    let ground_bounce_mask = clamp(-orig_n.y * 0.48 + 0.46, 0.0, 1.0) * (1.0 - smoothstep(0.24, 0.88, lum));
    let ground_bounce = vec3<f32>(1.00, 0.76, 0.48) * ground_bounce_mask * toon.shadow_tint.a;

    // Warm terracotta/rosy-peach subsurface scatter glow right along the shadow terminator
    let term_band = smoothstep(0.06, 0.26, lum) * (1.0 - smoothstep(0.26, 0.58, lum));

    var stylized: vec3<f32>;
    if (is_character) {
        // Sculpted Matte Planar Gouache Character Mode (photo-1.jpg luminous hero contrast):
        // Clean luminous whites & glowing warm skin even inside cloister shadow, rich dark anchors,
        // warm peach-coral terminator, and smooth non-clipping direct sun highlights!
        let soft_bands = 3.2;
        let scaled = max(lum + brush_cell.z * 0.036, 0.002) * soft_bands;
        let b_idx = floor(scaled);
        let b_frac = fract(scaled);
        let planar_lum = (b_idx + smoothstep(0.20, 0.62, b_frac)) / soft_bands;
        let plane_ratio = select(1.0, clamp(planar_lum / max(lum, 0.002), 0.84, 1.18), lum < 1.35);
        stylized = mix(lit, lit * plane_ratio, 0.62);

        let is_skin = clamp((albedo.r - albedo.b) * 2.5, 0.0, 1.0)
                    * clamp((albedo.g - albedo.b) * 3.2, 0.0, 1.0)
                    * smoothstep(0.26, 0.58, albedo.r);

        // Preserve deep dark value anchors (gloves, belt, choker, lashes stay rich velvety dark!)
        let dark_anchor = smoothstep(0.06, 0.26, albedo_lum);
        let light_cloth = smoothstep(0.45, 0.82, albedo_lum);
        let shadow_mask = (1.0 - smoothstep(0.05, 0.42, lum)) * dark_anchor;
        let key_mask = smoothstep(0.38, 0.92, lum);

        // Rich cool-periwinkle shadow on cloth + warm luminous coral-peach on shadowed skin
        let cloth_shadow = stylized * 0.72 + albedo * (toon.shadow_tint.rgb * 0.46 + vec3<f32>(0.18, 0.19, 0.26) * light_cloth);
        let skin_shadow = stylized * 0.82 + albedo * vec3<f32>(0.76, 0.50, 0.52) * 0.54;
        let target_shadow = mix(cloth_shadow, skin_shadow, is_skin);
        stylized = mix(stylized, target_shadow, shadow_mask * 0.64);

        // Warm golden courtyard floor bounce separating hero cleanly from shaded vaults
        stylized += albedo * ground_bounce * mix(0.44, 0.68, is_skin) * dark_anchor;

        // Crisp rosy-terracotta subsurface scatter right along the shadow terminator
        let term_tint = mix(vec3<f32>(1.0, 0.44, 0.26), vec3<f32>(1.0, 0.50, 0.36), is_skin);
        stylized += albedo * term_tint * term_band * toon.params.w * (0.45 + 0.55 * dark_anchor);

        // Creamy luminous sunlit key highlight (high figure-ground pop without clipping red pants)
        let key_glaze = mix(vec3<f32>(1.10, 1.05, 0.95), vec3<f32>(1.12, 1.05, 0.94), is_skin);
        stylized = mix(stylized, stylized * key_glaze, key_mask * 0.58);

        // Confident gouache planar brushstroke variation across clothing & hair
        let dab_shift = mix(vec3<f32>(0.92, 0.95, 1.07), vec3<f32>(1.08, 1.01, 0.91), brush_cell.z + 0.5);
        stylized *= mix(vec3<f32>(1.0), dab_shift, toon.params.z * mix(0.95, 0.28, is_skin));

        // Crisp sunlit creamy-ivory rim light separating silhouette cleanly from warm sandstone!
        let rim = pow(1.0 - ndotv, toon.params.y) * (0.34 + 0.66 * smoothstep(0.05, 0.42, lum));
        stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

        // Crisp upward sky catchlight on eyes so close-ups look alive
        let sky_glint = pow(clamp(dot(orig_n, normalize(V + vec3<f32>(0.25, 0.55, 0.35))), 0.0, 1.0), 22.0);
        let dark_eye_zone = (1.0 - dark_anchor) * smoothstep(1.38, 1.65, wp.y);
        stylized += vec3<f32>(1.0, 0.97, 0.92) * sky_glint * dark_eye_zone * 0.48;

        stylized = compress_sunlight(stylized, 0.94);
    } else if (is_foliage) {
        // Vibrant Impressionist Gouache Park Foliage Mode (crisp sunlit chartreuse + lush emerald shadows,
        // delicate sunlit aerial depth — zero chalky milky haze!)
        let sun_grad = clamp(orig_n.y * 0.5 + 0.5, 0.0, 1.0);
        let soft_lit = mix(
            albedo * vec3<f32>(0.28, 0.48, 0.52),  // Rich cool emerald-teal canopy shadow
            albedo * vec3<f32>(1.14, 1.15, 0.74),  // Vivid sunlit chartreuse crown highlight
            smoothstep(0.14, 0.86, sun_grad * 0.60 + clamp(lum * 0.75, 0.0, 1.0) * 0.40),
        );
        let dab_col = mix(vec3<f32>(0.88, 0.95, 1.06), vec3<f32>(1.10, 1.05, 0.86), brush_cell.z + 0.5);
        stylized = mix(lit * 0.88, soft_lit, 0.74) * dab_col;

        let rim = pow(1.0 - ndotv, 2.2) * smoothstep(0.25, 0.85, sun_grad);
        stylized += vec3<f32>(0.96, 1.0, 0.62) * rim * 0.24;
        stylized = compress_sunlight(stylized, 0.98);
    } else {
        // Environment Sun-Drenched Gouache Architecture Mode:
        // Bold dynamic range: creamy sunlit golden-ivory highlights vs rich cool-slate/periwinkle shadows!
        let brush_delta = (brush_cell.x * 0.50 + brush_cell.z * 0.50) * toon.params.z;

        let penumbra_band = smoothstep(0.04, 0.26, lum) * (1.0 - smoothstep(0.26, 0.58, lum));
        let painted_lum = max(lum + brush_delta * (0.14 + 0.20 * penumbra_band), 0.002);

        let bands = max(toon.params.x, 4.2);
        let scaled = painted_lum * bands;
        let b_idx = floor(scaled);
        let b_frac = fract(scaled);
        let smooth_step = smoothstep(0.16, 0.64, b_frac);
        let toon_lum = (b_idx + smooth_step) / bands;

        let stylize_factor = select(1.0, clamp(toon_lum / max(lum, 0.002), 0.84, 1.15), lum < 1.5);
        stylized = mix(lit, lit * stylize_factor, 0.56);

        let shadow_mask = 1.0 - smoothstep(0.04, 0.40, painted_lum);
        let highlight_mask = smoothstep(0.42, 0.96, painted_lum);

        // Rich cool dusty-periwinkle/slate warehouse shadow (luminous contrast against golden sunbeams!)
        let shadow_base = stylized * vec3<f32>(0.62, 0.66, 0.84);
        let shadow_col = shadow_base + mix(albedo, vec3<f32>(0.74, 0.79, 0.94), 0.22) * toon.shadow_tint.rgb * 0.34;
        stylized = mix(stylized, shadow_col, shadow_mask * 0.70);

        // Warm floor bounce glowing subtly up lower columns, brickwork & truss undersides
        let low_pillar_bounce = (1.0 - smoothstep(0.2, 3.0, wp.y)) * (1.0 - abs(orig_n.y)) * shadow_mask;
        stylized += albedo * ground_bounce * 0.30;
        stylized += albedo * vec3<f32>(0.96, 0.68, 0.46) * low_pillar_bounce * 0.16;

        // Warm ochre-apricot bounce glow right along the shadow-to-sunlight boundary
        stylized += albedo * vec3<f32>(0.96, 0.62, 0.34) * term_band * toon.params.w;

        // Luminous creamy sunlit gold highlights preserving crisp mortar & concrete relief
        stylized = mix(stylized, stylized * vec3<f32>(1.08, 1.03, 0.90), highlight_mask * 0.48);
        let mortar_guard = smoothstep(0.18, 0.62, albedo_lum);
        stylized *= mix(0.82, 1.0, mortar_guard);

        let pigment_shift = mix(vec3<f32>(0.94, 0.96, 1.06), vec3<f32>(1.06, 1.01, 0.91), brush_cell.z + 0.5);
        stylized *= pigment_shift * (1.0 + brush_delta * 0.09);

        // Crisp contact AO grounding vertical walls, columns, containers & plinths onto the floor
        let vertical_mask = 1.0 - abs(orig_n.y);
        let ground_ao = mix(0.74, 1.0, smoothstep(0.0, 0.38, wp.y));
        stylized *= mix(1.0, ground_ao, vertical_mask * 0.78);

        // Creamy sunlit edge catchlight along steel beams & brick edges (zero black outlines!)
        let rim = pow(1.0 - ndotv, toon.params.y) * smoothstep(0.08, 0.52, painted_lum);
        stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

        stylized = compress_sunlight(stylized, 1.04);
    }

    out.color = vec4<f32>(max(stylized, vec3<f32>(0.0)), out.color.a);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
#endif
    return out;
}
