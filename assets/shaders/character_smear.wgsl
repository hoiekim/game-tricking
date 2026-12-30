// Full-Body 21-Bone Curved-Trajectory Opaque Drybrush Smear Shader (Vertex + Fragment)
//
// Physically smears the character's own 56k-vertex skinned glTF mesh backward along each bone's
// true 3D quadratic Bezier motion trajectory (P_now -> P_mid -> P_old) with 100% OPAQUE hard-cutout
// drybrush bristle erosion (zero alpha-blended translucency!). Works across all 21 bones:
// legs, sneakers, cargo pants, arms, sleeves, gloves, bomber jacket torso, head, and hair.

#import bevy_pbr::{
    mesh_bindings::mesh,
    mesh_functions,
    mesh_view_bindings::view,
    skinning,
    forward_io::{Vertex, VertexOutput, FragmentOutput},
    view_transformations::position_world_to_clip,
    pbr_fragment::pbr_input_from_standard_material,
    pbr_functions::{alpha_discard, apply_pbr_lighting, main_pass_post_lighting_processing},
}

struct PainterlyToonUniform {
    /// rgb: sunlit grazing rim color, a: rim intensity
    rim_color: vec4<f32>,
    /// rgb: lifted atmospheric shadow tint (cool lavender-periwinkle), a: upward ground bounce strength
    shadow_tint: vec4<f32>,
    /// x: bands (< 0.5 = character gouache), y: rim_power, z: brush_strength, w: warm terminator scatter
    params: vec4<f32>,
};

struct CharacterSmearUniform {
    /// Relative world-space transforms mapping current bone space -> past mid-arc, indexed by glTF joint.
    delta_mid: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> past trailing-arc, indexed by glTF joint.
    delta_old: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> velocity-predicted future mid-arc.
    delta_fut_mid: array<mat4x4<f32>, 24>,
    /// Relative world-space transforms mapping current bone space -> velocity-predicted future leading-arc.
    delta_fut: array<mat4x4<f32>, 24>,
    /// x: global smear enable/strength, y: min displacement threshold (m), z: max displacement clamp (m), w: bristle scale
    smear_params: vec4<f32>,
    /// Per-joint smear weights [0..24] packed 4 per vec4 (0 = suppress e.g. planted limb, 1 = full smear).
    joint_weights: array<vec4<f32>, 6>,
};

@group(2) @binding(100)
var<uniform> toon: PainterlyToonUniform;

@group(2) @binding(101)
var<uniform> smear: CharacterSmearUniform;

struct SmearVertexOutput {
    @builtin(position) position: vec4<f32>,
    @location(0) world_position: vec4<f32>,
    @location(1) world_normal: vec3<f32>,
#ifdef VERTEX_UVS_A
    @location(2) uv: vec2<f32>,
#endif
#ifdef VERTEX_UVS_B
    @location(3) uv_b: vec2<f32>,
#endif
#ifdef VERTEX_TANGENTS
    @location(4) world_tangent: vec4<f32>,
#endif
#ifdef VERTEX_COLORS
    @location(5) color: vec4<f32>,
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    @location(6) @interpolate(flat) instance_index: u32,
#endif
#ifdef VISIBILITY_RANGE_DITHER
    @location(7) @interpolate(flat) visibility_range_dither: i32,
#endif
    /// x: curved Bezier pull parameter s in [0, 1], y: world-space displacement (m),
    /// z: perpendicular camera-view alignment [0, 1], w: normalized smear wake parameter trail_t [0, 1]
    @location(8) smear_data: vec4<f32>,
    /// Bind-pose object position (meters) for 100% swim-free gouache regions & hand/face/torso guards
    @location(9) smear_bind: vec3<f32>,
    /// World-space unit axis strictly perpendicular to BOTH the motion vector AND the camera view ray
    @location(10) smear_across: vec3<f32>,
};

fn get_joint_weight(idx: u32) -> f32 {
    let clamped = min(idx, 23u);
    let v = smear.joint_weights[clamped / 4u];
    let lane = clamped % 4u;
    if (lane == 0u) { return v.x; }
    if (lane == 1u) { return v.y; }
    if (lane == 2u) { return v.z; }
    return v.w;
}

fn hash11(x: f32) -> f32 {
    let p = fract(x * 0.1031);
    let q = p * (p + 33.33);
    return fract(q * (q + q));
}

fn noise1(x: f32) -> f32 {
    let i = floor(x);
    let f = fract(x);
    let u = f * f * (3.0 - 2.0 * f);
    return mix(hash11(i), hash11(i + 1.0), u);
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

fn voronoi_brush_plane(uv: vec2<f32>) -> vec3<f32> {
    let n = floor(uv);
    let f = fract(uv);
    var best_d = 8.0;
    var best_id = vec2<f32>(0.0);

    for (var j = -1; j <= 1; j = j + 1) {
        for (var i = -1; i <= 1; i = i + 1) {
            let g = vec2<f32>(f32(i), f32(j));
            let cell = n + g;
            let o = hash22(cell);
            let r = g + o - f;
            let d = r.x * r.x * 0.48 + r.y * r.y * 1.55;
            if (d < best_d) {
                best_d = d;
                best_id = hash22(cell + vec2<f32>(13.7, 29.3));
            }
        }
    }
    let dab = hash21(best_id * 19.3 + vec2<f32>(4.1, 7.9));
    return vec3<f32>(best_id.x - 0.5, best_id.y - 0.5, dab - 0.5);
}

fn triplanar_brush_field(wp: vec3<f32>, n: vec3<f32>, scale: f32) -> vec3<f32> {
    let an = abs(n);
    let w = an / max(an.x + an.y + an.z, 1e-4);

    let uv_x = vec2<f32>(wp.z * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.z * 0.22) * scale;
    let uv_y = vec2<f32>(wp.x * 0.80 + wp.z * 0.25, wp.z * 1.80 - wp.x * 0.25) * scale;
    let uv_z = vec2<f32>(wp.x * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.x * 0.22) * scale;

    return voronoi_brush_plane(uv_x) * w.x
         + voronoi_brush_plane(uv_y) * w.y
         + voronoi_brush_plane(uv_z) * w.z;
}

fn compress_sunlight(c: vec3<f32>, knee: f32) -> vec3<f32> {
    let peak = max(c.r, max(c.g, c.b));
    if (peak <= knee) {
        return c;
    }
    let excess = peak - knee;
    let target_peak = knee + excess / (1.0 + excess * 1.85);
    return c * (target_peak / max(peak, 1e-4));
}

@vertex
fn vertex(vertex_no_morph: Vertex) -> SmearVertexOutput {
    var out: SmearVertexOutput;
    let vertex = vertex_no_morph;

#ifdef SKINNED
    var world_from_local = skinning::skin_model(vertex.joint_indices, vertex.joint_weights);
#else
    var world_from_local = mesh_functions::get_world_from_local(vertex_no_morph.instance_index);
#endif

#ifdef VERTEX_NORMALS
#ifdef SKINNED
    var world_normal = skinning::skin_normals(world_from_local, vertex.normal);
#else
    var world_normal = mesh_functions::mesh_normal_local_to_world(
        vertex.normal,
        vertex_no_morph.instance_index,
    );
#endif
#else
    var world_normal = vec3<f32>(0.0, 1.0, 0.0);
#endif

    var world_pos = mesh_functions::mesh_position_local_to_world(
        world_from_local,
        vec4<f32>(vertex.position, 1.0),
    ).xyz;

    var smear_s = 0.0;
    var pull_dist = 0.0;
    var side_view = 0.0;
    var signed_trail_t = 0.0;
    var across_ws_out = vec3<f32>(0.0, 1.0, 0.0);

#ifdef SKINNED
    let global_strength = smear.smear_params.x;
    if (global_strength > 0.001) {
        let j0 = min(vertex.joint_indices.x, 23u);
        let j1 = min(vertex.joint_indices.y, 23u);
        let j2 = min(vertex.joint_indices.z, 23u);
        let j3 = min(vertex.joint_indices.w, 23u);
        let jw = vertex.joint_weights;

        let m_mid = jw.x * smear.delta_mid[j0]
                  + jw.y * smear.delta_mid[j1]
                  + jw.z * smear.delta_mid[j2]
                  + jw.w * smear.delta_mid[j3];
        let m_old = jw.x * smear.delta_old[j0]
                  + jw.y * smear.delta_old[j1]
                  + jw.z * smear.delta_old[j2]
                  + jw.w * smear.delta_old[j3];
        let m_fmid = jw.x * smear.delta_fut_mid[j0]
                   + jw.y * smear.delta_fut_mid[j1]
                   + jw.z * smear.delta_fut_mid[j2]
                   + jw.w * smear.delta_fut_mid[j3];
        let m_fut = jw.x * smear.delta_fut[j0]
                  + jw.y * smear.delta_fut[j1]
                  + jw.z * smear.delta_fut[j2]
                  + jw.w * smear.delta_fut[j3];
        let bone_wt = jw.x * get_joint_weight(j0)
                    + jw.y * get_joint_weight(j1)
                    + jw.z * get_joint_weight(j2)
                    + jw.w * get_joint_weight(j3);

        var p_past_mid = (m_mid * vec4<f32>(world_pos, 1.0)).xyz;
        var p_past_old = (m_old * vec4<f32>(world_pos, 1.0)).xyz;
        var p_fut_mid  = (m_fmid * vec4<f32>(world_pos, 1.0)).xyz;
        var p_fut_far  = (m_fut * vec4<f32>(world_pos, 1.0)).xyz;

        let disp_past = world_pos - p_past_old;
        let disp_fut  = p_fut_far - world_pos;
        let dist_past = length(disp_past);
        let dist_fut  = length(disp_fut);
        // Central-difference tangent (P_fut - P_past) gives 2nd-order accurate instantaneous motion axis!
        let disp_tot = disp_past + disp_fut;
        let tot_len = length(disp_tot);
        let eff_dist = max(dist_past, dist_fut);

        if (tot_len > 0.001 && eff_dist > 0.001 && bone_wt > 0.001) {
            let dir_world = disp_tot / tot_len;

            // Smooth saturating asymptotic caps for BOTH past and predicted-future curves
            let max_d = max(smear.smear_params.z, 0.05);
            if (dist_past > 1e-4) {
                let sc_p = (max_d * tanh(dist_past / max_d)) / dist_past;
                p_past_mid = mix(world_pos, p_past_mid, sc_p);
                p_past_old = mix(world_pos, p_past_old, sc_p);
            }
            let max_d_fut = max_d * 0.82;
            if (dist_fut > 1e-4) {
                let sc_f = (max_d_fut * tanh(dist_fut / max_d_fut)) / dist_fut;
                p_fut_mid = mix(world_pos, p_fut_mid, sc_f);
                p_fut_far = mix(world_pos, p_fut_far, sc_f);
            }

            // 1. Protect front eyes/nose/mouth cleanly while freeing crown, side bangs & back hair to sweep boldly!
            let is_front_head = smoothstep(1.42, 1.47, vertex.position.y)
                              * smoothstep(-0.020, 0.030, vertex.position.z);
            // 2. Moderately damp loose waist belt hem so torso flows cleanly into hips without stray spikes
            let is_waist_hem = smoothstep(0.85, 0.92, vertex.position.y)
                             * (1.0 - smoothstep(1.03, 1.12, vertex.position.y))
                             * (1.0 - smoothstep(0.14, 0.21, abs(vertex.position.x)));
            let eff_bone_wt = bone_wt * (1.0 - is_front_head * 0.94) * (1.0 - is_waist_hem * 0.68);

            let min_d = smear.smear_params.y;
            let vel_gate = smoothstep(min_d, min_d + 0.18, eff_dist);
            let speed_gate = vel_gate * global_strength * eff_bone_wt;

            // World-space unit axis strictly orthogonal to BOTH motion `dir_world` AND camera ray `V`:
            // Aligns ray-invariant 1D drybrush bristle channels seamlessly across BOTH past & future sides!
            let v_dir_ws = normalize(view.world_position - world_pos);
            let across_raw = cross(dir_world, v_dir_ws);
            side_view = clamp(length(across_raw), 0.0, 1.0);
            let fallback_up = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(dir_world.y) > 0.90);
            across_ws_out = select(
                normalize(cross(dir_world, fallback_up)),
                normalize(across_raw),
                side_view > 0.08,
            );

            // BIDIRECTIONAL SMEAR SPLIT:
            // - Trailing hemisphere (`signed_dot < -0.10`): pulls backward along past Bezier (P_now -> P_past_mid -> P_past_old)
            // - Leading hemisphere  (`signed_dot > +0.10`): reaches forward along predicted-future Bezier (P_now -> P_fut_mid -> P_fut_far)
            // - Equatorial core     (`|signed_dot| <= 0.10`): anchored at P_now so the character's true pose stays grounded!
            let n_now = normalize(world_normal);
            let signed_dot = dot(n_now, dir_world);
            let abs_dot = abs(signed_dot);
            let is_future = signed_dot > 0.0;
            let side_active = select(dist_past > 1e-4, dist_fut > 1e-4, is_future);

            if (speed_gate > 0.001 && abs_dot > 0.10 && side_active) {
                let hemi = pow(smoothstep(0.10, 0.90, abs_dot), 1.08);
                let trail_mag = hemi * vel_gate;
                signed_trail_t = select(-trail_mag, trail_mag, is_future);
                smear_s = clamp(hemi * speed_gate, 0.0, 1.0);

                let p_ctrl = select(p_past_mid, p_fut_mid, is_future);
                let p_end  = select(p_past_old, p_fut_far, is_future);

                // Curved quadratic Bezier trajectory (either past wake or velocity-predicted future lead)
                let u1 = 1.0 - smear_s;
                var p_smeared = u1 * u1 * world_pos
                              + 2.0 * u1 * smear_s * p_ctrl
                              + smear_s * smear_s * p_end;
                pull_dist = length(p_smeared - world_pos);

                // Aerodynamic cross-sectional taper toward curved bone centerline on both ends
                let n_rad_raw = n_now - dir_world * dot(n_now, dir_world);
                let has_rad = length(n_rad_raw) > 1e-3;
                let n_rad = select(n_now, normalize(n_rad_raw), has_rad);
                let taper_amt = trail_mag * trail_mag * min(pull_dist * 0.48, 0.078);
                if (has_rad) {
                    p_smeared -= n_rad * taper_amt;
                }
                world_pos = p_smeared;

                // Rotate smeared normal smoothly toward cross-motion radial normal
                world_normal = normalize(mix(n_now, n_rad, smoothstep(0.04, 0.34, trail_mag) * 0.88));
            }
        }
    }
#endif

    out.world_position = vec4<f32>(world_pos, 1.0);
    out.position = position_world_to_clip(world_pos);
    out.world_normal = world_normal;

#ifdef VERTEX_UVS_A
    out.uv = vertex.uv;
#endif
#ifdef VERTEX_UVS_B
    out.uv_b = vertex.uv_b;
#endif
#ifdef VERTEX_TANGENTS
    out.world_tangent = mesh_functions::mesh_tangent_local_to_world(
        world_from_local,
        vertex.tangent,
        vertex_no_morph.instance_index,
    );
#endif
#ifdef VERTEX_COLORS
    out.color = vertex.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    out.instance_index = vertex_no_morph.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
    out.visibility_range_dither = mesh_functions::get_visibility_range_dither_level(
        vertex_no_morph.instance_index,
        world_from_local[3],
    );
#endif

    out.smear_data = vec4<f32>(smear_s, pull_dist, side_view, signed_trail_t);
    out.smear_bind = vertex.position;
    out.smear_across = across_ws_out;
    return out;
}

@fragment
fn fragment(
    in: SmearVertexOutput,
    @builtin(front_facing) is_front: bool,
) -> FragmentOutput {
    let smear_s = in.smear_data.x;
    let pull_dist = in.smear_data.y;
    let side_view = in.smear_data.z;
    let signed_trail_t = in.smear_data.w;
    let trail_t = abs(signed_trail_t);
    let is_future = signed_trail_t > 0.0;

    // 1. NYQUIST-SAFE RAY-INVARIANT 1D DRYBRUSH HOG-BRISTLE CHANNELS
    //    Compute `u_screen` and `fwidth(u_screen)` in uniform control flow to strictly prevent
    //    sub-pixel aliasing across 480p, 720p, and 1080p.
    let u_screen = dot(in.world_position.xyz, normalize(in.smear_across));
    let du = max(fwidth(u_screen), 1e-4);

    var bristle_ridge = 0.5;
    var fine_hair_ridge = 0.5;
    let active_smear = smoothstep(0.04, 0.20, trail_t) * smoothstep(0.018, 0.06, pull_dist);

    if (active_smear > 0.001) {
        let freq = max(smear.smear_params.w, 1.0);
        // Sleek, fine-yet-Nyquist-safe drybrush hair frequencies (3.1 cm cluster, 1.6 cm bristle, 9 mm hair)
        let f0 = 32.0 * freq;
        let f1 = 64.0 * freq;
        let f2 = 112.0 * freq;

        let r0 = 1.0 - abs(2.0 * noise1(u_screen * f0 + 1.7) - 1.0);
        let r1 = 1.0 - abs(2.0 * noise1(u_screen * f1 + 11.3) - 1.0);
        let r2 = 1.0 - abs(2.0 * noise1(u_screen * f2 + 27.9) - 1.0);

        let w0 = 0.44;
        let w1 = 0.38 * (1.0 - smoothstep(0.28, 0.52, f1 * du));
        let w2 = 0.18 * (1.0 - smoothstep(0.26, 0.48, f2 * du));
        let raw_ridge = (r0 * w0 + r1 * w1 + r2 * w2) / max(w0 + w1 + w2, 1e-4);

        let ridge = smoothstep(0.18, 0.82, raw_ridge);
        bristle_ridge = ridge;
        let fine_w1 = 0.62;
        let fine_w2 = 0.38 * (1.0 - smoothstep(0.26, 0.48, f2 * du));
        fine_hair_ridge = smoothstep(0.18, 0.82, (r1 * fine_w1 + r2 * fine_w2) / max(fine_w1 + fine_w2, 1e-4));

        // Hole-free asymmetric drybrush cutout:
        // - Keep the inner 50..68% of every smeared limb 100% solid (eliminates interior slits & detached flecks!)
        // - Predicted-future leading edge stays tauter/cleaner (cutout starts at 0.68) than the past wake (0.48)
        //   so high-speed sweeps preserve crisp forward directionality like photo-1.jpg!
        let is_hand = abs(in.smear_bind.x) > 0.215 && in.smear_bind.y > 0.70 && in.smear_bind.y < 0.96;
        let is_core_torso = in.smear_bind.y > 0.78 && in.smear_bind.y <= 1.40 && abs(in.smear_bind.x) < 0.17;
        let is_head_region = in.smear_bind.y > 1.40;
        let is_body_or_head = is_core_torso || is_head_region;
        let min_cut_dist = select(0.062, 0.068, is_body_or_head);
        let base_cut_t = select(0.46, 0.54, is_body_or_head);
        let min_cut_t = select(base_cut_t, max(base_cut_t, 0.66), is_future);
        let side_gate = select(0.54, 0.44, is_core_torso);

        let bristle_len = mix(min_cut_t, 0.98, ridge);
        if (!is_hand && side_view > side_gate && pull_dist > min_cut_dist && trail_t > bristle_len) {
            discard;
        }
    }

    // Reconstruct standard Bevy PBR VertexOutput to preserve 100% native PBR + shadow + gouache shading
    var std_in: VertexOutput;
    std_in.position = in.position;
    std_in.world_position = in.world_position;
    std_in.world_normal = in.world_normal;
#ifdef VERTEX_UVS_A
    std_in.uv = in.uv;
#endif
#ifdef VERTEX_UVS_B
    std_in.uv_b = in.uv_b;
#endif
#ifdef VERTEX_TANGENTS
    std_in.world_tangent = in.world_tangent;
#endif
#ifdef VERTEX_COLORS
    std_in.color = in.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
    std_in.instance_index = in.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
    std_in.visibility_range_dither = in.visibility_range_dither;
#endif

    var pbr_input = pbr_input_from_standard_material(std_in, is_front);
    pbr_input.material.base_color = alpha_discard(pbr_input.material, pbr_input.material.base_color);

    // 2. EXACT LOCAL GARMENT PIGMENT FIDELITY (ZERO WRONG-COLOR GLOVE/SKIN OVERRIDES!)
    //    Every stretched pixel strictly inherits its OWN true garment/skin/hair albedo from the
    //    character's glTF texture (charcoal gloves -> charcoal, red pants -> red, ochre jacket ->
    //    ochre, teal hair -> teal, skin -> skin), never painting hands/gloves orange!
    let true_albedo = pbr_input.material.base_color.rgb;

    let wp = pbr_input.world_position.xyz;
    let geom_n_base = normalize(in.world_normal) * select(-1.0, 1.0, is_front);
    let orig_n = normalize(mix(normalize(pbr_input.N), geom_n_base, active_smear * 0.92));
    let brush_cell = triplanar_brush_field(wp, orig_n, 2.6);

    pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, mix(0.88, 0.99, active_smear));
    pbr_input.material.metallic = pbr_input.material.metallic * mix(0.10, 0.0, active_smear);

    let a_rgb = true_albedo;
    let is_skin = clamp((a_rgb.r - a_rgb.b) * 2.6, 0.0, 1.0)
                * clamp((a_rgb.g - a_rgb.b) * 3.5, 0.0, 1.0)
                * smoothstep(0.28, 0.62, a_rgb.r);
    let n_strength = mix(mix(0.22, 0.06, is_skin), 0.04, active_smear);
    pbr_input.N = normalize(orig_n + vec3<f32>(brush_cell.x, brush_cell.y, brush_cell.z) * n_strength);

    var out: FragmentOutput;
    out.color = apply_pbr_lighting(pbr_input);

    let V = normalize(pbr_input.V);
    let lit = out.color.rgb;
    let lum = dot(lit, vec3<f32>(0.2126, 0.7152, 0.0722));
    let ndotv = clamp(dot(orig_n, V), 0.0, 1.0);
    let albedo = true_albedo;
    let albedo_lum = dot(albedo, vec3<f32>(0.2126, 0.7152, 0.0722));

    let ground_bounce_mask = clamp(-orig_n.y * 0.48 + 0.46, 0.0, 1.0) * (1.0 - smoothstep(0.24, 0.88, lum));
    let ground_bounce = vec3<f32>(1.00, 0.76, 0.48) * ground_bounce_mask * toon.shadow_tint.a;
    let term_band = smoothstep(0.06, 0.26, lum) * (1.0 - smoothstep(0.26, 0.58, lum));

    // Sculpted Matte Planar Gouache Character Mode (identical to painterly_toon.wgsl!)
    let soft_bands = 3.2;
    let scaled = max(lum + brush_cell.z * 0.036, 0.002) * soft_bands;
    let b_idx = floor(scaled);
    let b_frac = fract(scaled);
    let planar_lum = (b_idx + smoothstep(0.20, 0.62, b_frac)) / soft_bands;
    let plane_ratio = select(1.0, clamp(planar_lum / max(lum, 0.002), 0.84, 1.18), lum < 1.35);
    var stylized = mix(lit, lit * plane_ratio, 0.62);

    let dark_anchor = smoothstep(0.06, 0.26, albedo_lum);
    let light_cloth = smoothstep(0.45, 0.82, albedo_lum);
    let shadow_mask = (1.0 - smoothstep(0.05, 0.42, lum)) * dark_anchor;
    let key_mask = smoothstep(0.38, 0.92, lum);

    let cloth_shadow = stylized * 0.72 + albedo * (toon.shadow_tint.rgb * 0.46 + vec3<f32>(0.18, 0.19, 0.26) * light_cloth);
    let skin_shadow = stylized * 0.82 + albedo * vec3<f32>(0.76, 0.50, 0.52) * 0.54;
    let target_shadow = mix(cloth_shadow, skin_shadow, is_skin);
    stylized = mix(stylized, target_shadow, shadow_mask * 0.64);

    stylized += albedo * ground_bounce * mix(0.44, 0.68, is_skin) * dark_anchor;

    let term_tint = mix(vec3<f32>(1.0, 0.44, 0.26), vec3<f32>(1.0, 0.50, 0.36), is_skin);
    stylized += albedo * term_tint * term_band * toon.params.w * (0.45 + 0.55 * dark_anchor);

    let key_glaze = mix(vec3<f32>(1.10, 1.05, 0.95), vec3<f32>(1.12, 1.05, 0.94), is_skin);
    stylized = mix(stylized, stylized * key_glaze, key_mask * 0.58);

    let dab_shift = mix(vec3<f32>(0.92, 0.95, 1.07), vec3<f32>(1.08, 1.01, 0.91), brush_cell.z + 0.5);
    stylized *= mix(vec3<f32>(1.0), dab_shift, toon.params.z * mix(0.95, 0.28, is_skin));

    let rim = pow(1.0 - ndotv, toon.params.y) * (0.34 + 0.66 * smoothstep(0.05, 0.42, lum));
    stylized += toon.rim_color.rgb * rim * toon.rim_color.a;

    // Crisp upward sky catchlight on eyes (suppressed on stretched smear pixels)
    let sky_glint = pow(clamp(dot(orig_n, normalize(V + vec3<f32>(0.25, 0.55, 0.35))), 0.0, 1.0), 22.0);
    let dark_eye_zone = (1.0 - dark_anchor) * smoothstep(1.38, 1.65, wp.y) * (1.0 - active_smear);
    stylized += vec3<f32>(1.0, 0.97, 0.92) * sky_glint * dark_eye_zone * 0.48;

    // 3. BRUISE-FREE MATTE GOUACHE TAIL SHADING + 1D PARALLEL HOG-BRISTLE STRIATIONS
    //    Replaces stretched 3D self-shadow creases with flat, clean, exact-pigment matte gouache
    //    modulated by our 1D parallel hog-bristle ridges (matching Einstein's leg in photo-1.jpg)!
    if (active_smear > 0.001) {
        let sun_hemi = clamp(orig_n.y * 0.30 + 0.70, 0.46, 1.0);
        let flat_gouache = true_albedo * mix(vec3<f32>(0.50, 0.52, 0.68), vec3<f32>(1.16, 1.08, 0.96), sun_hemi);
        let flatten_w = smoothstep(0.14, 0.58, trail_t) * smoothstep(0.025, 0.085, pull_dist);
        stylized = mix(stylized, flat_gouache, flatten_w * 0.76);

        let ridge_t = smoothstep(0.10, 0.90, bristle_ridge * 0.50 + fine_hair_ridge * 0.50);
        let groove_tint = vec3<f32>(0.68, 0.70, 0.80);
        let crest_tint = vec3<f32>(1.18, 1.12, 1.02);
        let bristle_tint = mix(groove_tint, crest_tint, ridge_t);
        let streak_blend = active_smear * (0.64 + 0.36 * side_view);
        stylized *= mix(vec3<f32>(1.0), bristle_tint, streak_blend);
    }

    stylized = compress_sunlight(stylized, 0.94);

    out.color = vec4<f32>(stylized, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
