// Full-Body 21-Bone Curved-Trajectory Opaque Wax-Crayon / Oil-Pastel Smear Shader (Vertex + Fragment)
//
// Physically smears the character's own 56k-vertex skinned glTF mesh along each bone's true 3D
// quadratic Bezier trajectory (past wake + shorter velocity-predicted future lead) into ultra-coarse,
// shadow-honest, smudged mixed-color wax-crayon strokes with 100% OPAQUE hard-cutout cold-press paper
// tooth (zero alpha-blended translucency!) plus synchronized Arcane-style 3D doubling ("multiples").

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

fn value_noise2(p: vec2<f32>) -> f32 {
    let i = floor(p);
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let a = hash21(i);
    let b = hash21(i + vec2<f32>(1.0, 0.0));
    let c = hash21(i + vec2<f32>(0.0, 1.0));
    let d = hash21(i + vec2<f32>(1.0, 1.0));
    return mix(mix(a, b, u.x), mix(c, d, u.x), u.y);
}

/// 3-octave rotated ULTRA-COARSE cold-press pastel/crayon paper tooth in screen pixels
/// (~14px macro paper nubs + ~6.5px chunky wax grit + ~3.5px rough tooth). Bold, unmistakable
/// rough crayon texture that stays coarse and tactile right through Kuwahara post-processing!
fn cold_press_paper_tooth(px: vec2<f32>) -> f32 {
    let p0 = px * 0.072;
    let r1 = vec2<f32>(px.x * 0.80 - px.y * 0.60, px.x * 0.60 + px.y * 0.80);
    let p1 = r1 * 0.155 + vec2<f32>(17.3, 9.1);
    let r2 = vec2<f32>(px.x * 0.32 - px.y * 0.95, px.x * 0.95 + px.y * 0.32);
    let p2 = r2 * 0.29 + vec2<f32>(41.7, 23.4);
    let n0 = value_noise2(p0);
    let n1 = value_noise2(p1);
    let n2 = value_noise2(p2);
    return smoothstep(0.26, 0.74, n0 * 0.50 + n1 * 0.34 + n2 * 0.16);
}

/// Smudges adjacent multi-colored garments/patterns (sneaker stripes + socks + ankle; belt +
/// straps + pockets + red pants; white graphic tee + yellow jacket; cuffs + gloves; neck + hair)
/// into ONE cohesive, smoothly cross-blended mixed oil-pastel color per 3D body zone!
fn smudged_pastel_albedo(bind_pos: vec3<f32>, true_albedo: vec3<f32>) -> vec3<f32> {
    let y = bind_pos.y;
    let ax = abs(bind_pos.x);

    // Unified mixed pigments representing the physical blend of each zone's adjacent colors
    // (intentionally darker/richer than skin tone so smudged sneakers & gloves never read barefoot!)
    let shoe_sock_mix = vec3<f32>(0.42, 0.30, 0.30); // crimson/teal/charcoal sneaker + sock -> rich dusty terracotta-slate
    let pants_mix     = vec3<f32>(0.72, 0.23, 0.15); // vermilion cargo pants + dark straps/belt -> cohesive crimson-terracotta
    let jacket_mix    = vec3<f32>(0.78, 0.52, 0.20); // golden-ochre bomber + white tee + collar -> warm honey-ochre
    let sleeve_mix    = vec3<f32>(0.30, 0.23, 0.20); // yellow cuff + charcoal/red glove -> smoky charcoal-umber
    let hair_mix      = vec3<f32>(0.18, 0.62, 0.66); // teal/cyan hair strands -> unified turquoise-cerulean pastel

    // Smooth vertical pigment mixing across legs -> pants -> waist -> jacket -> collar -> hair
    var mixed = mix(shoe_sock_mix, pants_mix, smoothstep(0.18, 0.42, y));
    mixed = mix(mixed, jacket_mix, smoothstep(0.84, 1.12, y));
    mixed = mix(mixed, hair_mix, smoothstep(1.36, 1.50, y));

    // Smooth lateral mixing along outstretched arms -> cuffs -> gloved hands
    let arm_zone = smoothstep(0.22, 0.34, ax)
                 * smoothstep(0.62, 0.82, y)
                 * (1.0 - smoothstep(1.34, 1.46, y));
    mixed = mix(mixed, sleeve_mix, arm_zone * 0.85);

    // Retain ~18% subtle local garment hue hint so major regions still feel grounded to the outfit
    return mix(mixed, true_albedo, 0.18);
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

    var acc = vec3<f32>(0.0);
    if (w.x > 0.05) {
        let uv_x = vec2<f32>(wp.z * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.z * 0.22) * scale;
        acc += voronoi_brush_plane(uv_x) * w.x;
    }
    if (w.y > 0.05) {
        let uv_y = vec2<f32>(wp.x * 0.80 + wp.z * 0.25, wp.z * 1.80 - wp.x * 0.25) * scale;
        acc += voronoi_brush_plane(uv_y) * w.y;
    }
    if (w.z > 0.05) {
        let uv_z = vec2<f32>(wp.x * 0.72 + wp.y * 0.24, wp.y * 1.85 - wp.x * 0.22) * scale;
        acc += voronoi_brush_plane(uv_z) * w.z;
    }
    return acc;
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

    let is_double_pass = smear.smear_params.w < 0.0;
    let global_strength = smear.smear_params.x;

    // Uniform fast-path clip BEFORE 4-bone skinning when idle/down (saves 56.5k skinned verts!)
    if (is_double_pass && global_strength <= 0.001) {
        out.world_position = vec4<f32>(0.0, 0.0, 0.0, 1.0);
        out.position = vec4<f32>(2.0, 2.0, 2.0, 1.0);
        out.world_normal = vec3<f32>(0.0, 1.0, 0.0);
#ifdef VERTEX_UVS_A
        out.uv = vertex.uv;
#endif
#ifdef VERTEX_UVS_B
        out.uv_b = vertex.uv_b;
#endif
#ifdef VERTEX_TANGENTS
        out.world_tangent = vec4<f32>(1.0, 0.0, 0.0, 1.0);
#endif
#ifdef VERTEX_COLORS
        out.color = vertex.color;
#endif
#ifdef VERTEX_OUTPUT_INSTANCE_INDEX
        out.instance_index = vertex_no_morph.instance_index;
#endif
#ifdef VISIBILITY_RANGE_DITHER
        out.visibility_range_dither = 0;
#endif
        out.smear_data = vec4<f32>(0.0);
        out.smear_bind = vertex.position;
        out.smear_across = vec3<f32>(0.0, 1.0, 0.0);
        return out;
    }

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
        let bone_wt = jw.x * get_joint_weight(j0)
                    + jw.y * get_joint_weight(j1)
                    + jw.z * get_joint_weight(j2)
                    + jw.w * get_joint_weight(j3);

        // Protect front eyes/nose/mouth cleanly while freeing crown, side bangs & back hair!
        let is_front_head = smoothstep(1.42, 1.47, vertex.position.y)
                          * smoothstep(-0.020, 0.030, vertex.position.z);

        if (is_double_pass) {
            // ── 3D DOUBLING ("MULTIPLES" / ECHO) PASS (inspired by Arcane photo-2.jpg) ──
            // Renders a crisp, 100% opaque drybrush-carved second silhouette offset behind
            // fast-moving limbs, hands, sneakers, and hair while stationary parts stay single.
            var p_dmid = (m_mid * vec4<f32>(world_pos, 1.0)).xyz;
            var p_double = (m_old * vec4<f32>(world_pos, 1.0)).xyz;
            let disp_d = world_pos - p_double;
            let dist_d = length(disp_d);

            if (dist_d > 0.001 && bone_wt > 0.001) {
                let dir_world = disp_d / dist_d;
                let max_d = max(smear.smear_params.z, 0.05);
                let sc_d = (max_d * tanh(dist_d / max_d)) / dist_d;
                p_dmid = mix(world_pos, p_dmid, sc_d);
                p_double = mix(world_pos, p_double, sc_d);
                let dist_capped = length(world_pos - p_double);

                // Suppress front face 100% so eyes/nose/mouth never double; cyan hair & fast limbs echo cleanly
                let eff_bone_wt = bone_wt * (1.0 - is_front_head);
                let min_d = smear.smear_params.y;
                let double_gate = smoothstep(min_d, min_d + 0.11, dist_d) * global_strength * eff_bone_wt;

                let v_dir_ws = normalize(view.world_position - world_pos);
                let across_raw = cross(dir_world, v_dir_ws);
                side_view = clamp(length(across_raw), 0.0, 1.0);
                let fallback_up = select(vec3<f32>(0.0, 1.0, 0.0), vec3<f32>(1.0, 0.0, 0.0), abs(dir_world.y) > 0.90);
                across_ws_out = select(
                    normalize(cross(dir_world, fallback_up)),
                    normalize(across_raw),
                    side_view > 0.08,
                );

                // Rotate normal into the offset echo pose and encode trailing-edge mask in signed_trail_t
                // so the doubled silhouette stays solid/clean on its core & leading contour while
                // feathering crisply with drybrush bristles ONLY along its trailing edge!
                let n_rot_raw = (m_old * vec4<f32>(world_normal, 0.0)).xyz;
                let n_rot = select(normalize(world_normal), normalize(n_rot_raw), length(n_rot_raw) > 1e-4);
                let dbl_back = smoothstep(0.05, 0.85, -dot(n_rot, dir_world));
                world_pos = mix(p_double, p_dmid, dbl_back * 0.16);
                world_normal = n_rot;

                // Encode double_gate in smear_s (.x), capped offset in pull_dist (.y), trailing edge in signed_trail_t (.w)
                smear_s = double_gate;
                pull_dist = dist_capped;
                signed_trail_t = dbl_back;
            }
        } else {
            // ── PRIMARY PASS: ASYMMETRIC CROWN-SHAPED BIDIRECTIONAL DRYBRUSH SMEAR ──
            let m_fmid = jw.x * smear.delta_fut_mid[j0]
                       + jw.y * smear.delta_fut_mid[j1]
                       + jw.z * smear.delta_fut_mid[j2]
                       + jw.w * smear.delta_fut_mid[j3];
            let m_fut = jw.x * smear.delta_fut[j0]
                      + jw.y * smear.delta_fut[j1]
                      + jw.z * smear.delta_fut[j2]
                      + jw.w * smear.delta_fut[j3];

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

                // Smooth saturating asymptotic caps: future direction strictly shorter (~36%) than past wake!
                let max_d = max(smear.smear_params.z, 0.05);
                if (dist_past > 1e-4) {
                    let sc_p = (max_d * tanh(dist_past / max_d)) / dist_past;
                    p_past_mid = mix(world_pos, p_past_mid, sc_p);
                    p_past_old = mix(world_pos, p_past_old, sc_p);
                }
                let max_d_fut = max_d * 0.36;
                if (dist_fut > 1e-4) {
                    let sc_f = (max_d_fut * tanh(dist_fut / max_d_fut)) / dist_fut;
                    p_fut_mid = mix(world_pos, p_fut_mid, sc_f);
                    p_fut_far = mix(world_pos, p_fut_far, sc_f);
                }

                // Moderately damp loose waist belt hem so torso flows cleanly into hips without stray spikes
                let is_waist_hem = smoothstep(0.85, 0.92, vertex.position.y)
                                 * (1.0 - smoothstep(1.03, 1.12, vertex.position.y))
                                 * (1.0 - smoothstep(0.14, 0.21, abs(vertex.position.x)));
                let eff_bone_wt = bone_wt * (1.0 - is_front_head) * (1.0 - is_waist_hem * 0.68);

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
                // - Trailing hemisphere (`signed_dot < -0.10`): long irregular crown-shaped past wake
                // - Leading hemisphere  (`signed_dot > +0.10`): shorter, tauter predicted-future lead
                // - Equatorial core     (`|signed_dot| <= 0.10`): anchored at P_now so the pose stays grounded!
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

                    // Front/back-invariant 1D LIMB-AXIS CHISEL-TIP CRAYON CROWN profile:
                    // Terraced, blunter peaks with clean valleys give chunky oil-pastel swipes
                    // instead of sharp brush needles, while preserving bold irregular crown lengths.
                    let is_arm_zone = smoothstep(0.18, 0.24, abs(vertex.position.x))
                                    * smoothstep(0.65, 0.80, vertex.position.y)
                                    * (1.0 - smoothstep(1.38, 1.46, vertex.position.y));
                    let side_phase = select(0.0, 0.37, vertex.position.x < 0.0);
                    let limb_axis = mix(
                        vertex.position.y,
                        abs(vertex.position.x) * 0.65 + vertex.position.y * 0.75,
                        is_arm_zone,
                    ) + side_phase;
                    let peak_a = 1.0 - abs(2.0 * noise1(limb_axis * 8.0 + 1.3) - 1.0);
                    let peak_b = 1.0 - abs(2.0 * noise1(limb_axis * 13.5 + 7.9) - 1.0);
                    let raw_peak = max(peak_a, peak_b * 0.82);
                    let spire = mix(pow(raw_peak, 1.55), smoothstep(0.24, 0.72, raw_peak), 0.55);
                    let crown_mult = select(mix(0.08, 1.54, spire), mix(0.18, 0.82, spire), is_future);

                    let p_ctrl_raw = select(p_past_mid, p_fut_mid, is_future);
                    let p_end_raw  = select(p_past_old, p_fut_far, is_future);
                    let p_ctrl = mix(world_pos, p_ctrl_raw, crown_mult);
                    let p_end  = mix(world_pos, p_end_raw, crown_mult);

                    // Curved quadratic Bezier trajectory with irregular crown-bar reach
                    let u1 = 1.0 - smear_s;
                    var p_smeared = u1 * u1 * world_pos
                                  + 2.0 * u1 * smear_s * p_ctrl
                                  + smear_s * smear_s * p_end;
                    pull_dist = length(p_smeared - world_pos);

                    // Gentle blunt-pastel taper (keeps sturdy chisel-tip wax bar width instead of needle tips)
                    let n_rad_raw = n_now - dir_world * dot(n_now, dir_world);
                    let has_rad = length(n_rad_raw) > 1e-3;
                    let n_rad = select(n_now, normalize(n_rad_raw), has_rad);
                    let taper_amt = trail_mag * trail_mag * min(pull_dist * 0.24, 0.038);
                    if (has_rad) {
                        p_smeared -= n_rad * taper_amt;
                    }
                    world_pos = p_smeared;

                    // Rotate smeared normal smoothly toward cross-motion radial normal
                    world_normal = normalize(mix(n_now, n_rad, smoothstep(0.04, 0.34, trail_mag) * 0.88));
                }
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
    let is_double_pass = smear.smear_params.w < 0.0;
    let freq = max(abs(smear.smear_params.w), 1.0);

    let smear_s = in.smear_data.x;
    let pull_dist = in.smear_data.y;
    let side_view = in.smear_data.z;
    let signed_trail_t = in.smear_data.w;
    let trail_t = abs(signed_trail_t);
    let is_future = signed_trail_t > 0.0;

    // 1. NYQUIST-SAFE 2D MOTION-ALIGNED WAX GRAIN + COLD-PRESS PAPER TOOTH
    //    Compute `u_screen`, `v_screen`, and their derivatives in uniform control flow to strictly
    //    prevent sub-pixel aliasing across 480p, 720p, and 1080p (and satisfy WebGL2 Naga validation).
    let across_n = normalize(in.smear_across);
    let v_cam_frag = normalize(view.world_position - in.world_position.xyz);
    let along_raw = cross(v_cam_frag, across_n);
    let along_n = select(vec3<f32>(0.0, 1.0, 0.0), normalize(along_raw), length(along_raw) > 1e-4);

    let u_screen = dot(in.world_position.xyz, across_n);
    let v_screen = dot(in.world_position.xyz, along_n);
    let du = max(fwidth(u_screen), 1e-4);
    let dv = max(fwidth(v_screen), 1e-4);

    var wax_groove = 0.5;
    var paper_tooth = 0.5;
    var crayon_scratch = 0.5;
    var bar_tint_seed = 0.5;
    var wax_edge_ridge = 0.0;
    var active_smear = 0.0;

    // Shared screen-space ultra-coarse cold-press paper tooth (identical across primary & double passes)
    let screen_tooth = cold_press_paper_tooth(in.position.xy);

    // 1b. STRICT INTERIOR BACK-FACE GUARD (FIXES FACE & FRONT SHIRT BLEEDING WHEN FACING AWAY!)
    //     Because double_sided=true (`cull_mode: None`), any cutout gap on the back of the hair or
    //     jacket would otherwise reveal the hollow INSIDE back-face (`!is_front`) of the character's
    //     face or front white T-shirt! Discard interior back-faces on the face, front shirt, and
    //     all un-stretched core geometry so looking from behind NEVER reveals the face or front chest.
    let is_face_bind = smoothstep(1.38, 1.46, in.smear_bind.y)
                     * smoothstep(-0.04, 0.02, in.smear_bind.z);
    let is_front_torso_bind = smoothstep(0.86, 0.94, in.smear_bind.y)
                            * (1.0 - smoothstep(1.38, 1.46, in.smear_bind.y))
                            * smoothstep(0.01, 0.06, in.smear_bind.z)
                            * (1.0 - smoothstep(0.14, 0.22, abs(in.smear_bind.x)));
    if (!is_front && (is_face_bind > 0.05 || is_front_torso_bind > 0.15 || pull_dist < 0.085)) {
        discard;
    }
    // Never allow doubled echo pass to draw facial pixels from any angle
    if (is_double_pass && is_face_bind > 0.05) {
        discard;
    }

    if (is_double_pass) {
        // ── 3D DOUBLING ("MULTIPLES" / ECHO) ULTRA-COARSE CRAYON SKETCH PASS ──
        let double_gate = smear_s;
        if (double_gate < 0.24) {
            discard;
        }

        // Chunkier, rougher crayon bars (`bar_freq = 6.8`) with paper-tooth ragged edges!
        let bar_freq = 6.8 * freq;
        let bar_warp = (screen_tooth - 0.5) * 0.34;
        let bar_coord = u_screen * bar_freq + 1.7 + bar_warp;
        let bar_id = floor(bar_coord);
        let bar_f = fract(bar_coord);
        let bar_jitter = hash11(bar_id * 17.3 + 4.1);
        bar_tint_seed = hash11(bar_id * 31.7 + 9.3);

        // Thick blunt pastel bars (~38% open dry-paper skip channels chewed by coarse paper tooth)
        let bar_core = smoothstep(0.18, 0.31, bar_f) * (1.0 - smoothstep(0.69, 0.82, bar_f));
        let f_chip = 18.0 * freq;
        let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
        let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);
        let groove = clamp(bar_core * (0.76 + 0.24 * chip), 0.0, 1.0);

        // Very coarse motion-dragged wax streaks + ~14px cold-press paper tooth
        let drag_fade = 1.0 - smoothstep(0.28, 0.52, max(12.0 * du, 3.0 * dv));
        let drag_a = value_noise2(vec2<f32>(u_screen * 12.0 + 3.1, v_screen * 2.8 + 8.4));
        let drag_b = value_noise2(vec2<f32>(u_screen * 24.0 + 13.7, v_screen * 5.6 + 2.9));
        let drag_raw = mix(0.5, drag_a * 0.65 + drag_b * 0.35, drag_fade);
        let tooth = clamp(screen_tooth * 0.72 + drag_raw * 0.28, 0.0, 1.0);

        wax_groove = groove;
        paper_tooth = screen_tooth;
        crayon_scratch = drag_raw;

        // Keep leading edge (`trail_t < 0.20`) cohesive while crumbling trailing wake into coarse wax bars
        let back_fade = smoothstep(0.18, 0.84, trail_t);
        if (back_fade > 0.02) {
            let bar_reach = mix(0.52, 1.00, bar_jitter);
            let local_fade = smoothstep(0.0, bar_reach, back_fade);
            let peak_crumb = smoothstep(0.72, 0.88, screen_tooth) * (1.0 - local_fade * 0.65) * 0.28;
            let pressure = (1.0 - local_fade * 0.96) * groove + peak_crumb;
            if (pressure < tooth) {
                discard;
            }
            wax_edge_ridge = 1.0 - smoothstep(0.0, 0.28, pressure - tooth);
        }
        active_smear = clamp(double_gate, 0.40, 1.0);
    } else {
        // ── PRIMARY PASS: ULTRA-COARSE SMUDGED WAX-CRAYON STROKES ──
        active_smear = smoothstep(0.04, 0.20, trail_t) * smoothstep(0.018, 0.06, pull_dist);

        if (active_smear > 0.001) {
            // Bold, rough, chunky ~15cm crayon bars whose edges are warped & chewed by coarse paper tooth!
            let bar_freq = 6.8 * freq;
            let bar_warp = (screen_tooth - 0.5) * 0.34;
            let bar_coord = u_screen * bar_freq + 1.7 + bar_warp;
            let bar_id = floor(bar_coord);
            let bar_f = fract(bar_coord);
            let bar_len_rand = hash11(bar_id * 17.3 + 4.1);
            bar_tint_seed = hash11(bar_id * 31.7 + 9.3);

            // Flat-topped blunt wax bar with wide (~38%) rough dry-paper skip channels between bars
            let bar_shape = smoothstep(0.19, 0.31, bar_f) * (1.0 - smoothstep(0.69, 0.81, bar_f));
            let f_chip = 18.0 * freq;
            let chip_w = 1.0 - smoothstep(0.28, 0.52, f_chip * du);
            let chip = mix(0.5, 1.0 - abs(2.0 * noise1(u_screen * f_chip + 11.3) - 1.0), chip_w);
            let groove = clamp(bar_shape * (0.76 + 0.24 * chip), 0.0, 1.0);

            // Macro crown variation layered with staggered blunt crayon bar lengths
            let f_crown = 5.0 * freq;
            let r_crown = 1.0 - abs(2.0 * noise1(u_screen * f_crown + 4.3) - 1.0);
            let crown_band = clamp(bar_len_rand * 0.65 + smoothstep(0.18, 0.78, r_crown) * 0.35, 0.0, 1.0);

            // Ultra-coarse ~14px cold-press paper tooth blended with elongated motion-dragged wax grain
            let drag_fade = 1.0 - smoothstep(0.28, 0.52, max(12.0 * du, 3.0 * dv));
            let drag_a = value_noise2(vec2<f32>(u_screen * 12.0 + 3.1, v_screen * 2.8 + 8.4));
            let drag_b = value_noise2(vec2<f32>(u_screen * 24.0 + 13.7, v_screen * 5.6 + 2.9));
            let drag_raw = mix(0.5, drag_a * 0.65 + drag_b * 0.35, drag_fade);
            let tooth = clamp(screen_tooth * 0.72 + drag_raw * 0.28, 0.0, 1.0);

            wax_groove = groove;
            paper_tooth = screen_tooth;
            crayon_scratch = drag_raw;

            // Pinhole-free inner limb core (`pull_dist < 0.11m` & `trail_t < 0.50/0.56`) stays 100% solid,
            // and disciplined `side_gate` prevents forward/away-from-camera runs from punching holes in the back!
            let is_hand = abs(in.smear_bind.x) > 0.215 && in.smear_bind.y > 0.70 && in.smear_bind.y < 0.96;
            let is_core_torso = in.smear_bind.y > 0.78 && in.smear_bind.y <= 1.40 && abs(in.smear_bind.x) < 0.17;
            let is_head_region = in.smear_bind.y > 1.40;
            let is_body_or_head = is_core_torso || is_head_region;
            let min_cut_dist = select(0.075, 0.095, is_body_or_head);
            let base_cut_t = select(0.50, 0.56, is_body_or_head);
            let min_cut_t = select(base_cut_t, max(base_cut_t, 0.68), is_future);
            let side_gate = select(0.42, 0.52, is_body_or_head);

            // Only treat genuinely long stretched wakes (`> 11..15cm`) as breakable outer wake
            let stretch_lo = select(0.11, 0.15, is_body_or_head);
            let stretch_hi = select(0.26, 0.32, is_body_or_head);
            let wake_reach = smoothstep(stretch_lo, stretch_hi, pull_dist);
            let eff_trail_t = max(trail_t, wake_reach * 0.92);

            let band_end = mix(min_cut_t + 0.12, 0.98, crown_band);
            if (!is_hand && is_face_bind < 0.05 && side_view > side_gate && pull_dist > min_cut_dist && eff_trail_t > min_cut_t) {
                let crumble_t = smoothstep(min_cut_t, band_end, eff_trail_t);
                let tail_decay = pow(max(1.0 - crumble_t, 0.0), 0.78);
                let tip_zone = smoothstep(0.32, 0.84, crumble_t);
                let peak_crumb = smoothstep(0.70, 0.86, screen_tooth) * tip_zone * (1.0 - crumble_t * 0.52) * 0.38;
                let wax_pressure = tail_decay * groove * 0.95 + peak_crumb;
                if (wax_pressure < tooth) {
                    discard;
                }
                wax_edge_ridge = 1.0 - smoothstep(0.0, 0.30, wax_pressure - tooth);
            }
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

    // 2. SMUDGED MIXED-COLOR OIL-PASTEL ALBEDO (SMUDGES ADJACENT COLORS TOGETHER IN SMEARS!)
    //    Solid character retains 100% crisp glTF textures; stretched smear wakes smudge multi-color
    //    patterns (sneaker stripes, socks, belt, pockets, graphic tee, jacket) into ONE mixed color!
    let raw_albedo = pbr_input.material.base_color.rgb;
    let mixed_zone_albedo = smudged_pastel_albedo(in.smear_bind, raw_albedo);
    let smudge_mix = select(
        clamp(max(smoothstep(0.06, 0.42, trail_t), smoothstep(0.03, 0.13, pull_dist)) * active_smear, 0.0, 1.0) * 0.88,
        0.52,
        is_double_pass,
    ) * (1.0 - is_face_bind);
    let true_albedo = mix(raw_albedo, mixed_zone_albedo, smudge_mix);
    // Feed smudged albedo directly into PBR lighting so shadowed & sunlit wakes receive uniform,
    // glitch-free directional shadows and warehouse ambient illumination!
    pbr_input.material.base_color = vec4<f32>(true_albedo, pbr_input.material.base_color.a);

    let wp = pbr_input.world_position.xyz;
    let geom_n_base = normalize(in.world_normal) * select(-1.0, 1.0, is_front);
    // Stabilize stretched wake normals gently skyward so folded wake triangles never flicker dark/bright
    let wake_stable_n = normalize(mix(geom_n_base, vec3<f32>(0.0, 0.85, 0.25), active_smear * 0.48));
    let orig_n = normalize(mix(normalize(pbr_input.N), wake_stable_n, active_smear * 0.92));
    let brush_cell = triplanar_brush_field(wp, orig_n, 2.6);

    pbr_input.material.perceptual_roughness = max(pbr_input.material.perceptual_roughness, mix(0.88, 0.99, active_smear));
    pbr_input.material.metallic = pbr_input.material.metallic * mix(0.10, 0.0, active_smear);

    let a_rgb = raw_albedo;
    let is_skin = clamp((a_rgb.r - a_rgb.b) * 2.6, 0.0, 1.0)
                * clamp((a_rgb.g - a_rgb.b) * 3.5, 0.0, 1.0)
                * smoothstep(0.28, 0.62, a_rgb.r);
    let n_strength = mix(mix(0.22, 0.06, is_skin), 0.03, active_smear);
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

    // Crisp upward sky catchlight on eyes (suppressed on stretched smear & double pixels)
    let sky_glint = pow(clamp(dot(orig_n, normalize(V + vec3<f32>(0.25, 0.55, 0.35))), 0.0, 1.0), 22.0);
    let dark_eye_zone = (1.0 - dark_anchor) * smoothstep(1.38, 1.65, wp.y) * (1.0 - active_smear);
    stylized += vec3<f32>(1.0, 0.97, 0.92) * sky_glint * dark_eye_zone * 0.48;

    // 3. SHADOW-HONEST ULTRA-COARSE OIL-PASTEL / WAX-CRAYON STROKES
    //    STRICTLY respects Bevy's real shadow map (`stylized` / `shadow_factor`): ZERO neon sunlit
    //    glow in warehouse shadows! Applies coarse chunky wax-on-paper pressure stepping directly
    //    on top of the shadow-honest smudged mixed color.
    let grain_guard = 1.0 - is_face_bind * 0.95;
    let bar_shift = mix(vec3<f32>(0.93, 0.95, 1.05), vec3<f32>(1.07, 1.02, 0.94), bar_tint_seed);

    // Shadow-honest local irradiance factor derived strictly from real PBR lighting
    let shadow_factor = clamp(lum / max(albedo_lum, 0.14), 0.18, 1.25);
    let sun_t = smoothstep(0.26, 0.72, shadow_factor);
    let light_env = mix(
        vec3<f32>(0.68, 0.72, 0.88) * max(shadow_factor * 1.18, 0.32),
        vec3<f32>(1.06, 1.01, 0.93) * min(shadow_factor * 1.02, 1.16),
        sun_t,
    );
    let shadow_honest_pastel = true_albedo * light_env * bar_shift;

    if (is_double_pass) {
        // Cool-tinted shadow-honest pastel echo so the primary silhouette pops cleanly in front
        let base_echo = mix(stylized, shadow_honest_pastel * vec3<f32>(0.84, 0.88, 1.02), 0.72);
        let wax_luma = dot(base_echo, vec3<f32>(0.2126, 0.7152, 0.0722));
        let vivid_wax = mix(vec3<f32>(wax_luma), base_echo, 1.20);

        let tooth_press = paper_tooth * 0.64 + crayon_scratch * 0.36;
        let crest_step = smoothstep(0.38, 0.52, tooth_press);
        let bar_step = smoothstep(0.22, 0.48, wax_groove);

        let pit_col = vivid_wax * vec3<f32>(0.42, 0.44, 0.58);
        let crest_col = vivid_wax * vec3<f32>(1.26, 1.22, 1.16);
        let pastel_col = mix(pit_col, crest_col, crest_step * (0.32 + 0.68 * bar_step));
        stylized = mix(stylized, pastel_col, 0.88 * grain_guard);
        stylized *= 1.0 - wax_edge_ridge * 0.32 * grain_guard;
    } else if (active_smear > 0.001) {
        // Flatten cylindrical specular smoothly into shadow-honest smudged matte pastel
        let stretch_flat = max(smoothstep(0.12, 0.40, trail_t), smoothstep(0.05, 0.16, pull_dist));
        let base_pastel = mix(stylized, shadow_honest_pastel, stretch_flat * 0.82 * grain_guard);

        let wax_luma = dot(base_pastel, vec3<f32>(0.2126, 0.7152, 0.0722));
        let vivid_pigment = mix(vec3<f32>(wax_luma), base_pastel, 1.26);

        // Bold, ULTRA-COARSE 2-step oil-pastel pressure over ~14px rough cold-press paper tooth!
        // Strictly proportional to `base_pastel` so shadows stay 100% calm and glitch-free.
        let tooth_press = paper_tooth * 0.64 + crayon_scratch * 0.36;
        let crest_step = smoothstep(0.38, 0.50, tooth_press);
        let bar_step = smoothstep(0.22, 0.46, wax_groove);

        let pit_chalk = mix(vec3<f32>(wax_luma * 0.38), vivid_pigment * vec3<f32>(0.38, 0.37, 0.48), 0.72);
        let bar_mid   = vivid_pigment * vec3<f32>(0.98, 0.96, 0.92);
        let crest_wax = vivid_pigment * vec3<f32>(1.28, 1.24, 1.14);

        var crayon_col = mix(pit_chalk, bar_mid, bar_step * 0.66 + crest_step * 0.34);
        crayon_col = mix(crayon_col, crest_wax, crest_step * bar_step * 0.84);

        let crayon_blend = max(active_smear, stretch_flat * 0.88) * (0.86 + 0.14 * side_view) * grain_guard;
        stylized = mix(base_pastel, crayon_col, crayon_blend);
        // Heavy dark wax pileup right along crumbling paper-tooth edges
        stylized = mix(stylized, pit_chalk * 0.80, wax_edge_ridge * 0.54 * grain_guard);
    }

    stylized = compress_sunlight(stylized, 0.94);

    out.color = vec4<f32>(stylized, 1.0);
    out.color = main_pass_post_lighting_processing(pbr_input, out.color);
    return out;
}
